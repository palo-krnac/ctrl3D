#include "ctrl3d/core/Toolbox.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

// Metric sizes: the nominal diameter and everything that hangs on it.
struct Metric {
    double d;
    double pitch;
    double hexIso, hexDin;      // width across flats of a hexagon head or nut
    double headHeight;          // hexagon head
    double nutIso, nutDin;      // nut height
    double capHead, capSocket, capSocketDepth;          // socket cap screw: head diameter, socket, depth
    double sunkHead, sunkHeight, sunkSocket, sunkDepth; // countersunk screw
    double setSocket, setDepth;                         // set screw
    double washerBore, washerOuter, washerHeight;
};

const std::vector<Metric>& metric() {
    static const std::vector<Metric> table = {
        // d  pitch  sISO sDIN k     mISO  mDIN  dk   s    t    dk   k    s    t    s    t    d1    d2  h
        {3, 0.5, 5.5, 5.5, 2.0, 2.4, 2.4, 5.5, 2.5, 1.3, 6, 1.7, 2, 1.2, 1.5, 2.0, 3.2, 7, 0.5},
        {4, 0.7, 7, 7, 2.8, 3.2, 3.2, 7, 3, 2.0, 8, 2.3, 2.5, 1.8, 2, 2.5, 4.3, 9, 0.8},
        {5, 0.8, 8, 8, 3.5, 4.7, 4.0, 8.5, 4, 2.5, 10, 2.8, 3, 2.3, 2.5, 3.0, 5.3, 10, 1.0},
        {6, 1.0, 10, 10, 4.0, 5.2, 5.0, 10, 5, 3.0, 12, 3.3, 4, 2.5, 3, 3.5, 6.4, 12, 1.6},
        {8, 1.25, 13, 13, 5.3, 6.8, 6.5, 13, 6, 4.0, 16, 4.4, 5, 3.5, 4, 5.0, 8.4, 16, 1.6},
        {10, 1.5, 16, 17, 6.4, 8.4, 8.0, 16, 8, 5.0, 20, 5.5, 6, 4.4, 5, 6.0, 10.5, 20, 2.0},
        {12, 1.75, 18, 19, 7.5, 10.8, 10.0, 18, 10, 6.0, 24, 6.5, 8, 4.6, 6, 8.0, 13, 24, 2.5},
        {14, 2.0, 21, 22, 8.8, 12.8, 11.0, 21, 12, 7.0, 27, 7.0, 10, 4.8, 6, 8.0, 15, 28, 2.5},
        {16, 2.0, 24, 24, 10.0, 14.8, 13.0, 24, 14, 8.0, 30, 7.5, 10, 5.3, 8, 10.0, 17, 30, 3.0},
        {20, 2.5, 30, 30, 12.5, 18.0, 16.0, 30, 17, 10.0, 36, 8.5, 12, 5.9, 10, 12.0, 21, 37, 3.0},
        {24, 3.0, 36, 36, 15.0, 21.5, 19.0, 36, 19, 12.0, 39, 14.0, 14, 10.3, 12, 15.0, 25, 44, 4.0},
    };
    return table;
}

const Metric* metricOf(const std::string& size) {
    for (const Metric& row : metric()) {
        if (size == "M" + number(row.d)) {
            return &row;
        }
    }
    return nullptr;
}

struct Key {
    double width, height;
};
const std::vector<Key>& keys() {
    static const std::vector<Key> table = {{4, 4},  {5, 5},  {6, 6},   {8, 7},   {10, 8},
                                           {12, 8}, {14, 9}, {16, 10}, {18, 11}, {20, 12}};
    return table;
}

// Retaining rings: the shaft or bore they are for, their thickness, the
// diameter they spring to and how wide the ring is.
struct Circlip {
    double nominal, thickness, free, width;
};
const std::vector<Circlip>& circlips(bool internal) {
    static const std::vector<Circlip> shaft = {
        {10, 1.0, 9.3, 1.8},  {12, 1.0, 11.0, 1.8}, {15, 1.0, 13.8, 2.2}, {17, 1.0, 15.7, 2.3},
        {20, 1.2, 18.5, 2.6}, {25, 1.2, 23.2, 3.0}, {30, 1.5, 27.9, 3.5}, {35, 1.5, 32.2, 3.9},
        {40, 1.75, 36.5, 4.4}, {50, 2.0, 45.8, 5.1}};
    static const std::vector<Circlip> bore = {
        {10, 1.0, 10.8, 1.4}, {12, 1.0, 13.0, 1.7}, {15, 1.0, 16.2, 2.0}, {17, 1.0, 18.3, 2.1},
        {20, 1.0, 21.5, 2.3}, {25, 1.2, 26.9, 2.7}, {30, 1.2, 32.1, 3.0}, {35, 1.5, 37.8, 3.4},
        {40, 1.75, 43.5, 3.9}, {50, 2.0, 54.2, 4.6}};
    return internal ? bore : shaft;
}

struct Bearing {
    const char* name;
    double bore, outer, width;
};
const std::vector<Bearing>& bearings() {
    static const std::vector<Bearing> table = {
        {"625", 5, 16, 5},    {"626", 6, 19, 6},    {"608", 8, 22, 7},    {"6000", 10, 26, 8},
        {"6001", 12, 28, 8},  {"6002", 15, 32, 9},  {"6003", 17, 35, 10}, {"6004", 20, 42, 12},
        {"6005", 25, 47, 12}, {"6006", 30, 55, 13}, {"6200", 10, 30, 9},  {"6201", 12, 32, 10},
        {"6202", 15, 35, 11}, {"6203", 17, 40, 12}, {"6204", 20, 47, 14}, {"6205", 25, 52, 15},
        {"6206", 30, 62, 16}};
    return table;
}

const std::vector<double>& pinDiameters() {
    static const std::vector<double> table = {2, 3, 4, 5, 6, 8, 10, 12, 16, 20};
    return table;
}

const std::vector<double>& lengths() {
    static const std::vector<double> table = {4,  5,  6,  8,  10, 12, 16, 20,  25,  30,  35,  40, 45,
                                              50, 55, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150};
    return table;
}

// --- drawing the parts -------------------------------------------------

Sketch on(SketchPlane plane, double offset = 0.0) {
    Sketch sketch;
    sketch.plane = plane;
    sketch.offset = offset;
    return sketch;
}

void polygon(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i < points.size(); ++i) {
        sketch.lines.push_back({points[i], points[(i + 1) % points.size()]});
    }
}

// A hexagon 'flats' wide across its flats, centred on the origin.
void hexagon(Sketch& sketch, double flats) {
    std::vector<Point2> corners;
    const double radius = flats / std::sqrt(3.0);
    for (int i = 0; i < 6; ++i) {
        const double angle = kPi / 3.0 * i;
        corners.push_back({radius * std::cos(angle), radius * std::sin(angle)});
    }
    polygon(sketch, corners);
}

FeatureId addSketch(Document& part, Sketch sketch) {
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = std::move(sketch);
    return part.addFeature(std::move(feature));
}

void addFeature(Document& part, FeatureType type, FeatureId sketch, std::map<std::string, double> params) {
    Feature feature;
    feature.type = type;
    feature.sketches = {sketch};
    feature.params = std::move(params);
    part.addFeature(std::move(feature));
}

// Turns a half section drawn on the Front plane about the Y axis.
void turn(Document& part, const std::vector<Point2>& section, bool removes = false) {
    Sketch sketch = on(SketchPlane::Front);
    polygon(sketch, section);
    std::map<std::string, double> params = {
        {"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}};
    if (removes) {
        params["cut"] = 1.0;
    }
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(sketch)), std::move(params));
}

// The half section of a threaded shank that hangs from y = 0 down to
// -length; the top 'plain' of it has no thread. 'top' is what comes before
// the shank on the way from the axis: the outline of a head, or just the axis.
std::vector<Point2> shank(const std::vector<Point2>& top, double diameter, double pitch, double length,
                          double plain) {
    std::vector<Point2> section = top;
    const double radius = diameter / 2.0;
    (void)pitch;
    (void)plain;
    if (section.back().x > 1e-9) {
        section.push_back({radius, 0.0});  // under a head
    } else {
        section = {{0.0, 0.0}, {radius, 0.0}};
    }
    section.push_back({radius, -length});
    section.push_back({0.0, -length});
    return section;
}

// A helical thread on the shank that ends at height 'end' and is threaded
// for 'threaded' up from there, or in a bore that starts there.
void thread(Document& part, double diameter, double pitch, double end, double threaded, bool internal) {
    Sketch sketch = on(SketchPlane::Top, end);
    sketch.circles.push_back({{0.0, 0.0}, diameter / 2.0});
    std::map<std::string, double> params = {
        {"diameter", diameter}, {"pitch", pitch}, {"depth", threaded}, {"flip", 1.0}};
    if (internal) {
        params["internal"] = 1.0;
    }
    addFeature(part, FeatureType::Thread, addSketch(part, std::move(sketch)), std::move(params));
}

// A hexagon socket sunk into the face that looks up at height 'top'.
void socket(Document& part, double flats, double depth, double top) {
    Sketch sketch = on(SketchPlane::Top, top);
    hexagon(sketch, flats);
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", depth}});
}

bool refuse(std::string* error, const std::string& reason) {
    if (error != nullptr) {
        *error = reason;
    }
    return false;
}

bool listed(const std::vector<double>& values, double value) {
    return std::any_of(values.begin(), values.end(), [&](double each) { return std::abs(each - value) < 1e-9; });
}

}  // namespace

const std::vector<ToolboxEntry>& toolboxKinds() {
    static const std::vector<ToolboxEntry> kinds = {
        {ToolboxKind::HexBolt, "hex_bolt", "Hexagon head screw", true},
        {ToolboxKind::SocketCapScrew, "socket_cap_screw", "Socket head cap screw", true},
        {ToolboxKind::CountersunkScrew, "countersunk_screw", "Countersunk socket screw", true},
        {ToolboxKind::SetScrew, "set_screw", "Set screw", true},
        {ToolboxKind::HexNut, "hex_nut", "Hexagon nut", false},
        {ToolboxKind::Washer, "washer", "Plain washer", false},
        {ToolboxKind::ParallelPin, "parallel_pin", "Parallel pin", true},
        {ToolboxKind::ParallelKey, "parallel_key", "Parallel key", true},
        {ToolboxKind::ExternalCirclip, "external_circlip", "Retaining ring for shafts", false},
        {ToolboxKind::InternalCirclip, "internal_circlip", "Retaining ring for bores", false},
        {ToolboxKind::BallBearing, "ball_bearing", "Deep groove ball bearing", false},
    };
    return kinds;
}

const ToolboxEntry* findToolboxKind(const std::string& id) {
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (id == entry.id) {
            return &entry;
        }
    }
    return nullptr;
}

double coarsePitch(double diameter) {
    static const std::map<double, double> more = {{1.6, 0.35}, {2.0, 0.4}, {2.5, 0.45}};
    for (const Metric& row : metric()) {
        if (std::abs(row.d - diameter) < 1e-9) {
            return row.pitch;
        }
    }
    for (const auto& [d, pitch] : more) {
        if (std::abs(d - diameter) < 1e-9) {
            return pitch;
        }
    }
    return 0.0;
}

std::vector<Point2> threadWall(double diameter, double pitch, double from, double to, bool internal) {
    // The ISO profile: an outside thread is cut 0.6134 of the pitch deep,
    // an inside one stands 0.5413 of the pitch proud.
    const double outer = diameter / 2.0;
    const double inner = outer - pitch * (internal ? 0.5413 : 0.6134);
    const double crest = internal ? inner : outer;
    const double root = internal ? outer : inner;
    const double way = to > from ? 1.0 : -1.0;
    const double span = std::abs(to - from);
    std::vector<Point2> wall;
    wall.push_back({crest, from});
    if (pitch <= 0.0 || inner <= 0.0) {
        wall.push_back({crest, to});
        return wall;
    }
    // Whole teeth: crest, root half a pitch on, crest again.
    const int teeth = static_cast<int>(std::floor(span / pitch + 1e-9));
    for (int i = 0; i < teeth; ++i) {
        wall.push_back({root, from + way * (i + 0.5) * pitch});
        wall.push_back({crest, from + way * (i + 1.0) * pitch});
    }
    if (span - teeth * pitch > 1e-6) {
        wall.push_back({crest, to});
    }
    return wall;
}

std::vector<std::string> toolboxSizes(ToolboxKind kind) {
    std::vector<std::string> sizes;
    switch (kind) {
        case ToolboxKind::HexBolt:
        case ToolboxKind::SocketCapScrew:
        case ToolboxKind::CountersunkScrew:
        case ToolboxKind::SetScrew:
        case ToolboxKind::HexNut:
        case ToolboxKind::Washer:
            for (const Metric& row : metric()) {
                sizes.push_back("M" + number(row.d));
            }
            break;
        case ToolboxKind::ParallelPin:
            for (const double d : pinDiameters()) {
                sizes.push_back(number(d));
            }
            break;
        case ToolboxKind::ParallelKey:
            for (const Key& key : keys()) {
                sizes.push_back(number(key.width) + " x " + number(key.height));
            }
            break;
        case ToolboxKind::ExternalCirclip:
        case ToolboxKind::InternalCirclip:
            for (const Circlip& ring : circlips(kind == ToolboxKind::InternalCirclip)) {
                sizes.push_back(number(ring.nominal));
            }
            break;
        case ToolboxKind::BallBearing:
            for (const Bearing& bearing : bearings()) {
                sizes.push_back(bearing.name);
            }
            break;
    }
    return sizes;
}

std::vector<double> toolboxLengths(ToolboxKind kind, const std::string& size) {
    std::vector<double> fitting;
    double low = 0.0, high = 0.0;
    if (const Metric* row = metricOf(size)) {
        switch (kind) {
            case ToolboxKind::HexBolt:
            case ToolboxKind::SocketCapScrew:
                low = row->d * 1.5;
                high = row->d * 12.0;
                break;
            case ToolboxKind::CountersunkScrew:
                low = row->d * 2.0;
                high = row->d * 10.0;
                break;
            case ToolboxKind::SetScrew:
                low = row->d;
                high = row->d * 5.0;
                break;
            default:
                return fitting;
        }
    } else if (kind == ToolboxKind::ParallelPin) {
        const double d = std::atof(size.c_str());
        low = d * 2.0;
        high = d * 10.0;
    } else if (kind == ToolboxKind::ParallelKey) {
        const double width = std::atof(size.c_str());
        low = width * 2.0;
        high = width * 10.0;
    } else {
        return fitting;
    }
    for (const double length : lengths()) {
        if (length >= low - 1e-9 && length <= high + 1e-9) {
            fitting.push_back(length);
        }
    }
    return fitting;
}

std::string toolboxDesignation(Standard standard, ToolboxKind kind, const std::string& size, double length) {
    const bool iso = standard == Standard::Iso;
    std::string norm;
    switch (kind) {
        case ToolboxKind::HexBolt:          norm = iso ? "ISO 4017" : "DIN 933"; break;
        case ToolboxKind::SocketCapScrew:   norm = iso ? "ISO 4762" : "DIN 912"; break;
        case ToolboxKind::CountersunkScrew: norm = iso ? "ISO 10642" : "DIN 7991"; break;
        case ToolboxKind::SetScrew:         norm = iso ? "ISO 4026" : "DIN 913"; break;
        case ToolboxKind::HexNut:           norm = iso ? "ISO 4032" : "DIN 934"; break;
        case ToolboxKind::Washer:           norm = iso ? "ISO 7089" : "DIN 125"; break;
        case ToolboxKind::ParallelPin:      norm = iso ? "ISO 2338" : "DIN 7"; break;
        case ToolboxKind::ParallelKey:      norm = iso ? "ISO 773" : "DIN 6885"; break;
        case ToolboxKind::ExternalCirclip:  norm = "DIN 471"; break;  // ISO has no standard of its own
        case ToolboxKind::InternalCirclip:  norm = "DIN 472"; break;
        case ToolboxKind::BallBearing:      norm = iso ? "ISO 15" : "DIN 625"; break;
    }
    std::string text = norm + " - " + size;
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (entry.kind == kind && entry.hasLength) {
            text += " x " + number(length);
        }
    }
    return text;
}

std::optional<Document> toolboxPart(Standard standard, ToolboxKind kind, const std::string& size,
                                    double length, std::string* error) {
    const std::vector<std::string> sizes = toolboxSizes(kind);
    if (std::find(sizes.begin(), sizes.end(), size) == sizes.end()) {
        refuse(error, "there is no size '" + size + "' of this part");
        return std::nullopt;
    }
    const std::vector<double> fitting = toolboxLengths(kind, size);
    if (!fitting.empty() && !listed(fitting, length)) {
        refuse(error, "size " + size + " does not come " + number(length) + " mm long");
        return std::nullopt;
    }
    const bool iso = standard == Standard::Iso;
    Document part(DocumentType::Part, toolboxDesignation(standard, kind, size, length));
    Appearance steel;
    steel.material = "steel";
    part.setAppearance(steel);
    const Metric* m = metricOf(size);

    switch (kind) {
        case ToolboxKind::HexBolt: {
            Sketch head = on(SketchPlane::Top);
            hexagon(head, iso ? m->hexIso : m->hexDin);
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(head)), {{"depth", m->headHeight}});
            turn(part, shank({{0.0, 0.0}}, m->d, m->pitch, length, 0.0));
            thread(part, m->d, m->pitch, -length, length - m->pitch, false);  // runs out just under the head
            break;
        }
        case ToolboxKind::SocketCapScrew: {
            // Threaded for twice the diameter and 6 mm more, or all the way when short.
            const double threaded = 2.0 * m->d + 6.0;
            const double plain = length > threaded + 2.0 * m->pitch ? length - threaded : 0.0;
            turn(part, shank({{0.0, m->d}, {m->capHead / 2.0, m->d}, {m->capHead / 2.0, 0.0}}, m->d, m->pitch,
                             length, plain));
            socket(part, m->capSocket, m->capSocketDepth, m->d);
            thread(part, m->d, m->pitch, -length, length - std::max(plain, m->pitch), false);
            break;
        }
        case ToolboxKind::CountersunkScrew: {
            // The length of a countersunk screw counts its head. A 90 degree cone.
            const double cone = m->sunkHead / 2.0 - m->d / 2.0;
            turn(part, {{0.0, 0.0}, {m->sunkHead / 2.0, 0.0}, {m->d / 2.0, -cone}, {m->d / 2.0, -length},
                        {0.0, -length}});
            socket(part, m->sunkSocket, m->sunkDepth, 0.0);
            thread(part, m->d, m->pitch, -length, length - cone - m->pitch, false);
            break;
        }
        case ToolboxKind::SetScrew: {
            turn(part, shank({{0.0, 0.0}}, m->d, m->pitch, length, 0.0));
            socket(part, m->setSocket, std::min(m->setDepth, length * 0.6), 0.0);
            thread(part, m->d, m->pitch, -length, length + m->pitch, false);
            break;
        }
        case ToolboxKind::HexNut: {
            const double height = iso ? m->nutIso : m->nutDin;
            Sketch body = on(SketchPlane::Top);
            hexagon(body, iso ? m->hexIso : m->hexDin);
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(body)), {{"depth", height}});
            // Bored to the tap drill size, then threaded right through.
            Sketch bore = on(SketchPlane::Top);
            bore.circles.push_back({{0.0, 0.0}, m->d / 2.0 - 0.5413 * m->pitch});
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(bore)), {{"depth", height}, {"through", 1.0}});
            thread(part, m->d, m->pitch, 0.0, height + m->pitch, true);
            break;
        }
        case ToolboxKind::Washer: {
            Sketch ring = on(SketchPlane::Top);
            ring.circles.push_back({{0.0, 0.0}, m->washerOuter / 2.0});
            ring.circles.push_back({{0.0, 0.0}, m->washerBore / 2.0});
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(ring)), {{"depth", m->washerHeight}});
            break;
        }
        case ToolboxKind::ParallelPin: {
            Sketch round = on(SketchPlane::Top);
            round.circles.push_back({{0.0, 0.0}, std::atof(size.c_str()) / 2.0});
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(round)), {{"depth", length}});
            break;
        }
        case ToolboxKind::ParallelKey: {
            const auto row = std::find_if(keys().begin(), keys().end(), [&](const Key& key) {
                return size == number(key.width) + " x " + number(key.height);
            });
            const double half = row->width / 2.0;
            const double reach = length / 2.0 - half;  // from the middle to the centre of a round end
            Sketch outline = on(SketchPlane::Top);
            outline.lines.push_back({{-reach, -half}, {reach, -half}});
            outline.lines.push_back({{reach, half}, {-reach, half}});
            outline.arcs.push_back({{reach, 0.0}, {reach, -half}, {reach, half}});
            outline.arcs.push_back({{-reach, 0.0}, {-reach, half}, {-reach, -half}});
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(outline)), {{"depth", row->height}});
            break;
        }
        case ToolboxKind::ExternalCirclip:
        case ToolboxKind::InternalCirclip: {
            const bool internal = kind == ToolboxKind::InternalCirclip;
            const auto& table = circlips(internal);
            const auto row = std::find_if(table.begin(), table.end(),
                                          [&](const Circlip& ring) { return size == number(ring.nominal); });
            const double inner = internal ? row->free / 2.0 - row->width : row->free / 2.0;
            const double outer = inner + row->width;
            Sketch ring = on(SketchPlane::Top);
            ring.circles.push_back({{0.0, 0.0}, outer});
            ring.circles.push_back({{0.0, 0.0}, inner});
            addFeature(part, FeatureType::Extrude, addSketch(part, std::move(ring)), {{"depth", row->thickness}});
            // The gap the ring opens at.
            const double gap = std::max(row->width, row->nominal * 0.12);
            Sketch opening = on(SketchPlane::Top);
            polygon(opening, {{0.0, -gap / 2.0}, {outer * 1.5, -gap / 2.0}, {outer * 1.5, gap / 2.0}, {0.0, gap / 2.0}});
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(opening)),
                       {{"depth", row->thickness}, {"through", 1.0}});
            break;
        }
        case ToolboxKind::BallBearing: {
            const auto row = std::find_if(bearings().begin(), bearings().end(),
                                          [&](const Bearing& bearing) { return size == bearing.name; });
            // A sealed bearing: two rings and, set back a little, the seals between them.
            const double ri = row->bore / 2.0, ro = row->outer / 2.0, b = row->width;
            const double ring = (ro - ri) * 0.3, back = b * 0.08;
            turn(part, {{ri, 0.0},          {ri + ring, 0.0},      {ri + ring, back},     {ro - ring, back},
                        {ro - ring, 0.0},   {ro, 0.0},             {ro, b},               {ro - ring, b},
                        {ro - ring, b - back}, {ri + ring, b - back}, {ri + ring, b},     {ri, b}});
            break;
        }
    }
    return part;
}

}  // namespace ctrl3d::core
