#include "ctrl3d/io/FreeCadImport.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <memory>
#include <set>

#include "Zip.h"
#include "ctrl3d/io/DocumentFile.h"

namespace ctrl3d::io {

namespace {

using core::Transform;

std::filesystem::path pathOf(const std::string& utf8) {
    return std::filesystem::path(std::u8string(utf8.begin(), utf8.end()));
}

std::string utf8Of(const std::filesystem::path& path) {
    const std::u8string text = path.generic_u8string();
    return std::string(text.begin(), text.end());
}

// --- A small XML reader: elements and attributes, which is all FreeCAD uses.

struct XmlNode {
    std::string name;
    std::map<std::string, std::string> attributes;
    std::vector<std::unique_ptr<XmlNode>> children;

    const XmlNode* child(const std::string& wanted) const {
        for (const auto& node : children) {
            if (node->name == wanted) {
                return node.get();
            }
        }
        return nullptr;
    }
    std::string attribute(const std::string& key, const std::string& fallback = {}) const {
        const auto it = attributes.find(key);
        return it == attributes.end() ? fallback : it->second;
    }
};

std::string decodeEntities(const std::string& text) {
    if (text.find('&') == std::string::npos) {
        return text;
    }
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] != '&') {
            out.push_back(text[i]);
            continue;
        }
        const std::size_t end = text.find(';', i);
        if (end == std::string::npos || end - i > 10) {
            out.push_back('&');
            continue;
        }
        const std::string entity = text.substr(i + 1, end - i - 1);
        if (entity == "amp") out.push_back('&');
        else if (entity == "lt") out.push_back('<');
        else if (entity == "gt") out.push_back('>');
        else if (entity == "quot") out.push_back('"');
        else if (entity == "apos") out.push_back('\'');
        else if (!entity.empty() && entity[0] == '#') {
            const bool hex = entity.size() > 1 && (entity[1] == 'x' || entity[1] == 'X');
            const unsigned long code = std::strtoul(entity.c_str() + (hex ? 2 : 1), nullptr, hex ? 16 : 10);
            // UTF-8 encode.
            if (code < 0x80) {
                out.push_back(static_cast<char>(code));
            } else if (code < 0x800) {
                out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            } else if (code < 0x10000) {
                out.push_back(static_cast<char>(0xE0 | (code >> 12)));
                out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            } else {
                out.push_back(static_cast<char>(0xF0 | (code >> 18)));
                out.push_back(static_cast<char>(0x80 | ((code >> 12) & 0x3F)));
                out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            }
        } else {
            out.append(text, i, end - i + 1);
        }
        i = end;
    }
    return out;
}

// Parses the document into a tree. Text between elements is ignored.
std::unique_ptr<XmlNode> parseXml(const std::string& text) {
    auto root = std::make_unique<XmlNode>();
    std::vector<XmlNode*> open = {root.get()};
    std::size_t i = 0;
    const std::size_t size = text.size();
    const auto isSpace = [](char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; };
    while (i < size) {
        const std::size_t tag = text.find('<', i);
        if (tag == std::string::npos) {
            break;
        }
        if (text.compare(tag, 4, "<!--") == 0) {
            const std::size_t end = text.find("-->", tag + 4);
            if (end == std::string::npos) break;
            i = end + 3;
            continue;
        }
        if (text.compare(tag, 9, "<![CDATA[") == 0) {
            const std::size_t end = text.find("]]>", tag + 9);
            if (end == std::string::npos) break;
            i = end + 3;
            continue;
        }
        if (tag + 1 < size && (text[tag + 1] == '?' || text[tag + 1] == '!')) {
            const std::size_t end = text.find('>', tag);
            if (end == std::string::npos) break;
            i = end + 1;
            continue;
        }
        if (tag + 1 < size && text[tag + 1] == '/') {
            const std::size_t end = text.find('>', tag);
            if (end == std::string::npos) break;
            if (open.size() > 1) {
                open.pop_back();
            }
            i = end + 1;
            continue;
        }
        // An opening tag: name, then attributes.
        std::size_t p = tag + 1;
        const std::size_t nameStart = p;
        while (p < size && !isSpace(text[p]) && text[p] != '>' && text[p] != '/') {
            ++p;
        }
        auto node = std::make_unique<XmlNode>();
        node->name = text.substr(nameStart, p - nameStart);
        bool selfClosing = false;
        while (p < size) {
            while (p < size && isSpace(text[p])) {
                ++p;
            }
            if (p >= size) break;
            if (text[p] == '>') {
                ++p;
                break;
            }
            if (text[p] == '/') {
                selfClosing = true;
                ++p;
                continue;
            }
            const std::size_t keyStart = p;
            while (p < size && text[p] != '=' && !isSpace(text[p]) && text[p] != '>' && text[p] != '/') {
                ++p;
            }
            const std::string key = text.substr(keyStart, p - keyStart);
            while (p < size && isSpace(text[p])) {
                ++p;
            }
            if (p < size && text[p] == '=') {
                ++p;
                while (p < size && isSpace(text[p])) {
                    ++p;
                }
                if (p < size && (text[p] == '"' || text[p] == '\'')) {
                    const char quote = text[p];
                    const std::size_t valueStart = p + 1;
                    const std::size_t valueEnd = text.find(quote, valueStart);
                    if (valueEnd == std::string::npos) {
                        p = size;
                        break;
                    }
                    node->attributes[key] = decodeEntities(text.substr(valueStart, valueEnd - valueStart));
                    p = valueEnd + 1;
                }
            } else if (key.empty()) {
                ++p;  // something unexpected: step over it
            }
        }
        XmlNode* added = node.get();
        open.back()->children.push_back(std::move(node));
        if (!selfClosing) {
            open.push_back(added);
        }
        i = p;
    }
    return root;
}

// --- What is read from a FreeCAD document.

struct FcObject {
    std::string name;
    std::string type;
    std::string label;
    bool hasPlacement = false;
    Transform placement;
    bool hasLinkPlacement = false;
    Transform linkPlacement;
    std::string shapeFile;              // entry in the archive, or empty
    std::vector<std::string> group;     // children of a container
    std::string linkTarget;             // App::Link: object name
    std::string linkFile;               // App::Link: other document, or empty
    int elementCount = 0;               // App::Link arrays
    std::vector<std::string> consumes;  // objects this one is built from
    int visible = -1;                   // 1 shown, 0 hidden, -1 unknown
    std::uint32_t color = 0;
    const XmlNode* properties = nullptr;  // every property, for the feature history
    std::string tip;                    // PartDesign::Body: its last active feature

    // The element inside a property, e.g. the <Float> of "Length".
    const XmlNode* value(const std::string& property, const std::string& element) const {
        if (properties == nullptr) {
            return nullptr;
        }
        for (const auto& node : properties->children) {
            if (node->name == "Property" && node->attribute("name") == property) {
                return node->child(element);
            }
        }
        return nullptr;
    }
    bool has(const std::string& property) const {
        if (properties == nullptr) {
            return false;
        }
        for (const auto& node : properties->children) {
            if (node->name == "Property" && node->attribute("name") == property) {
                return true;
            }
        }
        return false;
    }
};

struct FcDocument {
    std::string path;
    std::string stem;
    ZipArchive archive;
    std::unique_ptr<XmlNode> xml;  // kept: the objects point into it
    std::vector<std::string> order;
    std::map<std::string, FcObject> objects;
    std::set<std::string> children;  // objects that sit in a container
    std::set<std::string> consumed;
};

double number(const XmlNode& node, const char* key, double fallback = 0.0) {
    const auto it = node.attributes.find(key);
    if (it == node.attributes.end() || it->second.empty()) {
        return fallback;
    }
    return std::strtod(it->second.c_str(), nullptr);
}

Transform placementOf(const XmlNode& node) {
    // Position and a unit quaternion (x, y, z, w).
    Transform t;
    const double x = number(node, "Q0"), y = number(node, "Q1"), z = number(node, "Q2");
    double w = number(node, "Q3", 1.0);
    const double length = std::sqrt(x * x + y * y + z * z + w * w);
    double qx = x, qy = y, qz = z;
    if (length > 1e-12) {
        qx /= length;
        qy /= length;
        qz /= length;
        w /= length;
    } else {
        qx = qy = qz = 0.0;
        w = 1.0;
    }
    t.m = {1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * w),     2 * (qx * qz + qy * w),     number(node, "Px"),
           2 * (qx * qy + qz * w),     1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * w),     number(node, "Py"),
           2 * (qx * qz - qy * w),     2 * (qy * qz + qx * w),     1 - 2 * (qx * qx + qy * qy), number(node, "Pz")};
    return t;
}

// Names of the objects a link-like property refers to.
void collectLinks(const XmlNode& node, std::vector<std::string>& names) {
    for (const auto& child : node.children) {
        if (child->name == "Link") {
            const std::string value = child->attribute("value", child->attribute("obj"));
            if (!value.empty()) {
                names.push_back(value);
            }
        } else if (child->name == "LinkSub" || child->name == "XLink") {
            const std::string value = child->attribute("value", child->attribute("name"));
            if (!value.empty() && child->attribute("file").empty()) {
                names.push_back(value);
            }
        }
        collectLinks(*child, names);
    }
}

bool isTrue(const std::string& value) {
    return value == "true" || value == "1" || value == "True";
}

void readObjectProperties(const XmlNode& properties, FcObject& object) {
    object.properties = &properties;
    static const std::set<std::string> consuming = {"Base",    "Tool",     "Shapes", "Source",
                                                    "Sources", "Profile",  "Sections", "Spine",
                                                    "Objects", "BaseFeature", "Links"};
    for (const auto& property : properties.children) {
        if (property->name != "Property") {
            continue;
        }
        const std::string name = property->attribute("name");
        if (name == "Label") {
            if (const XmlNode* value = property->child("String")) {
                object.label = value->attribute("value");
            }
        } else if (name == "Placement" || name == "LinkPlacement") {
            if (const XmlNode* value = property->child("PropertyPlacement")) {
                if (name == "Placement") {
                    object.placement = placementOf(*value);
                    object.hasPlacement = true;
                } else {
                    object.linkPlacement = placementOf(*value);
                    object.hasLinkPlacement = true;
                }
            }
        } else if (name == "Shape") {
            if (const XmlNode* value = property->child("Part")) {
                object.shapeFile = value->attribute("file");
            }
        } else if (name == "Group" || name == "ElementList" || name == "OriginFeatures") {
            collectLinks(*property, object.group);
        } else if (name == "LinkedObject") {
            if (const XmlNode* value = property->child("XLink")) {
                object.linkTarget = value->attribute("name");
                object.linkFile = value->attribute("file");
            } else if (const XmlNode* plain = property->child("Link")) {
                object.linkTarget = plain->attribute("value");
            }
        } else if (name == "Tip") {
            if (const XmlNode* value = property->child("Link")) {
                object.tip = value->attribute("value");
            }
        } else if (name == "ElementCount") {
            if (const XmlNode* value = property->child("Integer")) {
                object.elementCount = static_cast<int>(number(*value, "value"));
            }
        } else if (name == "Visibility") {
            if (const XmlNode* value = property->child("Bool")) {
                object.visible = isTrue(value->attribute("value")) ? 1 : 0;
            }
        } else if (consuming.count(name) != 0) {
            collectLinks(*property, object.consumes);
        }
    }
}

bool loadDocument(const std::string& path, FcDocument& document, std::string& error) {
    document.path = path;
    document.stem = utf8Of(pathOf(path).stem());
    if (!document.archive.open(path, error)) {
        return false;
    }
    std::string xml;
    if (!document.archive.read("Document.xml", xml, error)) {
        error = "this is not a FreeCAD document (no Document.xml)";
        return false;
    }
    document.xml = parseXml(xml);
    const XmlNode* top = document.xml->child("Document");
    if (top == nullptr) {
        error = "the FreeCAD document could not be read";
        return false;
    }
    if (const XmlNode* objects = top->child("Objects")) {
        for (const auto& node : objects->children) {
            if (node->name == "Object") {
                FcObject object;
                object.name = node->attribute("name");
                object.type = node->attribute("type");
                object.label = object.name;
                document.order.push_back(object.name);
                document.objects[object.name] = std::move(object);
            }
        }
    }
    if (const XmlNode* data = top->child("ObjectData")) {
        for (const auto& node : data->children) {
            const auto found = document.objects.find(node->attribute("name"));
            const XmlNode* properties = node->child("Properties");
            if (node->name == "Object" && found != document.objects.end() && properties != nullptr) {
                readObjectProperties(*properties, found->second);
            }
        }
    }
    // What the user saw: visibility and colour live in the view document.
    std::string gui, ignored;
    if (document.archive.read("GuiDocument.xml", gui, ignored)) {
        const std::unique_ptr<XmlNode> guiRoot = parseXml(gui);
        const XmlNode* guiTop = guiRoot->child("Document");
        const XmlNode* providers = guiTop != nullptr ? guiTop->child("ViewProviderData") : nullptr;
        if (providers != nullptr) {
            for (const auto& provider : providers->children) {
                const auto found = document.objects.find(provider->attribute("name"));
                const XmlNode* properties = provider->child("Properties");
                if (found == document.objects.end() || properties == nullptr) {
                    continue;
                }
                for (const auto& property : properties->children) {
                    const std::string name = property->attribute("name");
                    if (name == "Visibility") {
                        if (const XmlNode* value = property->child("Bool")) {
                            found->second.visible = isTrue(value->attribute("value")) ? 1 : 0;
                        }
                    } else if (name == "ShapeAppearance") {
                        // FreeCAD 1.0: a list of materials in a file of its
                        // own. Each is four packed colours (ambient, diffuse,
                        // specular, emissive) and two floats, after a count;
                        // the diffuse colour of the first one is the shape's.
                        const XmlNode* list = property->child("MaterialList");
                        std::string bytes, problem;
                        if (list != nullptr && !list->attribute("file").empty() &&
                            document.archive.read(list->attribute("file"), bytes, problem) &&
                            bytes.size() >= 12) {
                            const auto byte = [&](std::size_t i) {
                                return static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[i]));
                            };
                            const std::uint32_t count =
                                byte(0) | (byte(1) << 8) | (byte(2) << 16) | (byte(3) << 24);
                            // The packed value is red, green, blue, alpha
                            // from its top byte down, stored low byte first.
                            const std::uint32_t rgb = (byte(11) << 16) | (byte(10) << 8) | byte(9);
                            if (count >= 1 && rgb != 0xCCCCCCu) {  // not FreeCAD's default grey
                                found->second.color = 0xFF000000u | rgb;
                            }
                        }
                    } else if (name == "ShapeColor") {
                        if (const XmlNode* value = property->child("PropertyColor")) {
                            // Packed red, green, blue, alpha. FreeCAD's default grey means "no colour".
                            const unsigned long packed =
                                std::strtoul(value->attribute("value", "0").c_str(), nullptr, 10);
                            if (packed != 0 && packed != 3435973887ul) {
                                found->second.color =
                                    0xFF000000u | static_cast<std::uint32_t>((packed >> 8) & 0xFFFFFFu);
                            }
                        }
                    }
                }
            }
        }
    }
    for (const auto& [name, object] : document.objects) {
        for (const std::string& child : object.group) {
            document.children.insert(child);
        }
        for (const std::string& used : object.consumes) {
            document.consumed.insert(used);
        }
    }
    return true;
}

bool startsWith(const std::string& text, const char* prefix) {
    return text.rfind(prefix, 0) == 0;
}

// Objects that are never solids of their own.
bool isHelper(const FcObject& object) {
    static const char* prefixes[] = {"Sketcher::",    "Spreadsheet::", "TechDraw::", "Image::",
                                     "App::Origin",   "App::Line",     "App::Plane", "App::Point",
                                     "App::Text",     "App::VarSet",   "Assembly::Joint",
                                     "Assembly::ViewGroup", "Assembly::BomObject", "Measure::",
                                     "Materials::",   "Fem::",         "Path::",     "Drawing::"};
    for (const char* prefix : prefixes) {
        if (startsWith(object.type, prefix)) {
            return true;
        }
    }
    return object.type == "PartDesign::Plane" || object.type == "PartDesign::Line" ||
           object.type == "PartDesign::Point" || object.type == "PartDesign::CoordinateSystem" ||
           object.type == "PartDesign::ShapeBinder" || object.type == "PartDesign::SubShapeBinder" ||
           object.type == "Part::Part2DObject" || object.type == "Part::Part2DObjectPython";
}

// FreeCAD writes a shape together with the placement of its object. The
// importer places objects itself, so that outer location is taken off: the
// last line of a B-rep file names the top shape and its location, and
// location 0 is "none".
std::string withoutLocation(std::string brep) {
    std::size_t end = brep.size();
    while (end > 0 && (brep[end - 1] == '\n' || brep[end - 1] == '\r' || brep[end - 1] == ' ')) {
        --end;
    }
    const std::size_t lineStart = brep.rfind('\n', end == 0 ? 0 : end - 1);
    const std::size_t start = lineStart == std::string::npos ? 0 : lineStart + 1;
    const std::size_t space = brep.rfind(' ', end == 0 ? 0 : end - 1);
    if (end == 0 || space == std::string::npos || space < start || start >= end ||
        (brep[start] != '+' && brep[start] != '-')) {
        return brep;
    }
    for (std::size_t i = space + 1; i < end; ++i) {
        if (brep[i] < '0' || brep[i] > '9') {
            return brep;
        }
    }
    return brep.substr(0, space + 1) + "0\n";
}

double floatOf(const FcObject& object, const char* property, double fallback = 0.0) {
    const XmlNode* value = object.value(property, "Float");
    return value != nullptr ? number(*value, "value", fallback) : fallback;
}

int integerOf(const FcObject& object, const char* property, int fallback = 0) {
    const XmlNode* value = object.value(property, "Integer");
    return value != nullptr ? static_cast<int>(number(*value, "value", fallback)) : fallback;
}

bool boolOf(const FcObject& object, const char* property, bool fallback = false) {
    const XmlNode* value = object.value(property, "Bool");
    return value != nullptr ? isTrue(value->attribute("value")) : fallback;
}

// A FreeCAD sketch as a ctrl3CAD sketch, and how its pieces map across.
struct ConvertedSketch {
    core::Sketch sketch;
    double normalSign = 1.0;  // +1 when FreeCAD's sketch normal is the plane's own
    // Lines a feature can turn about, as point and direction in our sketch
    // coordinates: FreeCAD's sketch axes, its construction lines in their
    // order, and the model's X, Y and Z axes where they lie in the plane.
    struct Axis {
        core::Point2 point;
        core::Point2 direction;
    };
    Axis horizontal, vertical;
    std::vector<Axis> construction;
    std::optional<Axis> global[3];
};

// Converts a sketch made of lines, circles and arcs. Construction geometry is dropped.
bool convertSketch(const FcObject& object, ConvertedSketch& out) {
    using core::ConstraintType;
    using core::Point2;
    using core::PointKind;
    using core::PointRef;
    const XmlNode* list = object.value("Geometry", "GeometryList");
    if (list == nullptr || !object.hasPlacement) {
        return false;
    }
    const std::array<double, 12>& m = object.placement.m;
    const double u[3] = {m[0], m[4], m[8]}, v[3] = {m[1], m[5], m[9]}, n[3] = {m[2], m[6], m[10]};
    const double origin[3] = {m[3], m[7], m[11]};
    int axis = -1;
    for (int k = 0; k < 3; ++k) {
        if (std::abs(std::abs(n[k]) - 1.0) < 1e-9) {
            axis = k;
        }
    }
    // The axes of our plane; see core::SketchPlane. 'base' is where our
    // sketch origin sits and 'normal' is our plane normal.
    double px[3] = {1, 0, 0}, py[3] = {0, 1, 0}, base[3] = {0, 0, 0}, normal[3] = {0, 0, 0};
    core::Sketch& sketch = out.sketch;
    if (axis < 0) {
        // A slanted plane: the sketch keeps FreeCAD's own frame.
        sketch.frame = core::makeFrame({origin[0], origin[1], origin[2]}, {u[0], u[1], u[2]},
                                       {v[0], v[1], v[2]});
        if (!sketch.frame) {
            return false;
        }
        for (int k = 0; k < 3; ++k) {
            px[k] = sketch.frame->x[static_cast<std::size_t>(k)];
            py[k] = sketch.frame->y[static_cast<std::size_t>(k)];
            base[k] = origin[k];
            normal[k] = sketch.frame->normal[static_cast<std::size_t>(k)];
        }
    } else if (axis == 2) {
        sketch.plane = core::SketchPlane::Front;
    } else if (axis == 1) {
        sketch.plane = core::SketchPlane::Top;
        py[1] = 0;
        py[2] = -1;
    } else {
        sketch.plane = core::SketchPlane::Right;
        px[0] = 0;
        px[2] = -1;
    }
    if (axis >= 0) {
        sketch.offset = origin[axis];
        out.normalSign = n[axis] > 0.0 ? 1.0 : -1.0;
        base[axis] = origin[axis];
        normal[axis] = 1.0;
    }
    const bool reflected = out.normalSign < 0.0;
    const auto dot = [](const double a[3], const double b[3]) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    const auto toPlane = [&](double x, double y) {
        const double p[3] = {origin[0] + x * u[0] + y * v[0] - base[0],
                             origin[1] + x * u[1] + y * v[1] - base[1],
                             origin[2] + x * u[2] + y * v[2] - base[2]};
        return Point2{dot(p, px), dot(p, py)};
    };
    const auto axisThrough = [&](double x1, double y1, double x2, double y2) {
        const Point2 a = toPlane(x1, y1), b = toPlane(x2, y2);
        return ConvertedSketch::Axis{a, Point2{b.x - a.x, b.y - a.y}};
    };
    out.horizontal = axisThrough(0, 0, 1, 0);
    out.vertical = axisThrough(0, 0, 0, 1);
    for (int i = 0; i < 3; ++i) {
        double direction[3] = {0, 0, 0};
        direction[i] = 1.0;
        // An axis of the model lies in the plane when the plane passes
        // through the model origin and the axis is square to its normal.
        if (std::abs(dot(direction, normal)) < 1e-9 && std::abs(dot(base, normal)) < 1e-9) {
            out.global[i] = ConvertedSketch::Axis{Point2{-dot(base, px), -dot(base, py)},
                                                  Point2{dot(direction, px), dot(direction, py)}};
        }
    }
    // Horizontal in FreeCAD's sketch is horizontal or vertical in ours when
    // the sketch is not turned within its plane by an odd angle.
    const double ux = dot(u, px), uy = dot(u, py);
    const bool aligned = std::abs(std::abs(ux) - 1.0) < 1e-9 || std::abs(std::abs(uy) - 1.0) < 1e-9;
    const bool swapped = std::abs(std::abs(uy) - 1.0) < 1e-9;

    enum class Kind { None, Line, Circle, Arc };
    std::vector<std::pair<Kind, int>> entity;  // per FreeCAD geometry index
    for (const auto& geometry : list->children) {
        if (geometry->name != "Geometry") {
            continue;
        }
        bool construction = false;
        if (const XmlNode* flag = geometry->child("Construction")) {
            construction = isTrue(flag->attribute("value"));
        }
        if (const XmlNode* extensions = geometry->child("GeoExtensions")) {
            for (const auto& extension : extensions->children) {
                const std::string flags = extension->attribute("geometryModeFlags");
                if (flags.size() >= 2 && flags[flags.size() - 2] == '1') {
                    construction = true;
                }
            }
        }
        const std::string type = geometry->attribute("type");
        if (construction && type == "Part::GeomLineSegment" &&
            geometry->child("LineSegment") != nullptr) {
            const XmlNode& line = *geometry->child("LineSegment");
            out.construction.push_back(axisThrough(number(line, "StartX"), number(line, "StartY"),
                                                   number(line, "EndX"), number(line, "EndY")));
        }
        if (construction || type == "Part::GeomPoint") {
            entity.emplace_back(Kind::None, -1);
            continue;
        }
        if (type == "Part::GeomLineSegment" && geometry->child("LineSegment") != nullptr) {
            const XmlNode& line = *geometry->child("LineSegment");
            sketch.lines.push_back({toPlane(number(line, "StartX"), number(line, "StartY")),
                                    toPlane(number(line, "EndX"), number(line, "EndY"))});
            entity.emplace_back(Kind::Line, static_cast<int>(sketch.lines.size()) - 1);
        } else if (type == "Part::GeomCircle" && geometry->child("Circle") != nullptr) {
            const XmlNode& circle = *geometry->child("Circle");
            sketch.circles.push_back({toPlane(number(circle, "CenterX"), number(circle, "CenterY")),
                                      number(circle, "Radius")});
            entity.emplace_back(Kind::Circle, static_cast<int>(sketch.circles.size()) - 1);
        } else if (type == "Part::GeomArcOfCircle" && geometry->child("ArcOfCircle") != nullptr) {
            const XmlNode& arc = *geometry->child("ArcOfCircle");
            if (number(arc, "NormalZ", 1.0) < 0.0) {
                return false;
            }
            const double cx = number(arc, "CenterX"), cy = number(arc, "CenterY");
            const double radius = number(arc, "Radius");
            const double start = number(arc, "StartAngle"), end = number(arc, "EndAngle");
            Point2 a = toPlane(cx + radius * std::cos(start), cy + radius * std::sin(start));
            Point2 b = toPlane(cx + radius * std::cos(end), cy + radius * std::sin(end));
            if (reflected) {
                std::swap(a, b);  // seen from the other side the arc runs the other way
            }
            sketch.arcs.push_back({toPlane(cx, cy), a, b});
            entity.emplace_back(Kind::Arc, static_cast<int>(sketch.arcs.size()) - 1);
        } else {
            return false;  // an ellipse, a spline...: not something we can rebuild
        }
    }
    if (sketch.lines.empty() && sketch.circles.empty() && sketch.arcs.empty()) {
        return false;
    }

    // Constraints, as far as they have a counterpart. The geometry is already
    // solved, so leaving some out only makes the sketch less constrained.
    const XmlNode* constraints = object.value("Constraints", "ConstraintList");
    if (constraints == nullptr) {
        return true;
    }
    const auto entityOf = [&](int index) {
        return index >= 0 && index < static_cast<int>(entity.size())
                   ? entity[static_cast<std::size_t>(index)]
                   : std::make_pair(Kind::None, -1);
    };
    const auto pointOf = [&](int geometry, int position, PointRef& ref) {
        if (geometry == -1 && position == 1) {
            // The origin of the FreeCAD sketch.
            const Point2 at = toPlane(0.0, 0.0);
            if (std::hypot(at.x, at.y) < 1e-9) {
                ref.kind = PointKind::Origin;
            } else {
                ref.kind = PointKind::Fixed;
                ref.at = at;
            }
            return true;
        }
        const auto [kind, index] = entityOf(geometry);
        ref.index = index;
        if (kind == Kind::Line && (position == 1 || position == 2)) {
            ref.kind = position == 1 ? PointKind::LineStart : PointKind::LineEnd;
            return true;
        }
        if (kind == Kind::Circle && position == 3) {
            ref.kind = PointKind::CircleCenter;
            return true;
        }
        if (kind == Kind::Arc && position >= 1 && position <= 3) {
            const bool start = (position == 1) != reflected;
            ref.kind = position == 3 ? PointKind::ArcCenter
                       : start       ? PointKind::ArcStart
                                     : PointKind::ArcEnd;
            return true;
        }
        return false;
    };
    const auto middle = [](const Point2& a, const Point2& b) {
        return Point2{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0};
    };
    for (const auto& node : constraints->children) {
        if (node->name != "Constrain" || node->attribute("IsDriving", "1") != "1" ||
            node->attribute("IsActive", "1") != "1") {
            continue;
        }
        const int type = static_cast<int>(number(*node, "Type"));
        const int first = static_cast<int>(number(*node, "First", -2000));
        const int firstPos = static_cast<int>(number(*node, "FirstPos"));
        const int second = static_cast<int>(number(*node, "Second", -2000));
        const int secondPos = static_cast<int>(number(*node, "SecondPos"));
        const double value = std::abs(number(*node, "Value"));
        const auto [kind1, index1] = entityOf(first);
        const auto [kind2, index2] = entityOf(second);
        core::SketchConstraint c;
        bool keep = false;
        switch (type) {
            case 2:   // horizontal
            case 3:   // vertical
                if (aligned && kind1 == Kind::Line && firstPos == 0 && second == -2000) {
                    const bool horizontal = (type == 2) != swapped;
                    c.type = horizontal ? ConstraintType::Horizontal : ConstraintType::Vertical;
                    c.entity = index1;
                    keep = true;
                }
                break;
            case 4:   // parallel
            case 10:  // perpendicular
                if (kind1 == Kind::Line && kind2 == Kind::Line && firstPos == 0 && secondPos == 0) {
                    c.type = type == 4 ? ConstraintType::Parallel : ConstraintType::Perpendicular;
                    c.entity = index1;
                    c.entity2 = index2;
                    keep = true;
                }
                break;
            case 13:  // point on object
                if (kind2 == Kind::Line && secondPos == 0 && pointOf(first, firstPos, c.a)) {
                    c.type = ConstraintType::PointOnLine;
                    c.entity = index2;
                    keep = true;
                }
                break;
            case 12:  // equal
                if (kind1 == Kind::Line && kind2 == Kind::Line) {
                    c.type = ConstraintType::Equal;
                    keep = true;
                } else if (kind1 == Kind::Circle && kind2 == Kind::Circle) {
                    c.type = ConstraintType::EqualRadius;
                    keep = true;
                }
                c.entity = index1;
                c.entity2 = index2;
                break;
            case 5: {  // tangent
                const bool lineFirst = kind1 == Kind::Line;
                const Kind other = lineFirst ? kind2 : kind1;
                if ((lineFirst || kind2 == Kind::Line) && (other == Kind::Circle || other == Kind::Arc)) {
                    c.type = other == Kind::Circle ? ConstraintType::Tangent : ConstraintType::TangentArc;
                    c.entity = lineFirst ? index1 : index2;
                    c.entity2 = lineFirst ? index2 : index1;
                    keep = true;
                }
                break;
            }
            case 6:  // distance: only the length of a line
                if (kind1 == Kind::Line && firstPos == 0 && second == -2000 && value > 0.0) {
                    const core::SketchLine& line = sketch.lines[static_cast<std::size_t>(index1)];
                    c.type = ConstraintType::Length;
                    c.entity = index1;
                    c.value = value;
                    const Point2 mid = middle(line.a, line.b);
                    const double length = std::max(std::hypot(line.b.x - line.a.x, line.b.y - line.a.y), 1e-9);
                    c.label = {mid.x - (line.b.y - line.a.y) / length * 6.0,
                               mid.y + (line.b.x - line.a.x) / length * 6.0};
                    keep = true;
                }
                break;
            case 7:   // distance along x
            case 8: { // distance along y
                PointRef a, b;
                bool found = false;
                if (second == -2000 && firstPos == 0 && kind1 == Kind::Line) {
                    found = pointOf(first, 1, a) && pointOf(first, 2, b);
                } else if (second == -2000) {
                    found = pointOf(-1, 1, a) && pointOf(first, firstPos, b);  // from the origin
                } else {
                    found = pointOf(first, firstPos, a) && pointOf(second, secondPos, b);
                }
                if (aligned && found && value > 0.0) {
                    const bool alongX = (type == 7) != swapped;
                    c.type = alongX ? ConstraintType::DistanceX : ConstraintType::DistanceY;
                    c.a = a;
                    c.b = b;
                    c.value = value;
                    const Point2 mid = middle(core::pointOf(sketch, a), core::pointOf(sketch, b));
                    c.label = alongX ? Point2{mid.x, mid.y - 8.0} : Point2{mid.x + 8.0, mid.y};
                    keep = true;
                }
                break;
            }
            case 11:   // radius
            case 18: { // diameter
                const double radius = type == 11 ? value : value / 2.0;
                if (kind1 == Kind::Circle && radius > 0.0) {
                    const core::SketchCircle& circle = sketch.circles[static_cast<std::size_t>(index1)];
                    c.type = ConstraintType::Diameter;
                    c.entity = index1;
                    c.value = radius * 2.0;
                    c.label = {circle.center.x + radius * 1.5, circle.center.y + radius * 1.2};
                    keep = true;
                } else if (kind1 == Kind::Arc && radius > 0.0) {
                    const core::SketchArc& arc = sketch.arcs[static_cast<std::size_t>(index1)];
                    c.type = ConstraintType::Radius;
                    c.entity = index1;
                    c.value = radius;
                    c.label = {arc.center.x + ((arc.a.x + arc.b.x) / 2.0 - arc.center.x) * 1.6,
                               arc.center.y + ((arc.a.y + arc.b.y) / 2.0 - arc.center.y) * 1.6};
                    keep = true;
                }
                break;
            }
            default:
                break;
        }
        if (keep) {
            sketch.constraints.push_back(c);
        }
    }
    return true;
}

class Importer {
public:
    Importer(std::filesystem::path partsFolder, core::Document& assembly,
             std::vector<std::string>& warnings, SolidCheck check, FreeCadImportStats* stats)
        : m_partsFolder(std::move(partsFolder)), m_assembly(assembly), m_warnings(warnings),
          m_check(std::move(check)), m_stats(stats) {}

    FcDocument* document(const std::string& path, std::string& error) {
        std::error_code failed;
        const std::string key = utf8Of(std::filesystem::weakly_canonical(pathOf(path), failed));
        const auto found = m_documents.find(key);
        if (found != m_documents.end()) {
            return found->second.get();
        }
        auto loaded = std::make_unique<FcDocument>();
        if (!loadDocument(path, *loaded, error)) {
            return nullptr;
        }
        FcDocument* raw = loaded.get();
        m_documents[key] = std::move(loaded);
        return raw;
    }

    // Places an object and everything in it. 'own' says whether the object's
    // own placement applies (a link puts its target where the link is) and
    // whether its own visibility counts.
    // 'rename' is the label to use instead of the object's own (a link's label).
    void emit(FcDocument& doc, const std::string& name, const Transform& parent, bool own,
              const std::string& prefix, std::uint32_t color, int depth,
              const std::string& rename = {}) {
        const auto found = doc.objects.find(name);
        if (found == doc.objects.end() || depth > 32) {
            return;
        }
        const FcObject& object = found->second;
        if (own && object.visible == 0) {
            return;
        }
        if (isHelper(object)) {
            return;
        }
        const Transform here = own && object.hasPlacement ? parent * object.placement : parent;
        const std::uint32_t shade = object.color != 0 ? object.color : color;
        const std::string& label = rename.empty() ? object.label : rename;

        if (startsWith(object.type, "App::Link") && object.type != "App::LinkGroup") {
            if (object.linkTarget.empty()) {
                return;
            }
            if (object.elementCount > 0) {
                m_warnings.push_back(object.label + ": a link array is imported as one instance");
            }
            const Transform at = parent * (object.hasLinkPlacement ? object.linkPlacement
                                                                   : object.placement);
            FcDocument* target = &doc;
            if (!object.linkFile.empty()) {
                const std::filesystem::path other =
                    (pathOf(doc.path).parent_path() / pathOf(object.linkFile)).lexically_normal();
                std::string error;
                target = document(utf8Of(other), error);
                if (target == nullptr) {
                    m_warnings.push_back(object.label + ": the linked file " + object.linkFile +
                                         " could not be read (" + error + ")");
                    return;
                }
            }
            emit(*target, object.linkTarget, at, false, prefix, shade, depth + 1, label);
            return;
        }

        const bool container = object.type != "PartDesign::Body" && !object.group.empty();
        if (container) {
            const std::string inner = prefix + label + " / ";
            for (const std::string& child : object.group) {
                emit(doc, child, here, true, inner, shade, depth + 1);
            }
            return;
        }
        if (object.shapeFile.empty()) {
            return;
        }
        // Without view data, an object another one is built from is taken as hidden.
        if (own && object.visible < 0 && doc.consumed.count(name) != 0) {
            return;
        }
        // A body with history we can rebuild becomes a part; anything else a solid.
        std::string file;
        if (object.type == "PartDesign::Body" && m_check) {
            file = convertBody(doc, object);
        }
        if (file.empty()) {
            file = shapeFile(doc, object);
        }
        if (file.empty()) {
            return;
        }
        core::Component component;
        component.name = prefix + label;
        component.path = file;
        component.placement = here;
        component.color = shade;
        component.fixed = true;  // imported positions are final until mates exist
        m_assembly.addComponent(std::move(component));
    }

    void emitRoots(FcDocument& doc) {
        for (const std::string& name : doc.order) {
            if (doc.children.count(name) == 0) {
                emit(doc, name, Transform{}, true, {}, 0, 0);
            }
        }
    }

private:
    static std::string safeName(const std::string& text) {
        std::string safe;
        for (const char c : text) {
            const bool plain = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                               (c >= '0' && c <= '9') || c == '_' || c == '-';
            safe.push_back(plain ? c : '_');
        }
        return safe;
    }

    // Writes the shape of an object, without its placement, as a B-rep file
    // in the parts folder. Returns the path, or empty when there is no shape.
    std::string writeShape(FcDocument& doc, const FcObject& object, const std::string& fileName,
                           bool warn) {
        std::string content, error;
        if (object.shapeFile.empty()) {
            return {};
        }
        if (object.shapeFile.size() > 4 &&
            object.shapeFile.compare(object.shapeFile.size() - 4, 4, ".bin") == 0) {
            if (warn) {
                m_warnings.push_back(object.label + ": binary shapes are not supported yet");
            }
            return {};
        }
        if (!doc.archive.read(object.shapeFile, content, error)) {
            if (warn) {
                m_warnings.push_back(object.label + ": " + error);
            }
            return {};
        }
        if (content.size() < 64) {
            return {};  // an empty shape: nothing to show
        }
        std::error_code failed;
        std::filesystem::create_directories(m_partsFolder, failed);
        const std::filesystem::path target = m_partsFolder / fileName;
        std::ofstream out(target, std::ios::binary | std::ios::trunc);
        const std::string placed = withoutLocation(std::move(content));
        out.write(placed.data(), static_cast<std::streamsize>(placed.size()));
        out.close();
        if (!out) {
            if (warn) {
                m_warnings.push_back(object.label + ": the shape file could not be written");
            }
            return {};
        }
        return utf8Of(target);
    }

    // The shape of an object as a file, written once however often it is used.
    std::string shapeFile(FcDocument& doc, const FcObject& object) {
        const std::string key = doc.path + "|" + object.name;
        const auto known = m_written.find(key);
        if (known != m_written.end()) {
            return known->second;
        }
        const std::string written =
            writeShape(doc, object, safeName(doc.stem + "_" + object.name) + ".brep", true);
        m_written[key] = written;
        return written;
    }

    // The shape FreeCAD stored for 'object' as a file to check against; the
    // caller removes it when it is done with it.
    std::string checkFile(FcDocument& doc, const FcObject& object) {
        return writeShape(doc, object, "_check_" + std::to_string(++m_checkCounter) + ".brep", false);
    }
    void discard(const std::string& file) {
        if (!file.empty()) {
            std::error_code ignored;
            std::filesystem::remove(pathOf(file), ignored);
        }
    }

    // Asks the check whether 'part' builds into the shape FreeCAD stored for 'object'.
    bool matches(FcDocument& doc, const FcObject& object, const core::Document& part) {
        const std::string reference = checkFile(doc, object);
        if (reference.empty()) {
            return false;
        }
        const bool same = m_check(part, reference);
        discard(reference);
        return same;
    }

    // The same question for one more feature on a body already known to be
    // right, asked the cheap way: the body as FreeCAD stored it before the
    // feature ('before'), then just the feature. Building everything from
    // the first feature for every check would make a long history take the
    // square of its length. Empty when the feature cannot be asked this way.
    static std::optional<core::Document> shortCheck(const core::Document& trial, core::FeatureId featureId,
                                                    const std::string& before) {
        const core::Feature* feature = trial.find(featureId);
        if (feature == nullptr || before.empty() || !feature->sources.empty()) {
            return std::nullopt;  // a pattern needs the features it repeats
        }
        if (feature->type != core::FeatureType::Extrude && feature->type != core::FeatureType::Cut &&
            feature->type != core::FeatureType::Revolve) {
            return std::nullopt;  // edges and faces are numbered by the body's own history
        }
        core::Document shortcut(core::DocumentType::Part, trial.name());
        core::Feature base;
        base.type = core::FeatureType::Import;
        base.path = before;
        shortcut.addFeature(std::move(base));
        core::Feature copy = *feature;
        const auto sketch = copy.params.find("sketch");
        if (sketch != copy.params.end()) {
            const core::Feature* drawn = trial.find(static_cast<core::FeatureId>(sketch->second));
            if (drawn == nullptr || !drawn->sketch) {
                return std::nullopt;
            }
            core::Feature sketchCopy = *drawn;
            sketchCopy.id = 0;
            sketch->second = static_cast<double>(shortcut.addFeature(std::move(sketchCopy)));
        }
        copy.id = 0;
        shortcut.addFeature(std::move(copy));
        return shortcut;
    }

    // The ways a FreeCAD feature could be written as ours, likeliest first.
    // Each entry is the feature to add; a sketch it needs is added to 'part'
    // (and remembered in 'sketches') by the caller through 'needSketch'.
    struct Candidate {
        core::Feature feature;
        std::string sketch;  // FreeCAD sketch the feature is built on, or empty
        std::vector<std::string> sources;  // FreeCAD features a pattern repeats
    };

    // A direction, an axis or a plane a pattern refers to, in body
    // coordinates: an axis or plane of the body's origin, or of a sketch.
    struct Reference {
        std::array<double, 3> point = {0, 0, 0};
        std::array<double, 3> direction = {0, 0, 1};
    };
    static std::optional<Reference> referenceOf(FcDocument& doc, const FcObject& object,
                                                const char* property, bool plane) {
        const XmlNode* link = object.value(property, "LinkSub");
        if (link == nullptr) {
            return std::nullopt;
        }
        std::string sub;
        for (const auto& child : link->children) {
            if (child->name == "Sub" && sub.empty()) {
                sub = child->attribute("value");
            }
        }
        const std::string target = link->attribute("value");
        Reference reference;
        const auto found = doc.objects.find(target);
        if (found != doc.objects.end() && found->second.type == "Sketcher::SketchObject") {
            if (!found->second.hasPlacement) {
                return std::nullopt;
            }
            const std::array<double, 12>& m = found->second.placement.m;
            const std::array<double, 3> u = {m[0], m[4], m[8]}, v = {m[1], m[5], m[9]},
                                        n = {m[2], m[6], m[10]};
            reference.point = {m[3], m[7], m[11]};
            if (plane) {
                // The sketch plane itself, or the plane through one of its
                // axes that stands on it.
                if (sub.empty()) {
                    reference.direction = n;
                } else if (sub == "H_Axis") {
                    reference.direction = v;
                } else if (sub == "V_Axis") {
                    reference.direction = u;
                } else {
                    return std::nullopt;
                }
            } else if (sub == "H_Axis") {
                reference.direction = u;
            } else if (sub == "V_Axis") {
                reference.direction = v;
            } else if (sub == "N_Axis") {
                reference.direction = n;
            } else {
                return std::nullopt;
            }
            return reference;
        }
        // The body's origin: X_Axis, Y_Axis, Z_Axis, XY_Plane, XZ_Plane,
        // YZ_Plane, with a number after the name in later bodies.
        if (!plane && target.size() >= 6 && target.compare(1, 5, "_Axis") == 0 && target[0] >= 'X' &&
            target[0] <= 'Z') {
            reference.direction = {0, 0, 0};
            reference.direction[static_cast<std::size_t>(target[0] - 'X')] = 1.0;
            return reference;
        }
        if (plane && target.size() >= 8 && target.compare(2, 6, "_Plane") == 0) {
            const std::string pair = target.substr(0, 2);
            const int normal = pair == "XY" ? 2 : pair == "XZ" ? 1 : pair == "YZ" ? 0 : -1;
            if (normal < 0) {
                return std::nullopt;
            }
            reference.direction = {0, 0, 0};
            reference.direction[static_cast<std::size_t>(normal)] = 1.0;
            return reference;
        }
        return std::nullopt;
    }

    std::vector<Candidate> candidatesFor(FcDocument& doc, const FcObject& object) {
        std::vector<Candidate> list;
        const auto make = [&](core::FeatureType type) {
            Candidate candidate;
            candidate.feature.type = type;
            candidate.feature.name = object.label;
            return candidate;
        };
        const bool pad = object.type == "PartDesign::Pad";
        if (pad || object.type == "PartDesign::Pocket") {
            const XmlNode* profile = object.value("Profile", "LinkSub");
            const std::string sketchName = profile != nullptr ? profile->attribute("value") : "";
            const auto sketchObject = doc.objects.find(sketchName);
            if (sketchObject == doc.objects.end() ||
                sketchObject->second.type != "Sketcher::SketchObject" ||
                std::abs(floatOf(object, "TaperAngle")) > 1e-9 || boolOf(object, "UseCustomVector")) {
                return list;
            }
            ConvertedSketch converted;
            if (!convertSketch(sketchObject->second, converted)) {
                return list;
            }
            const int type = integerOf(object, "Type");
            const double length = floatOf(object, "Length");
            const double reversed = boolOf(object, "Reversed") ? -1.0 : 1.0;
            const bool symmetricFirst = boolOf(object, "Midplane") || integerOf(object, "SideType") == 2;
            // The direction FreeCAD sweeps in, along our plane normal: a pad
            // goes along the sketch normal, a pocket against it.
            const double along = converted.normalSign * reversed * (pad ? 1.0 : -1.0);
            const auto add = [&](double flip, bool symmetric, bool through) {
                Candidate candidate = make(pad ? core::FeatureType::Extrude : core::FeatureType::Cut);
                candidate.sketch = sketchName;
                if (through) {
                    candidate.feature.params["through"] = 1.0;
                    candidate.feature.params["depth"] = length > 0.0 ? length : 10.0;
                } else {
                    candidate.feature.params["depth"] = length;
                }
                if (flip != 0.0) {
                    candidate.feature.params["flip"] = 1.0;
                }
                if (symmetric) {
                    candidate.feature.params["symmetric"] = 1.0;
                }
                list.push_back(std::move(candidate));
            };
            if (type == 0 && length > 0.0) {
                // Our extrude goes along the normal unless flipped; our cut
                // goes against it unless flipped.
                const double flip = pad ? (along < 0.0 ? 1.0 : 0.0) : (along > 0.0 ? 1.0 : 0.0);
                if (symmetricFirst) {
                    add(0.0, true, false);
                }
                add(flip, false, false);
                add(flip != 0.0 ? 0.0 : 1.0, false, false);
                if (!symmetricFirst) {
                    add(0.0, true, false);
                }
            } else if (!pad && type == 1) {
                add(0.0, false, true);  // through all
            }
            return list;
        }
        const bool groove = object.type == "PartDesign::Groove";
        if (groove || object.type == "PartDesign::Revolution") {
            const XmlNode* profile = object.value("Profile", "LinkSub");
            const XmlNode* reference = object.value("ReferenceAxis", "LinkSub");
            const std::string sketchName = profile != nullptr ? profile->attribute("value") : "";
            const auto sketchObject = doc.objects.find(sketchName);
            const double angle = floatOf(object, "Angle", 360.0);
            if (sketchObject == doc.objects.end() || reference == nullptr ||
                sketchObject->second.type != "Sketcher::SketchObject" ||
                integerOf(object, "Type") != 0 || angle <= 0.0 || angle > 360.0 + 1e-9) {
                return list;
            }
            ConvertedSketch converted;
            if (!convertSketch(sketchObject->second, converted)) {
                return list;
            }
            // The axis: one of the sketch's own, a construction line of the
            // sketch, or an axis of the model lying in the sketch plane.
            std::string sub;
            for (const auto& child : reference->children) {
                if (child->name == "Sub" && sub.empty()) {
                    sub = child->attribute("value");
                }
            }
            const std::string target = reference->attribute("value");
            std::optional<ConvertedSketch::Axis> axis;
            if (target == sketchName) {
                if (sub == "H_Axis") {
                    axis = converted.horizontal;
                } else if (sub == "V_Axis") {
                    axis = converted.vertical;
                } else if (sub.rfind("Axis", 0) == 0 && sub.size() > 4) {
                    const int index = std::atoi(sub.c_str() + 4);
                    if (index >= 0 && index < static_cast<int>(converted.construction.size())) {
                        axis = converted.construction[static_cast<std::size_t>(index)];
                    }
                }
            } else if (target.size() >= 6 && target.compare(1, 5, "_Axis") == 0 && target[0] >= 'X' &&
                       target[0] <= 'Z') {
                axis = converted.global[target[0] - 'X'];
            }
            if (!axis || std::hypot(axis->direction.x, axis->direction.y) < 1e-9) {
                return list;
            }
            const bool full = angle > 360.0 - 1e-9;
            const auto add = [&](bool flip, bool symmetric) {
                Candidate candidate = make(core::FeatureType::Revolve);
                candidate.sketch = sketchName;
                candidate.feature.params["angle"] = std::min(angle, 360.0);
                candidate.feature.params["axisX"] = axis->point.x;
                candidate.feature.params["axisY"] = axis->point.y;
                candidate.feature.params["axisDirX"] = axis->direction.x;
                candidate.feature.params["axisDirY"] = axis->direction.y;
                if (groove) {
                    candidate.feature.params["cut"] = 1.0;
                }
                if (flip) {
                    candidate.feature.params["flip"] = 1.0;
                }
                if (symmetric) {
                    candidate.feature.params["symmetric"] = 1.0;
                }
                list.push_back(std::move(candidate));
            };
            if (full) {
                add(false, false);
            } else if (boolOf(object, "Midplane") || integerOf(object, "SideType") == 2) {
                add(false, true);
            } else {
                // Which way it turns depends on the senses of the axis and of
                // the sketch: the solid check picks the one that fits.
                const bool first = boolOf(object, "Reversed");
                add(first, false);
                add(!first, false);
            }
            return list;
        }
        const bool linear = object.type == "PartDesign::LinearPattern";
        const bool polar = object.type == "PartDesign::PolarPattern";
        if (linear || polar || object.type == "PartDesign::Mirrored") {
            const XmlNode* originals = object.value("Originals", "LinkList");
            const std::optional<Reference> reference = referenceOf(
                doc, object, linear ? "Direction" : polar ? "Axis" : "MirrorPlane", !linear && !polar);
            std::vector<std::string> sources;
            if (originals != nullptr) {
                for (const auto& link : originals->children) {
                    if (link->name == "Link" && !link->attribute("value").empty()) {
                        sources.push_back(link->attribute("value"));
                    }
                }
            }
            if (!reference || sources.empty()) {
                return list;
            }
            const auto add = [&](core::FeatureType type, std::map<std::string, double> params) {
                Candidate candidate = make(type);
                candidate.sources = sources;
                const char* axes[] = {"X", "Y", "Z"};
                for (std::size_t i = 0; i < 3; ++i) {
                    params[std::string("dir") + axes[i]] = reference->direction[i];
                    if (!linear) {
                        params[std::string("point") + axes[i]] = reference->point[i];
                    }
                }
                candidate.feature.params = std::move(params);
                list.push_back(std::move(candidate));
            };
            const int count = integerOf(object, "Occurrences", 0);
            const double reversed = boolOf(object, "Reversed") ? -1.0 : 1.0;
            if (linear) {
                // Older files give the whole length, newer ones may give the
                // step instead; the solid check tells which, and which way.
                std::vector<double> steps;
                const double length = floatOf(object, "Length");
                const double offset = floatOf(object, "Offset");
                if (count >= 2 && length > 0.0) {
                    steps.push_back(length / (count - 1));
                }
                if (count >= 2 && offset > 0.0) {
                    steps.push_back(offset);
                }
                for (const double step : steps) {
                    for (const double sign : {reversed, -reversed}) {
                        add(core::FeatureType::LinearPattern,
                            {{"count", static_cast<double>(count)}, {"spacing", sign * step}});
                    }
                }
            } else if (polar) {
                const double angle = floatOf(object, "Angle", 360.0);
                if (count >= 2 && angle > 0.0 && angle <= 360.0 + 1e-9) {
                    for (const double sign : {reversed, -reversed}) {
                        add(core::FeatureType::CircularPattern,
                            {{"count", static_cast<double>(count)},
                             {"angle", sign * std::min(angle, 360.0)}});
                    }
                }
            } else {
                add(core::FeatureType::Mirror, {});
            }
            return list;
        }
        const bool fillet = object.type == "PartDesign::Fillet";
        if (fillet || object.type == "PartDesign::Chamfer") {
            const XmlNode* base = object.value("Base", "LinkSub");
            const double size = fillet ? floatOf(object, "Radius") : floatOf(object, "Size");
            if (base == nullptr || size <= 0.0 || (!fillet && integerOf(object, "ChamferType") != 0)) {
                return list;
            }
            Candidate candidate = make(fillet ? core::FeatureType::Fillet : core::FeatureType::Chamfer);
            candidate.feature.params[fillet ? "radius" : "distance"] = size;
            for (const auto& sub : base->children) {
                const std::string name = sub->attribute("value");
                if (sub->name != "Sub" || name.empty()) {
                    continue;
                }
                if (name.rfind("Edge", 0) != 0) {
                    return list;  // a whole face: its edges are not listed
                }
                const int index = std::atoi(name.c_str() + 4);
                if (index < 1) {
                    return list;
                }
                candidate.feature.edges.push_back(index - 1);
            }
            if (!candidate.feature.edges.empty()) {
                list.push_back(std::move(candidate));
            }
        }
        return list;
    }

    // Rebuilds a PartDesign body as a ctrl3CAD part, feature by feature, each
    // one checked against the shape FreeCAD stored for it. Returns the path
    // of the part file, or empty when nothing of the history could be kept.
    std::string convertBody(FcDocument& doc, const FcObject& body) {
        const std::string key = doc.path + "|" + body.name;
        const auto known = m_converted.find(key);
        if (known != m_converted.end()) {
            return known->second;
        }
        std::string& result = m_converted[key];

        // The features that shape the solid, in order, up to the tip.
        std::vector<const FcObject*> features;
        for (const std::string& name : body.group) {
            const auto found = doc.objects.find(name);
            if (found == doc.objects.end()) {
                continue;
            }
            const FcObject& object = found->second;
            if (startsWith(object.type, "PartDesign::") && !isHelper(object) &&
                object.type != "PartDesign::Body" && !object.shapeFile.empty()) {
                features.push_back(&object);
            }
            if (!body.tip.empty() && name == body.tip) {
                break;
            }
        }
        if (features.empty()) {
            return result;
        }

        core::Document part(core::DocumentType::Part, body.label);
        std::map<std::string, core::FeatureId> sketches;  // FreeCAD sketch -> our feature
        std::map<std::string, core::FeatureId> made;      // FreeCAD feature -> our feature
        int converted = 0, folded = 0;
        std::string baseFile;
        std::string before;  // the body as FreeCAD stored it after the feature before this one
        for (std::size_t i = 0; i < features.size(); ++i) {
            const FcObject& object = *features[i];
            bool kept = false;
            const std::vector<Candidate> candidates = candidatesFor(doc, object);
            // What every candidate is held against, written once.
            const std::string reference = candidates.empty() ? std::string() : checkFile(doc, object);
            for (const Candidate& candidate : candidates) {
                if (reference.empty()) {
                    break;
                }
                core::Document trial = part;
                std::map<std::string, core::FeatureId> trialSketches = sketches;
                core::Feature feature = candidate.feature;
                if (!candidate.sketch.empty()) {
                    auto known = trialSketches.find(candidate.sketch);
                    if (known == trialSketches.end()) {
                        const FcObject& sketchObject = doc.objects.at(candidate.sketch);
                        ConvertedSketch sketch;
                        if (!convertSketch(sketchObject, sketch)) {
                            continue;
                        }
                        core::Feature sketchFeature;
                        sketchFeature.type = core::FeatureType::Sketch;
                        sketchFeature.name = sketchObject.label;
                        sketchFeature.sketch = std::move(sketch.sketch);
                        known = trialSketches
                                    .emplace(candidate.sketch, trial.addFeature(std::move(sketchFeature)))
                                    .first;
                    }
                    feature.params["sketch"] = static_cast<double>(known->second);
                }
                // A pattern can only repeat features that came in as features.
                bool resolved = true;
                for (const std::string& source : candidate.sources) {
                    const auto original = made.find(source);
                    if (original == made.end()) {
                        resolved = false;
                        break;
                    }
                    feature.sources.push_back(original->second);
                }
                if (!resolved) {
                    continue;
                }
                const core::FeatureId madeId = trial.addFeature(std::move(feature));
                const std::optional<core::Document> shortcut = shortCheck(trial, madeId, before);
                if (m_check(shortcut ? *shortcut : trial, reference)) {
                    part = std::move(trial);
                    sketches = std::move(trialSketches);
                    made[object.name] = madeId;
                    kept = true;
                    break;
                }
            }
            // The body after this feature is what the next one starts from.
            discard(before);
            before = reference.empty() ? checkFile(doc, object) : reference;
            if (kept) {
                ++converted;
                continue;
            }
            // Not reproducible: the solid as FreeCAD had it after this
            // feature becomes the base, and the history starts again here.
            std::error_code ignored;
            if (!baseFile.empty()) {
                std::filesystem::remove(pathOf(baseFile), ignored);
            }
            baseFile = writeShape(doc, object,
                                  safeName(doc.stem + "_" + body.name + "_base") + ".brep", false);
            if (baseFile.empty()) {
                discard(before);
                return result;
            }
            part = core::Document(core::DocumentType::Part, body.label);
            sketches.clear();
            made.clear();
            core::Feature base;
            base.type = core::FeatureType::Import;
            base.name = object.label;
            base.path = baseFile;
            part.addFeature(std::move(base));
            folded = static_cast<int>(i) + 1;
            converted = 0;
        }
        discard(before);
        std::error_code ignored;
        // The whole history once more, from its first feature: the short
        // checks above each trusted the step before them.
        if (converted == 0 || !matches(doc, body, part)) {
            // Nothing editable came out of it: the plain solid will do.
            if (!baseFile.empty()) {
                std::filesystem::remove(pathOf(baseFile), ignored);
            }
            return result;
        }
        const std::filesystem::path target =
            m_partsFolder / (safeName(doc.stem + "_" + body.name) + ".ctrl3d");
        std::string error;
        std::filesystem::create_directories(m_partsFolder, ignored);
        if (!save(part, utf8Of(target), error)) {
            m_warnings.push_back(body.label + ": the part file could not be written (" + error + ")");
            return result;
        }
        result = utf8Of(target);
        if (m_stats != nullptr) {
            ++m_stats->partsWithHistory;
            m_stats->featuresConverted += converted;
            m_stats->featuresAsSolid += folded;
        }
        return result;
    }

    std::filesystem::path m_partsFolder;
    core::Document& m_assembly;
    std::vector<std::string>& m_warnings;
    std::map<std::string, std::unique_ptr<FcDocument>> m_documents;
    std::map<std::string, std::string> m_written;
    std::map<std::string, std::string> m_converted;  // body -> part file, or empty
    SolidCheck m_check;
    FreeCadImportStats* m_stats = nullptr;
    int m_checkCounter = 0;
};

}  // namespace

bool importFreeCad(const std::string& fcstdPath, const std::string& assemblyPath,
                   core::Document& assembly, std::vector<std::string>& warnings,
                   std::string& error, const SolidCheck& check, FreeCadImportStats* stats) {
    std::error_code failed;
    const std::filesystem::path target = std::filesystem::absolute(pathOf(assemblyPath), failed);
    const std::filesystem::path partsFolder =
        target.parent_path() / pathOf(utf8Of(target.stem()) + ".parts");

    core::Document built(core::DocumentType::Assembly, utf8Of(target.stem()));
    if (stats != nullptr) {
        *stats = {};
    }
    Importer importer(partsFolder, built, warnings, check, stats);
    FcDocument* source = importer.document(fcstdPath, error);
    if (source == nullptr) {
        return false;
    }
    importer.emitRoots(*source);
    if (built.components().empty()) {
        error = "the FreeCAD document has no visible solids";
        return false;
    }
    if (stats != nullptr) {
        stats->components = static_cast<int>(built.components().size());
    }
    if (!save(built, utf8Of(target), error)) {
        return false;
    }
    return load(utf8Of(target), assembly, error);
}

}  // namespace ctrl3d::io
