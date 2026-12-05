#include "ctrl3d/io/FreeCadImport.h"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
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
};

struct FcDocument {
    std::string path;
    std::string stem;
    ZipArchive archive;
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
    const std::unique_ptr<XmlNode> root = parseXml(xml);
    const XmlNode* top = root->child("Document");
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

class Importer {
public:
    Importer(std::filesystem::path partsFolder, core::Document& assembly,
             std::vector<std::string>& warnings)
        : m_partsFolder(std::move(partsFolder)), m_assembly(assembly), m_warnings(warnings) {}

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
        const std::string file = shapeFile(doc, object);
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
    // Writes the shape of an object into the parts folder once and returns its path.
    std::string shapeFile(FcDocument& doc, const FcObject& object) {
        const std::string key = doc.path + "|" + object.name;
        const auto known = m_written.find(key);
        if (known != m_written.end()) {
            return known->second;
        }
        std::string content, error;
        std::string written;
        if (object.shapeFile.size() > 4 &&
            object.shapeFile.compare(object.shapeFile.size() - 4, 4, ".bin") == 0) {
            m_warnings.push_back(object.label + ": binary shapes are not supported yet");
        } else if (!doc.archive.read(object.shapeFile, content, error)) {
            m_warnings.push_back(object.label + ": " + error);
        } else if (content.size() < 64) {
            // An empty shape: nothing to show.
        } else {
            std::string safe;
            for (const char c : doc.stem + "_" + object.name) {
                const bool plain = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                                   (c >= '0' && c <= '9') || c == '_' || c == '-';
                safe.push_back(plain ? c : '_');
            }
            std::error_code failed;
            std::filesystem::create_directories(m_partsFolder, failed);
            const std::filesystem::path target = m_partsFolder / (safe + ".brep");
            std::ofstream out(target, std::ios::binary | std::ios::trunc);
            out.write(content.data(), static_cast<std::streamsize>(content.size()));
            out.close();
            if (out) {
                written = utf8Of(target);
            } else {
                m_warnings.push_back(object.label + ": the shape file could not be written");
            }
        }
        m_written[key] = written;
        return written;
    }

    std::filesystem::path m_partsFolder;
    core::Document& m_assembly;
    std::vector<std::string>& m_warnings;
    std::map<std::string, std::unique_ptr<FcDocument>> m_documents;
    std::map<std::string, std::string> m_written;
};

}  // namespace

bool importFreeCad(const std::string& fcstdPath, const std::string& assemblyPath,
                   core::Document& assembly, std::vector<std::string>& warnings,
                   std::string& error) {
    std::error_code failed;
    const std::filesystem::path target = std::filesystem::absolute(pathOf(assemblyPath), failed);
    const std::filesystem::path partsFolder =
        target.parent_path() / pathOf(utf8Of(target.stem()) + ".parts");

    core::Document built(core::DocumentType::Assembly, utf8Of(target.stem()));
    Importer importer(partsFolder, built, warnings);
    FcDocument* source = importer.document(fcstdPath, error);
    if (source == nullptr) {
        return false;
    }
    importer.emitRoots(*source);
    if (built.components().empty()) {
        error = "the FreeCAD document has no visible solids";
        return false;
    }
    if (!save(built, utf8Of(target), error)) {
        return false;
    }
    return load(utf8Of(target), assembly, error);
}

}  // namespace ctrl3d::io
