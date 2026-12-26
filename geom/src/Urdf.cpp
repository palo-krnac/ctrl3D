// Robots in ROS's description format: URDF and xacro read, COLLADA and STL meshes, and an assembly
// written as a ROS 2 description package.

#include "ctrl3d/geom/Urdf.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/MeshFile.h"
#include "ctrl3d/geom/Stl.h"

namespace ctrl3d::geom {

namespace {

namespace fs = std::filesystem;
using core::Transform;
constexpr double kPi = 3.14159265358979323846;

fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.generic_u8string();
    return std::string(text.begin(), text.end());
}

std::optional<std::string> readText(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::nullopt;
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

// ---------------------------------------------------------------------------------------------
// XML: elements in order, attributes in order, text.

struct Element {
    std::string name;
    std::vector<std::pair<std::string, std::string>> attributes;
    std::vector<std::unique_ptr<Element>> children;
    std::string text;

    const std::string* find(const std::string& key) const {
        for (const auto& [k, v] : attributes) {
            if (k == key) return &v;
        }
        return nullptr;
    }
    std::string get(const std::string& key, const std::string& fallback = {}) const {
        const std::string* v = find(key);
        return v ? *v : fallback;
    }
    void set(const std::string& key, const std::string& value) {
        for (auto& [k, v] : attributes) {
            if (k == key) {
                v = value;
                return;
            }
        }
        attributes.emplace_back(key, value);
    }
    const Element* child(const std::string& wanted) const {
        for (const auto& c : children) {
            if (c->name == wanted) return c.get();
        }
        return nullptr;
    }
    std::vector<const Element*> all(const std::string& wanted) const {
        std::vector<const Element*> out;
        for (const auto& c : children) {
            if (c->name == wanted) out.push_back(c.get());
        }
        return out;
    }
    // Every element of that name below, depth first.
    void descendants(const std::string& wanted, std::vector<const Element*>& out) const {
        for (const auto& c : children) {
            if (c->name == wanted) out.push_back(c.get());
            c->descendants(wanted, out);
        }
    }
    std::unique_ptr<Element> clone() const {
        auto e = std::make_unique<Element>();
        e->name = name;
        e->attributes = attributes;
        e->text = text;
        for (const auto& c : children) e->children.push_back(c->clone());
        return e;
    }
};

std::string decodeEntities(const std::string& text) {
    if (text.find('&') == std::string::npos) return text;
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
            if (code < 0x80) {
                out.push_back(static_cast<char>(code));
            } else if (code < 0x800) {
                out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            } else {
                out.push_back(static_cast<char>(0xE0 | ((code >> 12) & 0x0F)));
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

std::unique_ptr<Element> parseXml(const std::string& text, std::string* error) {
    auto root = std::make_unique<Element>();
    std::vector<Element*> open = {root.get()};
    std::size_t i = 0;
    const std::size_t size = text.size();
    const auto isSpace = [](char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; };
    while (i < size) {
        const std::size_t tag = text.find('<', i);
        if (tag == std::string::npos) break;
        if (tag > i) open.back()->text += decodeEntities(text.substr(i, tag - i));
        if (text.compare(tag, 4, "<!--") == 0) {
            const std::size_t end = text.find("-->", tag + 4);
            if (end == std::string::npos) break;
            i = end + 3;
            continue;
        }
        if (text.compare(tag, 9, "<![CDATA[") == 0) {
            const std::size_t end = text.find("]]>", tag + 9);
            if (end == std::string::npos) break;
            open.back()->text += text.substr(tag + 9, end - tag - 9);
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
            if (open.size() > 1) open.pop_back();
            i = end + 1;
            continue;
        }
        std::size_t p = tag + 1;
        const std::size_t nameStart = p;
        while (p < size && !isSpace(text[p]) && text[p] != '>' && text[p] != '/') ++p;
        auto node = std::make_unique<Element>();
        node->name = text.substr(nameStart, p - nameStart);
        bool selfClosing = false;
        while (p < size) {
            while (p < size && isSpace(text[p])) ++p;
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
            while (p < size && text[p] != '=' && !isSpace(text[p]) && text[p] != '>' && text[p] != '/') ++p;
            const std::string key = text.substr(keyStart, p - keyStart);
            while (p < size && isSpace(text[p])) ++p;
            std::string value;
            if (p < size && text[p] == '=') {
                ++p;
                while (p < size && isSpace(text[p])) ++p;
                if (p < size && (text[p] == '"' || text[p] == '\'')) {
                    const char quote = text[p];
                    const std::size_t end = text.find(quote, p + 1);
                    if (end == std::string::npos) {
                        if (error) *error = "an attribute is not closed";
                        return nullptr;
                    }
                    value = decodeEntities(text.substr(p + 1, end - p - 1));
                    p = end + 1;
                }
            }
            if (!key.empty()) node->attributes.emplace_back(key, value);
        }
        Element* raw = node.get();
        open.back()->children.push_back(std::move(node));
        if (!selfClosing) open.push_back(raw);
        i = p;
    }
    if (root->children.empty()) {
        if (error) *error = "no XML element in the file";
        return nullptr;
    }
    return root;
}

std::unique_ptr<Element> readXml(const fs::path& path, std::string* error) {
    const auto text = readText(path);
    if (!text) {
        if (error) *error = utf8Of(path) + ": cannot be read";
        return nullptr;
    }
    std::string e;
    auto doc = parseXml(*text, &e);
    if (!doc) {
        if (error) *error = utf8Of(path) + ": " + e;
        return nullptr;
    }
    // The document element.
    for (auto& c : doc->children) {
        if (!c->name.empty()) return std::move(c);
    }
    return nullptr;
}

std::string escapeXml(const std::string& text) {
    std::string out;
    for (char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default: out.push_back(c);
        }
    }
    return out;
}

void writeXml(const Element& e, std::string& out, int depth) {
    const std::string pad(static_cast<std::size_t>(depth) * 2, ' ');
    out += pad + "<" + e.name;
    for (const auto& [k, v] : e.attributes) out += " " + k + "=\"" + escapeXml(v) + "\"";
    std::string text = e.text;
    text.erase(0, text.find_first_not_of(" \t\r\n"));
    text.erase(text.find_last_not_of(" \t\r\n") + 1);
    if (e.children.empty() && text.empty()) {
        out += "/>\n";
        return;
    }
    out += ">";
    if (!text.empty() && e.children.empty()) {
        out += escapeXml(text) + "</" + e.name + ">\n";
        return;
    }
    out += "\n";
    for (const auto& c : e.children) writeXml(*c, out, depth + 1);
    out += pad + "</" + e.name + ">\n";
}

// ---------------------------------------------------------------------------------------------
// Values and expressions: the part of Python that xacro files use.

struct Value;
using Dict = std::vector<std::pair<std::string, Value>>;
using List = std::vector<Value>;

struct Value {
    enum Kind { None, Number, String, Bool, DictKind, ListKind, Block } kind = None;
    double number = 0.0;
    std::string text;
    std::shared_ptr<Dict> dict;
    std::shared_ptr<List> list;
    std::shared_ptr<std::vector<std::shared_ptr<Element>>> block;  // a property holding elements

    static Value of(double v) {
        Value r;
        r.kind = Number;
        r.number = v;
        return r;
    }
    static Value of(const std::string& v) {
        Value r;
        r.kind = String;
        r.text = v;
        return r;
    }
    static Value boolean(bool v) {
        Value r;
        r.kind = Bool;
        r.number = v ? 1.0 : 0.0;
        return r;
    }
    const Value* at(const std::string& key) const {
        if (kind != DictKind || !dict) return nullptr;
        for (const auto& [k, v] : *dict) {
            if (k == key) return &v;
        }
        return nullptr;
    }
};

std::string numberText(double v) {
    if (std::isfinite(v) && v == std::floor(v) && std::fabs(v) < 1e15) {
        char b[32];
        std::snprintf(b, sizeof b, "%.0f", v);
        return b;
    }
    char b[40];
    for (int precision = 15; precision <= 17; ++precision) {
        std::snprintf(b, sizeof b, "%.*g", precision, v);
        if (std::strtod(b, nullptr) == v) break;
    }
    return b;
}

std::string toText(const Value& v) {
    switch (v.kind) {
        case Value::Number: return numberText(v.number);
        case Value::String: return v.text;
        case Value::Bool: return v.number != 0.0 ? "True" : "False";
        case Value::None: return "None";
        case Value::DictKind: {
            std::string out = "{";
            bool first = true;
            for (const auto& [k, x] : *v.dict) {
                out += (first ? "" : ", ") + ("'" + k + "': ") + toText(x);
                first = false;
            }
            return out + "}";
        }
        case Value::ListKind: {
            std::string out = "[";
            for (std::size_t i = 0; i < v.list->size(); ++i) out += (i ? ", " : "") + toText((*v.list)[i]);
            return out + "]";
        }
        case Value::Block: return "";
    }
    return "";
}

bool parseNumber(const std::string& text, double& out) {
    if (text.empty()) return false;
    const char* begin = text.c_str();
    char* end = nullptr;
    out = std::strtod(begin, &end);
    if (end == begin) return false;
    while (*end == ' ' || *end == '\t') ++end;
    return *end == '\0';
}

// A string that is a number becomes one, as xacro reads property values.
Value fromText(const std::string& text) {
    double n = 0.0;
    std::string t = text;
    t.erase(0, t.find_first_not_of(" \t\r\n"));
    t.erase(t.find_last_not_of(" \t\r\n") + 1);
    if (parseNumber(t, n) && t.find_first_of("xX") == std::string::npos) return Value::of(n);
    return Value::of(text);
}

bool truth(const Value& v) {
    switch (v.kind) {
        case Value::None: return false;
        case Value::Number:
        case Value::Bool: return v.number != 0.0;
        case Value::String: {
            std::string s = v.text;
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            s.erase(0, s.find_first_not_of(" \t\r\n"));
            s.erase(s.find_last_not_of(" \t\r\n") + 1);
            if (s == "true") return true;
            if (s == "false" || s.empty()) return false;
            double n = 0.0;
            if (parseNumber(s, n)) return n != 0.0;
            return true;
        }
        case Value::DictKind: return v.dict && !v.dict->empty();
        case Value::ListKind: return v.list && !v.list->empty();
        case Value::Block: return true;
    }
    return false;
}

double numberOf(const Value& v) {
    if (v.kind == Value::Number || v.kind == Value::Bool) return v.number;
    if (v.kind == Value::String) {
        double n = 0.0;
        if (parseNumber(v.text, n)) return n;
        std::string s = v.text;
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (s == "true") return 1.0;
        if (s == "false") return 0.0;
    }
    throw std::runtime_error("not a number: " + toText(v));
}

bool isNumeric(const Value& v) {
    if (v.kind == Value::Number || v.kind == Value::Bool) return true;
    double n = 0.0;
    return v.kind == Value::String && parseNumber(v.text, n);
}

bool equalValues(const Value& a, const Value& b) {
    if (a.kind == Value::None || b.kind == Value::None) return a.kind == b.kind;
    if ((a.kind == Value::Number || a.kind == Value::Bool) && (b.kind == Value::Number || b.kind == Value::Bool)) return a.number == b.number;
    if (a.kind == Value::String && b.kind == Value::String) return a.text == b.text;
    if ((a.kind == Value::String) != (b.kind == Value::String)) {
        // xacro compares a property read as text with a number: both as numbers when they are.
        if (isNumeric(a) && isNumeric(b)) return numberOf(a) == numberOf(b);
        return false;
    }
    return toText(a) == toText(b);
}

// --- YAML, the part robot descriptions use: maps, lists, scalars, !degrees and !radians.

Value yamlScalar(std::string s) {
    s.erase(0, s.find_first_not_of(" \t"));
    s.erase(s.find_last_not_of(" \t\r") + 1);
    double factor = 1.0;
    bool tagged = false;
    if (s.rfind("!degrees", 0) == 0) {
        factor = kPi / 180.0;
        tagged = true;
        s = s.substr(8);
    } else if (s.rfind("!radians", 0) == 0) {
        tagged = true;
        s = s.substr(8);
    }
    s.erase(0, s.find_first_not_of(" \t"));
    if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) return Value::of(s.substr(1, s.size() - 2));
    if (s == "true" || s == "True") return Value::boolean(true);
    if (s == "false" || s == "False") return Value::boolean(false);
    if (s == "null" || s == "~" || s.empty()) return Value{};
    double n = 0.0;
    if (parseNumber(s, n)) return Value::of(n * factor);
    if (tagged) return Value::of(n);
    if (s.size() >= 2 && s.front() == '[' && s.back() == ']') {
        Value v;
        v.kind = Value::ListKind;
        v.list = std::make_shared<List>();
        std::stringstream in(s.substr(1, s.size() - 2));
        for (std::string item; std::getline(in, item, ',');) {
            if (item.find_first_not_of(" \t") != std::string::npos) v.list->push_back(yamlScalar(item));
        }
        return v;
    }
    return Value::of(s);
}

struct YamlLine {
    int indent;
    std::string text;
};

Value yamlBlock(const std::vector<YamlLine>& lines, std::size_t& i, int indent) {
    Value out;
    if (i >= lines.size()) return out;
    const bool list = lines[i].text.rfind("- ", 0) == 0 || lines[i].text == "-";
    if (list) {
        out.kind = Value::ListKind;
        out.list = std::make_shared<List>();
    } else {
        out.kind = Value::DictKind;
        out.dict = std::make_shared<Dict>();
    }
    while (i < lines.size() && lines[i].indent == indent) {
        const std::string& t = lines[i].text;
        if (list) {
            if (t.rfind("-", 0) != 0) break;
            const std::string rest = t.size() > 1 ? t.substr(2) : std::string();
            ++i;
            if (rest.empty()) {
                out.list->push_back(i < lines.size() && lines[i].indent > indent ? yamlBlock(lines, i, lines[i].indent) : Value{});
            } else {
                out.list->push_back(yamlScalar(rest));
            }
            continue;
        }
        // key: value
        std::size_t colon = std::string::npos;
        char quote = 0;
        for (std::size_t k = 0; k < t.size(); ++k) {
            if (quote) {
                if (t[k] == quote) quote = 0;
            } else if (t[k] == '"' || t[k] == '\'') {
                quote = t[k];
            } else if (t[k] == ':' && (k + 1 == t.size() || t[k + 1] == ' ')) {
                colon = k;
                break;
            }
        }
        if (colon == std::string::npos) {
            ++i;
            continue;
        }
        std::string key = t.substr(0, colon);
        key.erase(key.find_last_not_of(" \t") + 1);
        if (key.size() >= 2 && (key.front() == '"' || key.front() == '\'')) key = key.substr(1, key.size() - 2);
        std::string rest = t.substr(colon + 1);
        rest.erase(0, rest.find_first_not_of(" \t"));
        ++i;
        if (rest.empty()) {
            if (i < lines.size() && lines[i].indent > indent) {
                out.dict->emplace_back(key, yamlBlock(lines, i, lines[i].indent));
            } else if (i < lines.size() && lines[i].indent == indent && lines[i].text.rfind("- ", 0) == 0) {
                out.dict->emplace_back(key, yamlBlock(lines, i, indent));
            } else {
                out.dict->emplace_back(key, Value{});
            }
        } else {
            out.dict->emplace_back(key, yamlScalar(rest));
        }
    }
    return out;
}

Value parseYaml(const std::string& text) {
    std::vector<YamlLine> lines;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        // Comments: a # outside quotes, at the start or after a space.
        char quote = 0;
        for (std::size_t k = 0; k < line.size(); ++k) {
            if (quote) {
                if (line[k] == quote) quote = 0;
            } else if (line[k] == '"' || line[k] == '\'') {
                quote = line[k];
            } else if (line[k] == '#' && (k == 0 || line[k - 1] == ' ' || line[k - 1] == '\t')) {
                line.erase(k);
                break;
            }
        }
        while (!line.empty() && (line.back() == ' ' || line.back() == '\r' || line.back() == '\t')) line.pop_back();
        const std::size_t first = line.find_first_not_of(' ');
        if (first == std::string::npos) continue;
        if (line.compare(first, 3, "---") == 0) continue;
        lines.push_back({static_cast<int>(first), line.substr(first)});
    }
    std::size_t i = 0;
    if (lines.empty()) return Value{};
    return yamlBlock(lines, i, lines[0].indent);
}

// --- The expression parser.

struct Token {
    enum Kind { End, Number, String, Name, Op } kind = End;
    std::string text;
    double number = 0.0;
};

std::vector<Token> tokenize(const std::string& s) {
    std::vector<Token> out;
    std::size_t i = 0;
    while (i < s.size()) {
        const char c = s[i];
        if (std::isspace(static_cast<unsigned char>(c))) {
            ++i;
            continue;
        }
        if (std::isdigit(static_cast<unsigned char>(c)) || (c == '.' && i + 1 < s.size() && std::isdigit(static_cast<unsigned char>(s[i + 1])))) {
            char* end = nullptr;
            const double v = std::strtod(s.c_str() + i, &end);
            Token t;
            t.kind = Token::Number;
            t.number = v;
            i = static_cast<std::size_t>(end - s.c_str());
            out.push_back(t);
            continue;
        }
        if (c == '"' || c == '\'') {
            const std::size_t end = s.find(c, i + 1);
            if (end == std::string::npos) throw std::runtime_error("a string is not closed");
            Token t;
            t.kind = Token::String;
            t.text = s.substr(i + 1, end - i - 1);
            out.push_back(t);
            i = end + 1;
            continue;
        }
        if (std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
            std::size_t j = i;
            while (j < s.size() && (std::isalnum(static_cast<unsigned char>(s[j])) || s[j] == '_')) ++j;
            Token t;
            t.kind = Token::Name;
            t.text = s.substr(i, j - i);
            out.push_back(t);
            i = j;
            continue;
        }
        static const char* ops[] = {"**", "//", "==", "!=", "<=", ">=", "+", "-", "*", "/", "%", "(", ")", "[", "]", ",", ".", "<", ">", "=", ":", "{", "}"};
        bool matched = false;
        for (const char* op : ops) {
            const std::size_t n = std::strlen(op);
            if (s.compare(i, n, op) == 0) {
                Token t;
                t.kind = Token::Op;
                t.text = op;
                out.push_back(t);
                i += n;
                matched = true;
                break;
            }
        }
        if (!matched) throw std::runtime_error(std::string("unexpected '") + c + "'");
    }
    out.push_back(Token{});
    return out;
}

class Xacro;

class Expression {
public:
    Expression(const std::string& text, Xacro& xacro) : m_tokens(tokenize(text)), m_xacro(xacro) {}
    Value parse() {
        Value v = ternary();
        if (peek().kind != Token::End) throw std::runtime_error("unexpected '" + peek().text + "'");
        return v;
    }

private:
    const Token& peek(std::size_t ahead = 0) const { return m_tokens[std::min(m_pos + ahead, m_tokens.size() - 1)]; }
    bool isOp(const char* op, std::size_t ahead = 0) const { return peek(ahead).kind == Token::Op && peek(ahead).text == op; }
    bool isName(const char* name, std::size_t ahead = 0) const { return peek(ahead).kind == Token::Name && peek(ahead).text == name; }
    void expect(const char* op) {
        if (!isOp(op)) throw std::runtime_error(std::string("'") + op + "' expected");
        ++m_pos;
    }

    // Skips tokens up to (not over) one of 'stops' (names) or a closing bracket, a comma or a colon,
    // at this depth: the part of an expression Python would not evaluate.
    std::size_t skipTo(std::size_t from, std::initializer_list<const char*> stops) const {
        int depth = 0;
        for (std::size_t k = from; k < m_tokens.size(); ++k) {
            const Token& t = m_tokens[k];
            if (t.kind == Token::End) return k;
            if (t.kind == Token::Op) {
                if (t.text == "(" || t.text == "[" || t.text == "{") ++depth;
                else if (t.text == ")" || t.text == "]" || t.text == "}") {
                    if (depth == 0) return k;
                    --depth;
                } else if (depth == 0 && (t.text == "," || t.text == ":")) {
                    return k;
                }
            } else if (depth == 0 && t.kind == Token::Name) {
                for (const char* stop : stops) {
                    if (t.text == stop) return k;
                }
            }
        }
        return m_tokens.size() - 1;
    }

    Value ternary() {
        // a if c else b: c first, then only the side it picks.
        const std::size_t start = m_pos;
        const std::size_t at = skipTo(start, {"if"});
        if (!(m_tokens[at].kind == Token::Name && m_tokens[at].text == "if")) return orExpr();
        m_pos = at + 1;
        const Value c = orExpr();
        if (!isName("else")) throw std::runtime_error("'else' expected");
        ++m_pos;
        if (truth(c)) {
            const std::size_t elsePos = m_pos;
            m_pos = start;
            Value a = orExpr();
            if (m_pos != at) throw std::runtime_error("unexpected '" + peek().text + "'");
            m_pos = skipTo(elsePos, {});
            return a;
        }
        return ternary();
    }
    Value orExpr() {
        Value a = andExpr();
        while (isName("or")) {
            ++m_pos;
            if (truth(a)) {
                m_pos = skipTo(m_pos, {"or", "if", "else"});
                continue;
            }
            a = andExpr();
        }
        return a;
    }
    Value andExpr() {
        Value a = notExpr();
        while (isName("and")) {
            ++m_pos;
            if (!truth(a)) {
                m_pos = skipTo(m_pos, {"and", "or", "if", "else"});
                continue;
            }
            a = notExpr();
        }
        return a;
    }
    Value notExpr() {
        if (isName("not")) {
            ++m_pos;
            return Value::boolean(!truth(notExpr()));
        }
        return comparison();
    }
    static bool contains(const Value& container, const Value& item) {
        if (container.kind == Value::DictKind) return container.at(toText(item)) != nullptr;
        if (container.kind == Value::ListKind) {
            for (const Value& v : *container.list) {
                if (equalValues(v, item)) return true;
            }
            return false;
        }
        if (container.kind == Value::String) return container.text.find(toText(item)) != std::string::npos;
        return false;
    }
    Value comparison() {
        Value a = sum();
        for (;;) {
            std::string op;
            if (peek().kind == Token::Op && (peek().text == "==" || peek().text == "!=" || peek().text == "<" || peek().text == ">" ||
                                             peek().text == "<=" || peek().text == ">=")) {
                op = peek().text;
                ++m_pos;
            } else if (isName("in")) {
                op = "in";
                ++m_pos;
            } else if (isName("not") && isName("in", 1)) {
                op = "not in";
                m_pos += 2;
            } else if (isName("is")) {
                ++m_pos;
                op = "==";
                if (isName("not")) {
                    ++m_pos;
                    op = "!=";
                }
            } else {
                break;
            }
            Value b = sum();
            bool r = false;
            if (op == "==") r = equalValues(a, b);
            else if (op == "!=") r = !equalValues(a, b);
            else if (op == "in") r = contains(b, a);
            else if (op == "not in") r = !contains(b, a);
            else if (a.kind == Value::String && b.kind == Value::String) {
                r = op == "<" ? a.text < b.text : op == ">" ? a.text > b.text : op == "<=" ? a.text <= b.text : a.text >= b.text;
            } else {
                const double x = numberOf(a), y = numberOf(b);
                r = op == "<" ? x < y : op == ">" ? x > y : op == "<=" ? x <= y : x >= y;
            }
            a = Value::boolean(r);
        }
        return a;
    }
    Value sum() {
        Value a = term();
        while (isOp("+") || isOp("-")) {
            const bool plus = isOp("+");
            ++m_pos;
            Value b = term();
            if (plus && a.kind == Value::String && b.kind == Value::String) {
                a = Value::of(a.text + b.text);
            } else if (plus && a.kind == Value::ListKind && b.kind == Value::ListKind) {
                Value l;
                l.kind = Value::ListKind;
                l.list = std::make_shared<List>(*a.list);
                l.list->insert(l.list->end(), b.list->begin(), b.list->end());
                a = l;
            } else {
                a = Value::of(plus ? numberOf(a) + numberOf(b) : numberOf(a) - numberOf(b));
            }
        }
        return a;
    }
    Value term() {
        Value a = unary();
        while (isOp("*") || isOp("/") || isOp("//") || isOp("%")) {
            const std::string op = peek().text;
            ++m_pos;
            Value b = unary();
            if (op == "*" && a.kind == Value::String) {
                std::string out;
                for (int k = 0; k < static_cast<int>(numberOf(b)); ++k) out += a.text;
                a = Value::of(out);
                continue;
            }
            const double x = numberOf(a), y = numberOf(b);
            if (op == "*") a = Value::of(x * y);
            else if (op == "/") a = Value::of(x / y);
            else if (op == "//") a = Value::of(std::floor(x / y));
            else a = Value::of(x - y * std::floor(x / y));
        }
        return a;
    }
    Value unary() {
        if (isOp("-")) {
            ++m_pos;
            return Value::of(-numberOf(unary()));
        }
        if (isOp("+")) {
            ++m_pos;
            return Value::of(numberOf(unary()));
        }
        return power();
    }
    Value power() {
        Value a = postfix();
        if (isOp("**")) {
            ++m_pos;
            Value b = unary();
            return Value::of(std::pow(numberOf(a), numberOf(b)));
        }
        return a;
    }
    Value postfix();
    Value atom(std::string& callable);
    Value call(const std::string& name, std::vector<Value> args, Dict keywords);

    std::vector<Token> m_tokens;
    std::size_t m_pos = 0;
    Xacro& m_xacro;
};

// ---------------------------------------------------------------------------------------------
// xacro

class Xacro {
public:
    Xacro(std::map<std::string, std::string> packages, std::map<std::string, std::string> args)
        : m_packages(std::move(packages)), m_args(std::move(args)) {
        m_scopes.emplace_back();
    }

    std::vector<std::string> warnings;

    std::unique_ptr<Element> run(const fs::path& path, std::string* error) {
        auto root = readXml(path, error);
        if (!root) return nullptr;
        m_files.push_back(path);
        auto out = std::make_unique<Element>();
        out->name = root->name;
        for (const auto& [k, v] : root->attributes) {
            if (k.rfind("xmlns", 0) == 0) continue;
            out->attributes.emplace_back(k, k == "name" ? std::string() : v);
        }
        // The arguments come first, so that the name can use them.
        try {
            for (const auto& c : root->children) expand(*c, *out, {});
            if (const std::string* name = root->find("name")) out->set("name", substitute(*name));
        } catch (const std::exception& e) {
            if (error) *error = utf8Of(path) + ": " + e.what();
            return nullptr;
        }
        m_files.pop_back();
        return out;
    }

    // --- names
    const Value* lookup(const std::string& name) const {
        for (auto it = m_scopes.rbegin(); it != m_scopes.rend(); ++it) {
            const auto f = it->find(name);
            if (f != it->end()) return &f->second;
        }
        return nullptr;
    }
    std::string find(const std::string& package) const {
        const auto it = m_packages.find(package);
        if (it == m_packages.end()) throw std::runtime_error("ROS package '" + package + "' not found (add its folder)");
        return it->second;
    }
    fs::path currentFolder() const { return m_files.empty() ? fs::path() : m_files.back().parent_path(); }
    Value loadYaml(const std::string& file) {
        fs::path p = pathOf(resolvePackageUrl(file));
        if (p.is_relative()) p = currentFolder() / p;
        const auto text = readText(p);
        if (!text) throw std::runtime_error(utf8Of(p) + ": cannot be read");
        return parseYaml(*text);
    }
    std::string resolvePackageUrl(const std::string& url) const {
        if (url.rfind("package://", 0) == 0) {
            const std::size_t slash = url.find('/', 10);
            const std::string pkg = url.substr(10, slash == std::string::npos ? std::string::npos : slash - 10);
            return find(pkg) + (slash == std::string::npos ? std::string() : url.substr(slash));
        }
        if (url.rfind("file://", 0) == 0) return url.substr(7);
        return url;
    }

    Value evaluate(const std::string& expression) {
        // $(...) inside an expression first, as xacro does ('$(arg x)' == 'y').
        Expression e(expression.find("$(") != std::string::npos ? extensionsOnly(expression) : expression, *this);
        return e.parse();
    }

    // ${...} and $(...) in a text; a text that is one ${} alone keeps its value's kind.
    Value substituteValue(const std::string& text) {
        std::string trimmed = text;
        trimmed.erase(0, trimmed.find_first_not_of(" \t\r\n"));
        trimmed.erase(trimmed.find_last_not_of(" \t\r\n") + 1);
        if (trimmed.rfind("${", 0) == 0) {
            const std::size_t end = closing(trimmed, 2, '{', '}');
            if (end == trimmed.size() - 1) return evaluate(trimmed.substr(2, end - 2));
        }
        return Value::of(substitute(text));
    }
    std::string substitute(const std::string& text) {
        if (text.find('$') == std::string::npos) return text;
        std::string out;
        std::size_t i = 0;
        while (i < text.size()) {
            if (text[i] == '$' && i + 1 < text.size() && text[i + 1] == '$') {
                out.push_back('$');
                i += 2;
                continue;
            }
            if (text[i] == '$' && i + 1 < text.size() && (text[i + 1] == '{' || text[i + 1] == '(')) {
                const char open = text[i + 1], close = open == '{' ? '}' : ')';
                const std::size_t end = closing(text, i + 2, open, close);
                if (end == std::string::npos) throw std::runtime_error("'" + text + "': not closed");
                const std::string inner = text.substr(i + 2, end - i - 2);
                if (open == '{') {
                    out += toText(evaluate(inner));
                } else {
                    out += extension(substitute(inner));
                }
                i = end + 1;
                continue;
            }
            out.push_back(text[i++]);
        }
        return out;
    }

private:
    static std::size_t closing(const std::string& text, std::size_t from, char open, char close) {
        int depth = 1;
        char quote = 0;
        for (std::size_t k = from; k < text.size(); ++k) {
            const char c = text[k];
            if (quote) {
                if (c == quote) quote = 0;
                continue;
            }
            if (c == '\'' || c == '"') quote = c;
            else if (c == open) ++depth;
            else if (c == close && --depth == 0) return k;
        }
        return std::string::npos;
    }

    std::string extensionsOnly(const std::string& text) {
        std::string out;
        std::size_t i = 0;
        while (i < text.size()) {
            if (text[i] == '$' && i + 1 < text.size() && text[i + 1] == '(') {
                const std::size_t end = closing(text, i + 2, '(', ')');
                if (end == std::string::npos) throw std::runtime_error("'" + text + "': not closed");
                out += extension(substitute(text.substr(i + 2, end - i - 2)));
                i = end + 1;
                continue;
            }
            out.push_back(text[i++]);
        }
        return out;
    }

    std::string extension(const std::string& body) {
        std::istringstream in(body);
        std::string command;
        in >> command;
        std::string rest;
        std::getline(in, rest);
        rest.erase(0, rest.find_first_not_of(" \t"));
        if (command == "find") return find(rest);
        if (command == "arg") {
            const auto it = m_args.find(rest);
            if (it == m_args.end()) throw std::runtime_error("argument '" + rest + "' has no value");
            return it->second;
        }
        if (command == "env" || command == "optenv") {
            std::istringstream words(rest);
            std::string name, fallback;
            words >> name;
            std::getline(words, fallback);
            fallback.erase(0, fallback.find_first_not_of(" \t"));
            const char* v = std::getenv(name.c_str());
            if (v) return v;
            if (command == "env") throw std::runtime_error("environment variable '" + name + "' is not set");
            return fallback;
        }
        if (command == "dirname") return utf8Of(currentFolder());
        if (command == "eval") return toText(evaluate(rest));
        throw std::runtime_error("$(" + command + ") is not known");
    }

    static std::string xacroName(const std::string& tag) {
        if (tag.rfind("xacro:", 0) == 0) return tag.substr(6);
        return {};
    }

    void setProperty(const std::string& name, Value value, const std::string& scope) {
        if (scope == "global") m_scopes.front()[name] = std::move(value);
        else if (scope == "parent" && m_scopes.size() >= 2) m_scopes[m_scopes.size() - 2][name] = std::move(value);
        else m_scopes.back()[name] = std::move(value);
    }

    using Blocks = std::map<std::string, std::vector<const Element*>>;

    void expand(const Element& node, Element& parent, const Blocks& blocks) {
        const std::string local = xacroName(node.name);
        if (local.empty()) {
            auto out = std::make_unique<Element>();
            out->name = node.name;
            for (const auto& [k, v] : node.attributes) {
                if (k.rfind("xmlns", 0) == 0) continue;
                out->attributes.emplace_back(k, substitute(v));
            }
            out->text = substitute(node.text);
            Element* raw = out.get();
            parent.children.push_back(std::move(out));
            for (const auto& c : node.children) expand(*c, *raw, blocks);
            return;
        }
        if (local == "include") {
            fs::path file = pathOf(resolvePackageUrl(substitute(node.get("filename"))));
            if (file.is_relative()) file = currentFolder() / file;
            std::string error;
            auto root = readXml(file, &error);
            if (!root) throw std::runtime_error(error);
            m_files.push_back(file);
            m_included.push_back(std::move(root));
            const Element* included = m_included.back().get();
            for (const auto& c : included->children) expand(*c, parent, blocks);
            m_files.pop_back();
        } else if (local == "property") {
            const std::string name = substitute(node.get("name"));
            const std::string scope = node.get("scope");
            if (const std::string* value = node.find("value")) {
                Value v = substituteValue(*value);
                if (v.kind == Value::String) v = fromText(v.text);
                setProperty(name, v, scope);
            } else if (const std::string* fallback = node.find("default")) {
                if (!lookup(name)) {
                    Value v = substituteValue(*fallback);
                    if (v.kind == Value::String) v = fromText(v.text);
                    setProperty(name, v, scope);
                }
            } else {
                // A block: its elements.
                Value v;
                v.kind = Value::Block;
                v.block = std::make_shared<std::vector<std::shared_ptr<Element>>>();
                for (const auto& c : node.children) v.block->push_back(std::shared_ptr<Element>(c->clone().release()));
                setProperty(name, v, scope);
            }
        } else if (local == "arg") {
            const std::string name = node.get("name");
            if (!m_args.count(name)) m_args[name] = substitute(node.get("default"));
        } else if (local == "macro") {
            m_macros[node.get("name")] = &node;
        } else if (local == "if" || local == "unless") {
            const bool value = truth(substituteValue(node.get("value")));
            if ((local == "if") == value) {
                for (const auto& c : node.children) expand(*c, parent, blocks);
            }
        } else if (local == "insert_block") {
            const std::string name = substitute(node.get("name"));
            const auto it = blocks.find(name);
            if (it != blocks.end()) {
                for (const Element* c : it->second) expand(*c, parent, blocks);
            } else if (const Value* v = lookup(name); v && v->kind == Value::Block) {
                const auto keep = v->block;  // the property may change while it is expanded
                for (const auto& c : *keep) expand(*c, parent, blocks);
            } else {
                throw std::runtime_error("no block '" + name + "'");
            }
        } else if (local == "call") {
            const std::string name = substitute(node.get("macro"));
            const auto it = m_macros.find(name);
            if (it == m_macros.end()) throw std::runtime_error("no macro '" + name + "'");
            callMacro(*it->second, node, parent, blocks);
        } else if (local == "element") {
            auto out = std::make_unique<Element>();
            out->name = substitute(node.get("xacro:name"));
            for (const auto& [k, v] : node.attributes) {
                if (k != "xacro:name") out->attributes.emplace_back(k, substitute(v));
            }
            Element* raw = out.get();
            parent.children.push_back(std::move(out));
            for (const auto& c : node.children) expand(*c, *raw, blocks);
        } else if (local == "attribute") {
            parent.set(substitute(node.get("name")), substitute(node.get("value")));
        } else if (const auto it = m_macros.find(local); it != m_macros.end()) {
            callMacro(*it->second, node, parent, blocks);
        } else {
            warnings.push_back("xacro:" + local + " is not known; left out");
        }
    }

    void callMacro(const Element& macro, const Element& node, Element& parent, const Blocks& outerBlocks) {
        if (++m_depth > 200) throw std::runtime_error("macros call each other too deep");
        std::map<std::string, Value> scope;
        Blocks blocks;
        std::vector<const Element*> children;
        for (const auto& c : node.children) {
            if (!c->name.empty()) children.push_back(c.get());
        }
        std::size_t next = 0;
        std::istringstream params(macro.get("params"));
        for (std::string p; params >> p;) {
            std::string name = p, fallback;
            bool hasDefault = false;
            if (const auto eq = p.find(":="); eq != std::string::npos) {
                name = p.substr(0, eq);
                fallback = p.substr(eq + 2);
                hasDefault = true;
            } else if (const auto e2 = p.find('='); e2 != std::string::npos) {
                name = p.substr(0, e2);
                fallback = p.substr(e2 + 1);
                hasDefault = true;
            }
            if (name.rfind("**", 0) == 0) {
                std::vector<const Element*> all(children.begin() + static_cast<std::ptrdiff_t>(std::min(next, children.size())), children.end());
                blocks[name.substr(2)] = all;
                next = children.size();
                continue;
            }
            if (name.rfind("*", 0) == 0) {
                if (next < children.size()) {
                    // A block given as <xacro:insert_block> in the call stands for the outer block.
                    const Element* c = children[next++];
                    if (xacroName(c->name) == "insert_block") {
                        const auto it = outerBlocks.find(c->get("name"));
                        blocks[name.substr(1)] = it != outerBlocks.end() ? it->second : std::vector<const Element*>{};
                    } else {
                        blocks[name.substr(1)] = {c};
                    }
                }
                continue;
            }
            if (const std::string* given = node.find(name)) {
                Value v = substituteValue(*given);
                if (v.kind == Value::String) v = fromText(v.text);
                scope[name] = v;
            } else if (hasDefault) {
                if (fallback.rfind("^", 0) == 0) {
                    const Value* outer = lookup(name);
                    if (outer) {
                        scope[name] = *outer;
                        continue;
                    }
                    fallback = fallback.rfind("^|", 0) == 0 ? fallback.substr(2) : std::string();
                    if (fallback.empty()) throw std::runtime_error("macro " + macro.get("name") + ": '" + name + "' has no value");
                }
                Value v = substituteValue(fallback);
                if (v.kind == Value::String) v = fromText(v.text);
                scope[name] = v;
            } else {
                throw std::runtime_error("macro " + macro.get("name") + ": '" + name + "' is not given");
            }
        }
        m_scopes.push_back(std::move(scope));
        for (const auto& c : macro.children) expand(*c, parent, blocks);
        m_scopes.pop_back();
        --m_depth;
    }

    std::map<std::string, std::string> m_packages;
    std::map<std::string, std::string> m_args;
    std::vector<std::map<std::string, Value>> m_scopes;
    std::map<std::string, const Element*> m_macros;
    std::vector<std::unique_ptr<Element>> m_included;  // kept: macros point into them
    std::vector<fs::path> m_files;
    int m_depth = 0;
};

Value Expression::atom(std::string& callable) {
    const Token t = peek();
    if (t.kind == Token::Number) {
        ++m_pos;
        return Value::of(t.number);
    }
    if (t.kind == Token::String) {
        ++m_pos;
        std::string s = t.text;
        // Adjacent strings join.
        while (peek().kind == Token::String) s += m_tokens[m_pos++].text;
        return Value::of(s);
    }
    if (t.kind == Token::Op && t.text == "(") {
        ++m_pos;
        Value v = ternary();
        expect(")");
        return v;
    }
    if (t.kind == Token::Op && t.text == "[") {
        ++m_pos;
        Value l;
        l.kind = Value::ListKind;
        l.list = std::make_shared<List>();
        while (!isOp("]")) {
            l.list->push_back(ternary());
            if (isOp(",")) ++m_pos;
            else break;
        }
        expect("]");
        return l;
    }
    if (t.kind == Token::Op && t.text == "{") {
        ++m_pos;
        Value d;
        d.kind = Value::DictKind;
        d.dict = std::make_shared<Dict>();
        while (!isOp("}")) {
            const Value k = ternary();
            expect(":");
            d.dict->emplace_back(toText(k), ternary());
            if (isOp(",")) ++m_pos;
            else break;
        }
        expect("}");
        return d;
    }
    if (t.kind == Token::Name) {
        ++m_pos;
        std::string name = t.text;
        if (name == "True" || name == "true") return Value::boolean(true);
        if (name == "False" || name == "false") return Value::boolean(false);
        if (name == "None") return Value{};
        // Modules: math.x, xacro.x.
        if ((name == "math" || name == "xacro") && isOp(".") && peek(1).kind == Token::Name) {
            name = peek(1).text;
            m_pos += 2;
        }
        if (isOp("(")) {
            callable = name;
            return Value{};
        }
        if (const Value* v = m_xacro.lookup(name)) return *v;
        if (name == "pi") return Value::of(kPi);
        if (name == "e") return Value::of(std::exp(1.0));
        if (name == "inf") return Value::of(INFINITY);
        throw std::runtime_error("'" + name + "' is not defined");
    }
    throw std::runtime_error("unexpected '" + t.text + "'");
}

Value Expression::postfix() {
    std::string callable;
    Value v = atom(callable);
    for (;;) {
        if (isOp("(")) {
            ++m_pos;
            std::vector<Value> args;
            Dict keywords;
            while (!isOp(")")) {
                if (peek().kind == Token::Name && isOp("=", 1)) {
                    const std::string key = peek().text;
                    m_pos += 2;
                    keywords.emplace_back(key, ternary());
                } else {
                    args.push_back(ternary());
                }
                if (isOp(",")) ++m_pos;
                else break;
            }
            expect(")");
            if (callable.empty()) throw std::runtime_error("only functions can be called");
            v = call(callable, std::move(args), std::move(keywords));
            callable.clear();
        } else if (isOp("[")) {
            ++m_pos;
            const Value key = ternary();
            expect("]");
            if (v.kind == Value::DictKind) {
                const Value* found = v.at(toText(key));
                if (!found) throw std::runtime_error("no key '" + toText(key) + "'");
                v = *found;
            } else if (v.kind == Value::ListKind) {
                long index = static_cast<long>(numberOf(key));
                if (index < 0) index += static_cast<long>(v.list->size());
                if (index < 0 || index >= static_cast<long>(v.list->size())) throw std::runtime_error("index out of range");
                v = (*v.list)[static_cast<std::size_t>(index)];
            } else if (v.kind == Value::String) {
                long index = static_cast<long>(numberOf(key));
                if (index < 0) index += static_cast<long>(v.text.size());
                v = Value::of(v.text.substr(static_cast<std::size_t>(index), 1));
            } else {
                throw std::runtime_error("cannot index " + toText(v));
            }
        } else if (isOp(".") && peek(1).kind == Token::Name) {
            // A dict's key as an attribute, or a method.
            const std::string member = peek(1).text;
            m_pos += 2;
            if (isOp("(")) {
                ++m_pos;
                std::vector<Value> args;
                while (!isOp(")")) {
                    args.push_back(ternary());
                    if (isOp(",")) ++m_pos;
                    else break;
                }
                expect(")");
                if (member == "get" && v.kind == Value::DictKind && !args.empty()) {
                    const Value* f = v.at(toText(args[0]));
                    v = f ? *f : (args.size() > 1 ? args[1] : Value{});
                } else if (member == "keys" && v.kind == Value::DictKind) {
                    Value l;
                    l.kind = Value::ListKind;
                    l.list = std::make_shared<List>();
                    for (const auto& [k, x] : *v.dict) l.list->push_back(Value::of(k));
                    v = l;
                } else if ((member == "lower" || member == "upper") && v.kind == Value::String) {
                    std::string s = v.text;
                    std::transform(s.begin(), s.end(), s.begin(), [&](unsigned char c) {
                        return static_cast<char>(member == "lower" ? std::tolower(c) : std::toupper(c));
                    });
                    v = Value::of(s);
                } else if (member == "replace" && v.kind == Value::String && args.size() >= 2) {
                    std::string s = v.text;
                    const std::string a = toText(args[0]), b = toText(args[1]);
                    for (std::size_t at = 0; !a.empty() && (at = s.find(a, at)) != std::string::npos; at += b.size()) s.replace(at, a.size(), b);
                    v = Value::of(s);
                } else {
                    throw std::runtime_error("." + member + "() is not known");
                }
            } else {
                const Value* f = v.at(member);
                if (!f) throw std::runtime_error("no key '" + member + "'");
                v = *f;
            }
        } else {
            break;
        }
    }
    if (!callable.empty()) throw std::runtime_error("'" + callable + "' is not defined");
    return v;
}

Value Expression::call(const std::string& name, std::vector<Value> args, Dict keywords) {
    const auto arg = [&](std::size_t i) {
        if (i >= args.size()) throw std::runtime_error(name + "() needs more arguments");
        return numberOf(args[i]);
    };
    if (name == "radians") return Value::of(arg(0) * kPi / 180.0);
    if (name == "degrees") return Value::of(arg(0) * 180.0 / kPi);
    if (name == "sin") return Value::of(std::sin(arg(0)));
    if (name == "cos") return Value::of(std::cos(arg(0)));
    if (name == "tan") return Value::of(std::tan(arg(0)));
    if (name == "asin") return Value::of(std::asin(arg(0)));
    if (name == "acos") return Value::of(std::acos(arg(0)));
    if (name == "atan") return Value::of(std::atan(arg(0)));
    if (name == "atan2") return Value::of(std::atan2(arg(0), arg(1)));
    if (name == "sqrt") return Value::of(std::sqrt(arg(0)));
    if (name == "exp") return Value::of(std::exp(arg(0)));
    if (name == "log") return Value::of(std::log(arg(0)));
    if (name == "floor") return Value::of(std::floor(arg(0)));
    if (name == "ceil") return Value::of(std::ceil(arg(0)));
    if (name == "fabs" || name == "abs") return Value::of(std::fabs(arg(0)));
    if (name == "pow") return Value::of(std::pow(arg(0), arg(1)));
    if (name == "round") {
        const double digits = args.size() > 1 ? arg(1) : 0.0;
        const double f = std::pow(10.0, digits);
        return Value::of(std::nearbyint(arg(0) * f) / f);
    }
    if (name == "int") return Value::of(std::trunc(arg(0)));
    if (name == "float") return Value::of(arg(0));
    if (name == "str") return Value::of(args.empty() ? std::string() : toText(args[0]));
    if (name == "bool") return Value::boolean(!args.empty() && truth(args[0]));
    if (name == "len") {
        if (args.empty()) throw std::runtime_error("len() needs an argument");
        const Value& v = args[0];
        return Value::of(static_cast<double>(v.kind == Value::ListKind ? v.list->size() : v.kind == Value::DictKind ? v.dict->size() : toText(v).size()));
    }
    if (name == "min" || name == "max") {
        std::vector<double> xs;
        if (args.size() == 1 && args[0].kind == Value::ListKind) {
            for (const Value& v : *args[0].list) xs.push_back(numberOf(v));
        } else {
            for (const Value& v : args) xs.push_back(numberOf(v));
        }
        if (xs.empty()) throw std::runtime_error(name + "() of nothing");
        return Value::of(name == "min" ? *std::min_element(xs.begin(), xs.end()) : *std::max_element(xs.begin(), xs.end()));
    }
    if (name == "dict") {
        Value d;
        d.kind = Value::DictKind;
        d.dict = std::make_shared<Dict>(std::move(keywords));
        return d;
    }
    if (name == "list") {
        Value l;
        l.kind = Value::ListKind;
        l.list = std::make_shared<List>();
        if (!args.empty() && args[0].kind == Value::ListKind) *l.list = *args[0].list;
        return l;
    }
    if (name == "load_yaml") {
        if (args.empty()) throw std::runtime_error("load_yaml() needs a file");
        return m_xacro.loadYaml(toText(args[0]));
    }
    if (name == "arg") {
        if (args.empty()) throw std::runtime_error("arg() needs a name");
        return Value::of(m_xacro.substitute("$(arg " + toText(args[0]) + ")"));
    }
    throw std::runtime_error(name + "() is not known");
}

// ---------------------------------------------------------------------------------------------
// Meshes: triangles in metres (9 numbers each), a colour per part.

struct Part {
    std::vector<double> triangles;
    bool coloured = false;
    std::array<double, 3> colour{0.7, 0.7, 0.7};
};

std::vector<double> readStlTriangles(const fs::path& path) {
    std::vector<double> out;
    const auto data = readText(path);
    if (!data) return out;
    const std::string& d = *data;
    if (d.size() >= 84) {
        std::uint32_t n = 0;
        std::memcpy(&n, d.data() + 80, 4);
        if (84 + 50ull * n == d.size()) {
            out.reserve(n * 9ull);
            for (std::uint32_t t = 0; t < n; ++t) {
                const char* r = d.data() + 84 + 50ull * t + 12;
                for (int k = 0; k < 9; ++k) {
                    float f = 0;
                    std::memcpy(&f, r + 4 * k, 4);
                    out.push_back(f);
                }
            }
            return out;
        }
    }
    std::istringstream in(d);
    for (std::string word; in >> word;) {
        if (word == "vertex") {
            double x = 0, y = 0, z = 0;
            in >> x >> y >> z;
            out.push_back(x);
            out.push_back(y);
            out.push_back(z);
        }
    }
    out.resize(out.size() / 9 * 9);
    return out;
}

std::vector<double> numbersIn(const std::string& text) {
    std::vector<double> out;
    const char* p = text.c_str();
    char* end = nullptr;
    for (;;) {
        while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
        if (!*p) break;
        const double v = std::strtod(p, &end);
        if (end == p) break;
        out.push_back(v);
        p = end;
    }
    return out;
}

// A general 3x4 matrix (rows), not only rigid ones.
struct Matrix {
    double m[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
    Matrix operator*(const Matrix& b) const {
        Matrix r;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 3; ++k) s += m[i * 4 + k] * b.m[k * 4 + j];
                r.m[i * 4 + j] = s + (j == 3 ? m[i * 4 + 3] : 0.0);
            }
        }
        return r;
    }
    void apply(const double* p, double* out) const {
        for (int i = 0; i < 3; ++i) out[i] = m[i * 4] * p[0] + m[i * 4 + 1] * p[1] + m[i * 4 + 2] * p[2] + m[i * 4 + 3];
    }
    static Matrix of(const Transform& t) {
        Matrix r;
        for (int i = 0; i < 12; ++i) r.m[i] = t.m[static_cast<std::size_t>(i)];
        return r;
    }
};

Matrix daeMatrix(const Element& node) {
    Matrix M;
    for (const auto& c : node.children) {
        const auto v = numbersIn(c->text);
        Matrix T;
        if (c->name == "matrix" && v.size() == 16) {
            for (int i = 0; i < 12; ++i) T.m[i] = v[static_cast<std::size_t>(i)];
        } else if (c->name == "translate" && v.size() >= 3) {
            T.m[3] = v[0];
            T.m[7] = v[1];
            T.m[11] = v[2];
        } else if (c->name == "rotate" && v.size() >= 4) {
            T = Matrix::of(Transform::rotation(v[0], v[1], v[2], v[3] * kPi / 180.0));
        } else if (c->name == "scale" && v.size() >= 3) {
            T.m[0] = v[0];
            T.m[5] = v[1];
            T.m[10] = v[2];
        } else {
            continue;
        }
        M = M * T;
    }
    return M;
}

// A COLLADA file's triangles, in metres by its unit (or 'unitScale'), turned Z up by its up axis
// when 'honourUp'.
std::vector<Part> readDae(const Element& root, bool honourUp, double unitScale) {
    std::vector<Part> parts;
    double scale = 1.0;
    std::string up = "Y_UP";
    if (const Element* asset = root.child("asset")) {
        if (const Element* unit = asset->child("unit")) {
            double s = 0.0;
            if (parseNumber(unit->get("meter"), s) && s > 0) scale = s;
        }
        if (const Element* u = asset->child("up_axis")) {
            std::string t = u->text;
            t.erase(0, t.find_first_not_of(" \t\r\n"));
            t.erase(t.find_last_not_of(" \t\r\n") + 1);
            up = t;
        }
    }
    if (unitScale > 0) scale = unitScale;
    // Colours: material to effect to diffuse colour.
    std::map<std::string, std::array<double, 3>> effects, materials;
    std::vector<const Element*> list;
    root.descendants("effect", list);
    for (const Element* eff : list) {
        std::vector<const Element*> diffuse;
        eff->descendants("diffuse", diffuse);
        for (const Element* d : diffuse) {
            if (const Element* c = d->child("color")) {
                const auto v = numbersIn(c->text);
                if (v.size() >= 3) effects[eff->get("id")] = {v[0], v[1], v[2]};
            }
        }
    }
    list.clear();
    root.descendants("material", list);
    for (const Element* mat : list) {
        if (const Element* ie = mat->child("instance_effect")) {
            std::string url = ie->get("url");
            if (!url.empty() && url[0] == '#') url.erase(0, 1);
            const auto it = effects.find(url);
            if (it != effects.end()) materials[mat->get("id")] = it->second;
        }
    }
    std::map<std::string, const Element*> geometries, nodes;
    list.clear();
    root.descendants("geometry", list);
    for (const Element* g : list) geometries[g->get("id")] = g;
    list.clear();
    root.descendants("node", list);
    for (const Element* n : list) {
        if (n->find("id")) nodes[n->get("id")] = n;
    }
    const auto strip = [](std::string url) {
        if (!url.empty() && url[0] == '#') url.erase(0, 1);
        return url;
    };

    const auto geometry = [&](const Element& g, const Matrix& M, const std::map<std::string, std::string>& binding) {
        const Element* mesh = g.child("mesh");
        if (!mesh) return;
        std::map<std::string, std::vector<double>> sources;  // xyz triples
        for (const Element* s : mesh->all("source")) {
            const Element* fa = s->child("float_array");
            if (!fa) continue;
            int stride = 3;
            std::vector<const Element*> acc;
            s->descendants("accessor", acc);
            if (!acc.empty()) stride = std::max(1, std::atoi(acc[0]->get("stride", "3").c_str()));
            const auto v = numbersIn(fa->text);
            std::vector<double> xyz;
            for (std::size_t k = 0; k + static_cast<std::size_t>(stride) <= v.size(); k += static_cast<std::size_t>(stride)) {
                xyz.push_back(v[k]);
                xyz.push_back(stride > 1 ? v[k + 1] : 0.0);
                xyz.push_back(stride > 2 ? v[k + 2] : 0.0);
            }
            sources[s->get("id")] = std::move(xyz);
        }
        std::map<std::string, std::string> vertices;
        for (const Element* v : mesh->all("vertices")) {
            for (const Element* in : v->all("input")) {
                if (in->get("semantic") == "POSITION") vertices[v->get("id")] = strip(in->get("source"));
            }
        }
        for (const auto& prim : mesh->children) {
            const std::string kind = prim->name;
            if (kind != "triangles" && kind != "polylist" && kind != "polygons") continue;
            const auto inputs = prim->all("input");
            std::size_t stride = 1, offset = 0;
            const std::vector<double>* positions = nullptr;
            for (const Element* in : inputs) stride = std::max(stride, static_cast<std::size_t>(std::atoi(in->get("offset", "0").c_str())) + 1);
            for (const Element* in : inputs) {
                const std::string semantic = in->get("semantic");
                if (semantic == "VERTEX") {
                    const auto vit = vertices.find(strip(in->get("source")));
                    if (vit != vertices.end()) {
                        const auto sit = sources.find(vit->second);
                        if (sit != sources.end()) {
                            positions = &sit->second;
                            offset = static_cast<std::size_t>(std::atoi(in->get("offset", "0").c_str()));
                        }
                    }
                } else if (semantic == "POSITION" && !positions) {
                    const auto sit = sources.find(strip(in->get("source")));
                    if (sit != sources.end()) {
                        positions = &sit->second;
                        offset = static_cast<std::size_t>(std::atoi(in->get("offset", "0").c_str()));
                    }
                }
            }
            if (!positions) continue;
            std::vector<std::vector<long>> polygons;
            const auto indicesOf = [&](const std::string& text) {
                const auto all = numbersIn(text);
                std::vector<long> idx;
                for (std::size_t k = offset; k < all.size(); k += stride) idx.push_back(static_cast<long>(all[k]));
                return idx;
            };
            if (kind == "polygons") {
                for (const Element* p : prim->all("p")) polygons.push_back(indicesOf(p->text));
            } else {
                const Element* p = prim->child("p");
                if (!p) continue;
                const auto idx = indicesOf(p->text);
                if (kind == "triangles") {
                    for (std::size_t k = 0; k + 3 <= idx.size(); k += 3) polygons.push_back({idx[k], idx[k + 1], idx[k + 2]});
                } else {
                    const Element* vc = prim->child("vcount");
                    if (!vc) continue;
                    std::size_t k = 0;
                    for (double c : numbersIn(vc->text)) {
                        const auto n = static_cast<std::size_t>(c);
                        if (k + n > idx.size()) break;
                        polygons.emplace_back(idx.begin() + static_cast<std::ptrdiff_t>(k), idx.begin() + static_cast<std::ptrdiff_t>(k + n));
                        k += n;
                    }
                }
            }
            Part part;
            const long count = static_cast<long>(positions->size() / 3);
            for (const auto& poly : polygons) {
                for (std::size_t j = 1; j + 1 < poly.size(); ++j) {
                    const long ids[3] = {poly[0], poly[j], poly[j + 1]};
                    if (ids[0] < 0 || ids[1] < 0 || ids[2] < 0 || ids[0] >= count || ids[1] >= count || ids[2] >= count) continue;
                    for (long id : ids) {
                        double q[3];
                        M.apply(positions->data() + id * 3, q);
                        for (double x : q) part.triangles.push_back(x * scale);
                    }
                }
            }
            if (part.triangles.empty()) continue;
            std::string material = prim->get("material");
            const auto b = binding.find(material);
            if (b != binding.end()) material = b->second;
            const auto c = materials.find(material);
            if (c != materials.end()) {
                part.coloured = true;
                part.colour = c->second;
            }
            parts.push_back(std::move(part));
        }
    };

    std::function<void(const Element&, const Matrix&, int)> walk = [&](const Element& node, const Matrix& outer, int depth) {
        if (depth > 64) return;
        const Matrix M = outer * daeMatrix(node);
        for (const Element* ig : node.all("instance_geometry")) {
            std::map<std::string, std::string> binding;
            std::vector<const Element*> im;
            ig->descendants("instance_material", im);
            for (const Element* x : im) binding[x->get("symbol")] = strip(x->get("target"));
            const auto it = geometries.find(strip(ig->get("url")));
            if (it != geometries.end()) geometry(*it->second, M, binding);
        }
        for (const Element* in : node.all("instance_node")) {
            const auto it = nodes.find(strip(in->get("url")));
            if (it != nodes.end()) walk(*it->second, M, depth + 1);
        }
        for (const Element* child : node.all("node")) walk(*child, M, depth + 1);
    };
    list.clear();
    root.descendants("visual_scene", list);
    for (const Element* scene : list) {
        for (const Element* n : scene->all("node")) walk(*n, Matrix{}, 0);
    }
    if (honourUp && (up == "Y_UP" || up == "X_UP")) {
        for (Part& p : parts) {
            for (std::size_t k = 0; k < p.triangles.size(); k += 3) {
                const double x = p.triangles[k], y = p.triangles[k + 1], z = p.triangles[k + 2];
                if (up == "Y_UP") {
                    p.triangles[k + 1] = -z;
                    p.triangles[k + 2] = y;
                } else {
                    p.triangles[k] = -y;
                    p.triangles[k + 1] = x;
                }
            }
        }
    }
    return parts;
}

// ---------------------------------------------------------------------------------------------
// URDF to ctrl3CAD's robot.

Transform rpyTransform(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) {
    return Transform::translation(xyz[0], xyz[1], xyz[2]) * Transform::rotation(0, 0, 1, rpy[2]) * Transform::rotation(0, 1, 0, rpy[1]) *
           Transform::rotation(1, 0, 0, rpy[0]);
}

std::array<double, 3> triple(const std::string& text, std::array<double, 3> fallback) {
    const auto v = numbersIn(text);
    if (v.size() < 3) return fallback;
    return {v[0], v[1], v[2]};
}

Transform originOf(const Element* e) {
    if (!e) return {};
    const Element* o = e->child("origin");
    if (!o) return {};
    return rpyTransform(triple(o->get("xyz"), {0, 0, 0}), triple(o->get("rpy"), {0, 0, 0}));
}

// Roll, pitch, yaw in radians of a rotation (Rz Ry Rx).
std::array<double, 3> rpyOf(const Transform& t) {
    const auto& m = t.m;
    const double pitch = std::asin(std::clamp(-m[8], -1.0, 1.0));
    if (std::fabs(std::cos(pitch)) > 1e-9) return {std::atan2(m[9], m[10]), pitch, std::atan2(m[4], m[0])};
    return {std::atan2(-m[6], m[5]), pitch, 0.0};
}

struct Box {
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    void add(const double* p) {
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], p[k]);
            hi[k] = std::max(hi[k], p[k]);
        }
    }
    bool empty() const { return lo[0] > hi[0]; }
};

// The box of triangles scaled and rotated (the rotation part of 'R').
Box boxOf(const std::vector<Part>& parts, const std::array<double, 3>& scale, const Transform& R) {
    Box b;
    for (const Part& p : parts) {
        for (std::size_t k = 0; k + 3 <= p.triangles.size(); k += 3) {
            const double s[3] = {p.triangles[k] * scale[0], p.triangles[k + 1] * scale[1], p.triangles[k + 2] * scale[2]};
            double q[3];
            for (int i = 0; i < 3; ++i) q[i] = R.m[static_cast<std::size_t>(i * 4)] * s[0] + R.m[static_cast<std::size_t>(i * 4 + 1)] * s[1] + R.m[static_cast<std::size_t>(i * 4 + 2)] * s[2];
            b.add(q);
        }
    }
    return b;
}

double boxMismatch(const Box& a, const Box& b) {
    double e = 0.0;
    for (int k = 0; k < 3; ++k) e = std::max(e, std::fabs(std::log((a.hi[k] - a.lo[k] + 1e-4) / (b.hi[k] - b.lo[k] + 1e-4))));
    return e;
}

std::vector<Part> primitive(const Element& geometry) {
    Part p;
    const auto add = [&](const std::array<double, 3>& a, const std::array<double, 3>& b, const std::array<double, 3>& c) {
        for (const auto* v : {&a, &b, &c}) p.triangles.insert(p.triangles.end(), v->begin(), v->end());
    };
    if (const Element* box = geometry.child("box")) {
        const auto s = triple(box->get("size"), {0.1, 0.1, 0.1});
        const double x = s[0] / 2, y = s[1] / 2, z = s[2] / 2;
        const std::array<double, 3> v[8] = {{-x, -y, -z}, {x, -y, -z}, {x, y, -z}, {-x, y, -z}, {-x, -y, z}, {x, -y, z}, {x, y, z}, {-x, y, z}};
        const int f[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
        for (const auto& t : f) add(v[t[0]], v[t[1]], v[t[2]]);
    } else if (const Element* cyl = geometry.child("cylinder")) {
        double r = 0.05, l = 0.1;
        parseNumber(cyl->get("radius"), r);
        parseNumber(cyl->get("length"), l);
        const int n = 36;
        for (int i = 0; i < n; ++i) {
            const double a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
            const std::array<double, 3> b0{r * std::cos(a0), r * std::sin(a0), -l / 2}, b1{r * std::cos(a1), r * std::sin(a1), -l / 2};
            const std::array<double, 3> t0{b0[0], b0[1], l / 2}, t1{b1[0], b1[1], l / 2};
            add(b0, b1, t1);
            add(b0, t1, t0);
            add({0, 0, -l / 2}, b1, b0);
            add({0, 0, l / 2}, t0, t1);
        }
    } else if (const Element* sph = geometry.child("sphere")) {
        double r = 0.05;
        parseNumber(sph->get("radius"), r);
        const int rings = 16, segments = 24;
        const auto at = [&](int i, int j) {
            const double t = kPi * i / rings, f = 2 * kPi * j / segments;
            return std::array<double, 3>{r * std::sin(t) * std::cos(f), r * std::sin(t) * std::sin(f), r * std::cos(t)};
        };
        for (int i = 0; i < rings; ++i) {
            for (int j = 0; j < segments; ++j) {
                if (i > 0) add(at(i, j), at(i + 1, j), at(i, j + 1));
                if (i + 1 < rings) add(at(i, j + 1), at(i + 1, j), at(i + 1, j + 1));
            }
        }
    }
    std::vector<Part> out;
    if (!p.triangles.empty()) out.push_back(std::move(p));
    return out;
}

std::uint32_t argb(const std::array<double, 3>& c) {
    const auto b = [](double v) { return static_cast<std::uint32_t>(std::clamp(v, 0.0, 1.0) * 255.0 + 0.5); };
    return 0xFF000000u | (b(c[0]) << 16) | (b(c[1]) << 8) | b(c[2]);
}

// The parts as one mesh: vertices shared where they meet, a face per colour.
Mesh meshOf(const std::vector<std::pair<std::vector<double>, std::uint32_t>>& pieces) {
    Mesh mesh;
    std::unordered_map<std::uint64_t, std::uint32_t> seen;
    std::map<std::uint32_t, std::uint32_t> faceOf;
    const auto key = [](float x, float y, float z) {
        std::uint32_t a, b, c;
        std::memcpy(&a, &x, 4);
        std::memcpy(&b, &y, 4);
        std::memcpy(&c, &z, 4);
        std::uint64_t h = a;
        h = h * 0x9E3779B97F4A7C15ull ^ b;
        h = h * 0x9E3779B97F4A7C15ull ^ c;
        return h;
    };
    for (const auto& [tris, colour] : pieces) {
        auto f = faceOf.find(colour);
        if (f == faceOf.end()) {
            f = faceOf.emplace(colour, static_cast<std::uint32_t>(faceOf.size())).first;
            mesh.faceColor.push_back(colour);
        }
        for (std::size_t k = 0; k + 9 <= tris.size(); k += 9) {
            std::uint32_t idx[3];
            for (int v = 0; v < 3; ++v) {
                const float x = static_cast<float>(tris[k + v * 3]), y = static_cast<float>(tris[k + v * 3 + 1]), z = static_cast<float>(tris[k + v * 3 + 2]);
                const std::uint64_t h = key(x, y, z) ^ (static_cast<std::uint64_t>(f->second) << 1);
                auto it = seen.find(h);
                if (it == seen.end()) {
                    it = seen.emplace(h, static_cast<std::uint32_t>(mesh.positions.size() / 3)).first;
                    mesh.positions.push_back(x);
                    mesh.positions.push_back(y);
                    mesh.positions.push_back(z);
                }
                idx[v] = it->second;
            }
            if (idx[0] == idx[1] || idx[1] == idx[2] || idx[0] == idx[2]) continue;
            mesh.indices.insert(mesh.indices.end(), idx, idx + 3);
            mesh.triangleFace.push_back(f->second);
        }
    }
    return mesh;
}

std::string safeId(const std::string& text) {
    std::string out;
    for (unsigned char c : text) {
        if (std::isalnum(c)) out.push_back(static_cast<char>(std::tolower(c)));
        else if (!out.empty() && out.back() != '_') out.push_back('_');
    }
    while (!out.empty() && out.back() == '_') out.pop_back();
    return out.empty() ? "robot" : out;
}

}  // namespace

std::map<std::string, std::string> rosPackagesIn(const std::string& folder, int depth) {
    std::map<std::string, std::string> out;
    std::function<void(const fs::path&, int)> walk = [&](const fs::path& dir, int left) {
        std::error_code ec;
        const fs::path manifest = dir / "package.xml";
        if (fs::exists(manifest, ec)) {
            std::string name = utf8Of(dir.filename());
            if (auto xml = readXml(manifest, nullptr)) {
                if (const Element* n = xml->child("name")) {
                    std::string t = n->text;
                    t.erase(0, t.find_first_not_of(" \t\r\n"));
                    t.erase(t.find_last_not_of(" \t\r\n") + 1);
                    if (!t.empty()) name = t;
                }
            }
            out.emplace(name, utf8Of(dir));
        }
        if (left <= 0) return;
        for (const auto& e : fs::directory_iterator(dir, fs::directory_options::skip_permission_denied, ec)) {
            if (!e.is_directory(ec)) continue;
            const std::string n = utf8Of(e.path().filename());
            if (n.empty() || n[0] == '.' || n == "meshes" || n == "build" || n == "install" || n == "log" || n == "node_modules") continue;
            walk(e.path(), left - 1);
        }
    };
    std::error_code ec;
    walk(fs::absolute(pathOf(folder), ec), depth);
    return out;
}

namespace {

std::map<std::string, std::string> packagesAround(const fs::path& file, const UrdfOptions& options) {
    std::map<std::string, std::string> out;
    for (const std::string& f : options.packageFolders) {
        for (const auto& [k, v] : rosPackagesIn(f)) out.emplace(k, v);
    }
    // The package the file is in, and its neighbours (the workspace's src folder).
    fs::path dir = file.parent_path();
    for (int up = 0; up < 4 && !dir.empty(); ++up) {
        std::error_code ec;
        if (fs::exists(dir / "package.xml", ec)) {
            for (const auto& [k, v] : rosPackagesIn(utf8Of(dir.parent_path()), 3)) out.emplace(k, v);
            break;
        }
        if (dir == dir.parent_path()) break;
        dir = dir.parent_path();
    }
    if (out.empty()) {
        for (const auto& [k, v] : rosPackagesIn(utf8Of(file.parent_path().parent_path()), 3)) out.emplace(k, v);
    }
    return out;
}

}  // namespace

std::vector<std::pair<std::string, std::string>> xacroArguments(const std::string& path) {
    std::vector<std::pair<std::string, std::string>> out;
    auto root = readXml(pathOf(path), nullptr);
    if (!root) return out;
    for (const auto& c : root->children) {
        if (c->name == "xacro:arg") out.emplace_back(c->get("name"), c->get("default"));
    }
    return out;
}

std::optional<std::string> expandXacro(const std::string& path, const UrdfOptions& options, std::string* error) {
    std::error_code ec;
    const fs::path file = fs::absolute(pathOf(path), ec);
    Xacro xacro(packagesAround(file, options), options.args);
    auto robot = xacro.run(file, error);
    if (!robot) return std::nullopt;
    std::string out = "<?xml version=\"1.0\"?>\n";
    writeXml(*robot, out, 0);
    return out;
}

std::optional<UrdfRobot> readUrdf(const std::string& path, const UrdfOptions& options, std::string* error) {
    std::error_code ec;
    const fs::path file = fs::absolute(pathOf(path), ec);
    const auto packages = packagesAround(file, options);
    Xacro xacro(packages, options.args);
    auto urdf = xacro.run(file, error);
    if (!urdf) return std::nullopt;
    UrdfRobot result;
    result.warnings = xacro.warnings;
    result.urdf = "<?xml version=\"1.0\"?>\n";
    writeXml(*urdf, result.urdf, 0);
    if (urdf->name != "robot") {
        if (error) *error = path + ": not a URDF robot (<" + urdf->name + ">)";
        return std::nullopt;
    }
    std::map<std::string, const Element*> links;
    std::vector<std::string> linkOrder;
    std::map<std::string, std::array<double, 3>> namedColours;
    for (const auto& c : urdf->children) {
        if (c->name == "link") {
            links[c->get("name")] = c.get();
            linkOrder.push_back(c->get("name"));
        } else if (c->name == "material") {
            if (const Element* col = c->child("color")) {
                const auto v = numbersIn(col->get("rgba"));
                if (v.size() >= 3) namedColours[c->get("name")] = {v[0], v[1], v[2]};
            }
        }
    }
    std::vector<const Element*> joints = urdf->all("joint");
    std::map<std::string, const Element*> jointOfChild;
    std::map<std::string, std::vector<const Element*>> childrenOf;
    for (const Element* j : joints) {
        const Element* p = j->child("parent");
        const Element* c = j->child("child");
        if (!p || !c) continue;
        jointOfChild[c->get("link")] = j;
        childrenOf[p->get("link")].push_back(j);
    }
    std::string root;
    for (const std::string& l : linkOrder) {
        if (!jointOfChild.count(l)) {
            root = l;
            break;
        }
    }
    if (root.empty()) {
        if (error) *error = path + ": no root link";
        return std::nullopt;
    }
    // Every link's frame at zero, from the root, parents first.
    std::map<std::string, Transform> frames{{root, Transform{}}};
    std::vector<std::string> order{root};
    for (std::size_t k = 0; k < order.size(); ++k) {
        for (const Element* j : childrenOf[order[k]]) {
            const std::string c = j->child("child")->get("link");
            if (frames.count(c)) continue;
            frames[c] = frames[order[k]] * originOf(j);
            order.push_back(c);
        }
    }
    const auto movingJoint = [](const Element* j) {
        const std::string t = j->get("type");
        return t == "revolute" || t == "continuous" || t == "prismatic";
    };
    std::map<std::string, std::string> bodyOf;
    std::vector<std::string> bodies{root};
    std::vector<const Element*> moving;
    for (const std::string& l : order) {
        const auto it = jointOfChild.find(l);
        if (it == jointOfChild.end()) {
            bodyOf[l] = root;
        } else if (movingJoint(it->second)) {
            bodyOf[l] = l;
            bodies.push_back(l);
            moving.push_back(it->second);
        } else {
            bodyOf[l] = bodyOf[it->second->child("parent")->get("link")];
        }
    }
    const auto resolveFile = [&](const std::string& filename) {
        fs::path p = pathOf(xacro.resolvePackageUrl(filename));
        if (p.is_relative()) p = file.parent_path() / p;
        return p;
    };
    std::map<std::string, std::unique_ptr<Element>> daeCache;
    const auto readMeshParts = [&](const fs::path& p, bool honourUp, double unitScale) -> std::vector<Part> {
        std::string ext = utf8Of(p.extension());
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".dae") {
            const std::string key = utf8Of(p);
            auto it = daeCache.find(key);
            if (it == daeCache.end()) it = daeCache.emplace(key, readXml(p, nullptr)).first;
            if (!it->second) return {};
            return readDae(*it->second, honourUp, unitScale);
        }
        if (ext == ".stl") {
            Part part;
            part.triangles = readStlTriangles(p);
            if (unitScale > 0) {
                for (double& v : part.triangles) v *= unitScale;
            }
            if (part.triangles.empty()) return {};
            return {std::move(part)};
        }
        return {};
    };
    std::vector<std::vector<std::pair<std::vector<double>, std::uint32_t>>> pieces(bodies.size());
    const auto bodyIndex = [&](const std::string& b) {
        return static_cast<int>(std::find(bodies.begin(), bodies.end(), b) - bodies.begin());
    };
    for (const std::string& link : order) {
        const Element* el = links[link];
        if (!el) continue;
        const std::string body = bodyOf[link];
        const Transform Tb = frames[body].inverse() * frames[link];
        for (const Element* vis : el->all("visual")) {
            const Element* geo = vis->child("geometry");
            if (!geo) continue;
            std::array<double, 3> colour{0.7, 0.7, 0.7};
            if (const Element* mat = vis->child("material")) {
                if (const Element* col = mat->child("color")) {
                    const auto v = numbersIn(col->get("rgba"));
                    if (v.size() >= 3) colour = {v[0], v[1], v[2]};
                } else if (const auto it = namedColours.find(mat->get("name")); it != namedColours.end()) {
                    colour = it->second;
                }
            }
            std::vector<Part> parts;
            std::array<double, 3> scale{1, 1, 1};
            if (const Element* m = geo->child("mesh")) {
                scale = triple(m->get("scale"), {1, 1, 1});
                fs::path mp;
                try {
                    mp = resolveFile(m->get("filename"));
                } catch (const std::exception& e) {
                    result.warnings.push_back(link + ": " + e.what());
                    continue;
                }
                std::error_code ec;
                if (!fs::exists(mp, ec)) {
                    result.warnings.push_back(link + ": mesh " + m->get("filename") + " not found");
                    continue;
                }
                parts = readMeshParts(mp, true, 0.0);
                if (parts.empty()) {
                    result.warnings.push_back(link + ": " + utf8Of(mp.filename()) + " has no triangles that can be read");
                    continue;
                }
                // A file whose unit or up axis is not what the description reads it as: the reading
                // whose size matches the collision mesh best, where the file's own is plainly wrong.
                const Element* col = el->child("collision");
                const Element* cm = col && col->child("geometry") ? col->child("geometry")->child("mesh") : nullptr;
                if (cm) {
                    fs::path cp;
                    try {
                        cp = resolveFile(cm->get("filename"));
                    } catch (...) {
                    }
                    std::string cext = utf8Of(cp.extension());
                    std::transform(cext.begin(), cext.end(), cext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                    if (!cp.empty() && fs::exists(cp, ec) && cext == ".stl" && cp != mp) {
                        const std::vector<Part> collision = readMeshParts(cp, true, 0.0);
                        const Box target = boxOf(collision, triple(cm->get("scale"), {1, 1, 1}), originOf(col));
                        const Transform Rv = originOf(vis);
                        if (!target.empty()) {
                            const double own = boxMismatch(boxOf(parts, scale, Rv), target);
                            double best = own;
                            std::vector<Part> bestParts;
                            for (bool up : {true, false}) {
                                for (double us : {0.0, 1.0, 0.1, 0.01, 0.001, 0.0254}) {
                                    if (up && us == 0.0) continue;
                                    auto cand = readMeshParts(mp, up, us);
                                    if (cand.empty()) continue;
                                    const double e = boxMismatch(boxOf(cand, scale, Rv), target);
                                    if (e < best - 1e-9) {
                                        best = e;
                                        bestParts = std::move(cand);
                                    }
                                }
                            }
                            if (own > 0.12 && best < own / 2.0 && !bestParts.empty()) {
                                parts = std::move(bestParts);
                                result.warnings.push_back(link + ": " + utf8Of(mp.filename()) + " read with another unit or up axis to match its collision mesh");
                            }
                        }
                    }
                }
            } else {
                parts = primitive(*geo);
            }
            const Transform T = Tb * originOf(vis);
            const Matrix M = Matrix::of(T);
            const int b = bodyIndex(body);
            for (const Part& part : parts) {
                std::vector<double> mm;
                mm.reserve(part.triangles.size());
                for (std::size_t k = 0; k + 3 <= part.triangles.size(); k += 3) {
                    const double s[3] = {part.triangles[k] * scale[0], part.triangles[k + 1] * scale[1], part.triangles[k + 2] * scale[2]};
                    double q[3];
                    M.apply(s, q);
                    for (double x : q) mm.push_back(x * 1000.0);
                }
                // A mirroring scale turns the triangles inside out: turned back.
                if (scale[0] * scale[1] * scale[2] < 0) {
                    for (std::size_t k = 0; k + 9 <= mm.size(); k += 9) std::swap_ranges(mm.begin() + static_cast<std::ptrdiff_t>(k + 3), mm.begin() + static_cast<std::ptrdiff_t>(k + 6), mm.begin() + static_cast<std::ptrdiff_t>(k + 6));
                }
                pieces[static_cast<std::size_t>(b)].emplace_back(std::move(mm), argb(part.coloured ? part.colour : colour));
            }
        }
    }
    // The model.
    core::robot::RobotModel& model = result.model;
    const std::string robotName = urdf->get("name", utf8Of(file.stem()));
    model.id = safeId(robotName);
    model.maker = "URDF";
    model.name = robotName;
    model.source = path;
    model.notice = "Imported from a URDF description; check it against the maker's data sheet before relying on it.";
    std::size_t total = 0;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        model.links.push_back(bodies[i]);
        model.meshes.push_back("link_" + std::to_string(i) + ".stl");
        result.meshes.push_back(meshOf(pieces[i]));
        total += result.meshes.back().triangleCount();
    }
    if (options.maxTriangles > 0 && total > options.maxTriangles) {
        for (Mesh& m : result.meshes) {
            const std::size_t n = m.triangleCount();
            if (n <= 200) continue;
            const std::size_t want = std::max<std::size_t>(200, options.maxTriangles * n / total);
            if (want < n) m = simplifyMesh(m, want);
        }
    }
    std::map<std::string, int> movingIndex;
    for (std::size_t i = 0; i < moving.size(); ++i) movingIndex[moving[i]->get("name")] = static_cast<int>(i);
    for (const Element* j : moving) {
        core::robot::RobotJoint rj;
        rj.name = j->get("name");
        rj.urdf = rj.name;
        rj.revolute = j->get("type") != "prismatic";
        const std::string parentBody = bodyOf[j->child("parent")->get("link")];
        const std::string child = j->child("child")->get("link");
        rj.parent = bodyIndex(parentBody);
        rj.child = bodyIndex(child);
        const Transform T = frames[parentBody].inverse() * frames[child];
        rj.xyz = {T.m[3] * 1000.0, T.m[7] * 1000.0, T.m[11] * 1000.0};
        const auto rpy = rpyOf(T);
        rj.rpy = {rpy[0] * 180.0 / kPi, rpy[1] * 180.0 / kPi, rpy[2] * 180.0 / kPi};
        rj.axis = j->child("axis") ? triple(j->child("axis")->get("xyz"), {1, 0, 0}) : std::array<double, 3>{1, 0, 0};
        const double unit = rj.revolute ? 180.0 / kPi : 1000.0;
        const Element* lim = j->child("limit");
        if (j->get("type") == "continuous") {
            rj.low = -360.0;
            rj.high = 360.0;
        } else if (lim) {
            double lo = -kPi, hi = kPi;
            parseNumber(lim->get("lower", "0"), lo);
            parseNumber(lim->get("upper", "0"), hi);
            rj.low = lo * unit;
            rj.high = hi * unit;
            if (rj.high <= rj.low) {
                rj.low = rj.revolute ? -360.0 : -1000.0;
                rj.high = rj.revolute ? 360.0 : 1000.0;
            }
        } else {
            rj.low = rj.revolute ? -180.0 : -1000.0;
            rj.high = rj.revolute ? 180.0 : 1000.0;
        }
        if (lim) {
            double v = 0.0;
            parseNumber(lim->get("velocity", "0"), v);
            rj.speed = v * unit;
        }
        if (const Element* mimic = j->child("mimic")) {
            const auto it = movingIndex.find(mimic->get("joint"));
            if (it != movingIndex.end()) {
                rj.mimic = it->second;
                double ratio = 1.0, offset = 0.0;
                parseNumber(mimic->get("multiplier", "1"), ratio);
                parseNumber(mimic->get("offset", "0"), offset);
                const bool driverRevolute = moving[static_cast<std::size_t>(it->second)]->get("type") != "prismatic";
                const double driverUnit = driverRevolute ? 180.0 / kPi : 1000.0;
                rj.mimicRatio = ratio * unit / driverUnit;
                rj.mimicOffset = offset * unit;
            } else {
                result.warnings.push_back(rj.name + ": follows " + mimic->get("joint") + ", which does not move; left free");
            }
        }
        model.joints.push_back(rj);
    }
    // The flange: tool0 (REP 199), flange, or the end of the longest chain.
    std::string flange;
    for (const char* n : {"tool0", "flange", "ee_link", "tool_link"}) {
        if (frames.count(n)) {
            flange = n;
            break;
        }
    }
    if (flange.empty()) {
        std::map<std::string, int> depth{{root, 0}};
        int best = -1;
        for (const std::string& l : order) {
            const auto it = jointOfChild.find(l);
            if (it != jointOfChild.end()) depth[l] = depth[it->second->child("parent")->get("link")] + (movingJoint(it->second) ? 1 : 0);
            if (depth[l] > best) {
                best = depth[l];
                flange = l;
            }
        }
    }
    model.flangeLink = bodyIndex(bodyOf[flange]);
    model.flange = frames[bodyOf[flange]].inverse() * frames[flange];
    for (int k : {3, 7, 11}) model.flange.m[static_cast<std::size_t>(k)] *= 1000.0;
    if (moving.empty()) result.warnings.push_back("the description has no moving joints");
    return result;
}

bool writeRobotMeshes(const UrdfRobot& robot, const std::string& folder, std::string* error) {
    std::error_code ec;
    fs::create_directories(pathOf(folder), ec);
    for (std::size_t i = 0; i < robot.meshes.size() && i < robot.model.meshes.size(); ++i) {
        const std::string path = utf8Of(pathOf(folder) / pathOf(robot.model.meshes[i]));
        if (!writeColouredStl(robot.meshes[i], path)) {
            if (error) *error = "cannot write " + path;
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// An assembly as a ROS 2 description package.

std::string rosName(const std::string& text) {
    std::string out;
    for (unsigned char c : text) {
        if (std::isalnum(c) || c == '_') out.push_back(static_cast<char>(c));
        else if (!out.empty() && out.back() != '_') out.push_back('_');
    }
    while (!out.empty() && out.back() == '_') out.pop_back();
    if (out.empty()) out = "part";
    if (std::isdigit(static_cast<unsigned char>(out[0]))) out = "_" + out;
    return out;
}

namespace {

std::string num(double v) {
    if (std::fabs(v) < 1e-12) v = 0.0;
    char b[40];
    std::snprintf(b, sizeof b, "%.9g", v);
    return b;
}

std::string originText(const Transform& t) {
    const auto rpy = rpyOf(t);
    return "<origin xyz=\"" + num(t.m[3]) + " " + num(t.m[7]) + " " + num(t.m[11]) + "\" rpy=\"" + num(rpy[0]) + " " + num(rpy[1]) + " " + num(rpy[2]) + "\"/>";
}

// mm to m in a rigid transform.
Transform metres(Transform t) {
    for (int k : {3, 7, 11}) t.m[static_cast<std::size_t>(k)] /= 1000.0;
    return t;
}

bool writeFile(const fs::path& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary);
    out << text;
    return static_cast<bool>(out);
}

}  // namespace

RosNaming rosNaming(const core::Document& assembly, const RosExportOptions& options) {
    RosNaming out;
    std::set<std::string> used{"base_link", "world"};
    const auto unique = [&](std::string n) {
        std::string candidate = n;
        for (int k = 2; used.count(candidate); ++k) candidate = n + "_" + std::to_string(k);
        used.insert(candidate);
        return candidate;
    };
    for (const auto& c : assembly.components()) {
        const auto it = options.linkNames.find(c.id);
        out.links[c.id] = unique(rosName(it != options.linkNames.end() ? it->second : c.name));
    }
    for (const auto& j : assembly.joints()) {
        const auto it = options.jointNames.find(j.id);
        out.joints[j.id] = unique(rosName(it != options.jointNames.end() ? it->second : (j.name.empty() ? "joint_" + std::to_string(j.id) : j.name)));
    }
    return out;
}

std::optional<RosExport> writeRosPackage(const core::Document& assembly, const AssemblyResult& built, const std::string& folder,
                                         const RosExportOptions& options, std::string* error) {
    const std::string package = rosName(options.name);
    const fs::path root = pathOf(folder);
    std::error_code ec;
    for (const char* sub : {"urdf", "meshes", "launch", "rviz", "config"}) fs::create_directories(root / sub, ec);
    if (ec) {
        if (error) *error = folder + ": " + ec.message();
        return std::nullopt;
    }
    RosExport out;
    out.folder = folder;
    const auto& components = assembly.components();
    const auto& joints = assembly.joints();
    std::map<core::ComponentId, const core::Component*> byId;
    for (const auto& c : components) byId[c.id] = &c;
    const RosNaming naming = rosNaming(assembly, options);
    std::map<core::ComponentId, std::string> linkName = naming.links;
    std::map<core::JointId, std::string> jointName = naming.joints;
    // The tree: from the fixed components (or the first), each joint taking its moving component
    // under its base. A joint that would close a loop is left out (URDF has no loops).
    std::map<core::ComponentId, const core::Joint*> parentJoint;
    std::set<core::ComponentId> reached;
    std::vector<core::ComponentId> rootsList, queue;
    for (const auto& c : components) {
        bool isMoving = false;
        for (const auto& j : joints) isMoving = isMoving || j.moving == c.id;
        if (c.fixed || !isMoving) rootsList.push_back(c.id);
    }
    if (rootsList.empty() && !components.empty()) rootsList.push_back(components.front().id);
    for (auto id : rootsList) {
        reached.insert(id);
        queue.push_back(id);
    }
    std::set<core::JointId> usedJoints;
    for (std::size_t k = 0; k < queue.size(); ++k) {
        for (const auto& j : joints) {
            if (j.base != queue[k] || usedJoints.count(j.id)) continue;
            if (reached.count(j.moving)) continue;
            reached.insert(j.moving);
            parentJoint[j.moving] = &j;
            usedJoints.insert(j.id);
            queue.push_back(j.moving);
        }
    }
    for (const auto& j : joints) {
        if (!usedJoints.count(j.id)) out.warnings.push_back(j.name + ": closes a loop (or its parts are missing); URDF has no loops, left out");
    }
    for (const auto& c : components) {
        if (!reached.count(c.id)) {
            rootsList.push_back(c.id);
            reached.insert(c.id);
        }
    }
    // Each link's frame from its component's: a joint's child link stands at the joint's axis
    // point, turned as its base. L_from_C: component coordinates to link coordinates.
    std::map<core::ComponentId, Transform> linkFromComponent;
    for (auto id : rootsList) linkFromComponent[id] = Transform{};
    for (auto id : queue) {
        const auto it = parentJoint.find(id);
        if (it == parentJoint.end()) continue;
        const core::Joint& j = *it->second;
        linkFromComponent[id] = Transform::translation(-j.point[0], -j.point[1], -j.point[2]) * j.rest;
    }
    // The base: ROS's Z up from ctrl3CAD's Y up.
    const Transform zUp = Transform::rotation(1, 0, 0, kPi / 2.0);
    std::string urdf = "<?xml version=\"1.0\"?>\n<!-- Written by ctrl3CAD: an assembly with its joints. Lengths in metres, angles in radians, Z up. -->\n";
    urdf += "<robot name=\"" + escapeXml(package) + "\">\n  <link name=\"base_link\"/>\n";
    std::map<std::uint32_t, std::string> materials;
    // Meshes: each visible component's triangles out of the built assembly, in its link's frame.
    std::map<core::ComponentId, const AssemblyPart*> partOf;
    for (const auto& p : built.parts) partOf[p.component] = &p;
    for (const auto& c : components) {
        const std::string name = linkName[c.id];
        urdf += "  <link name=\"" + escapeXml(name) + "\">\n";
        const auto pit = partOf.find(c.id);
        if (pit != partOf.end() && pit->second->triangles > 0) {
            const AssemblyPart& part = *pit->second;
            const Transform toLink = linkFromComponent[c.id] * c.placement.inverse();
            Mesh mesh;
            std::map<std::uint32_t, std::size_t> colourCount;
            for (std::size_t t = part.firstTriangle; t < part.firstTriangle + part.triangles; ++t) {
                for (int v = 0; v < 3; ++v) {
                    const std::uint32_t idx = built.mesh.indices[t * 3 + static_cast<std::size_t>(v)];
                    const auto p = toLink.apply({built.mesh.positions[idx * 3], built.mesh.positions[idx * 3 + 1], built.mesh.positions[idx * 3 + 2]});
                    mesh.positions.push_back(static_cast<float>(p[0] / 1000.0));
                    mesh.positions.push_back(static_cast<float>(p[1] / 1000.0));
                    mesh.positions.push_back(static_cast<float>(p[2] / 1000.0));
                    mesh.indices.push_back(static_cast<std::uint32_t>(mesh.indices.size()));
                }
                const std::uint32_t face = t < built.mesh.triangleFace.size() ? built.mesh.triangleFace[t] : 0;
                const std::uint32_t colour = face < built.mesh.faceColor.size() ? built.mesh.faceColor[face] : 0;
                ++colourCount[colour];
            }
            const std::string meshFile = name + ".stl";
            if (!writeStl(mesh, utf8Of(root / "meshes" / pathOf(meshFile)))) {
                if (error) *error = "cannot write " + meshFile;
                return std::nullopt;
            }
            std::uint32_t colour = c.color;
            if (!colour) {
                std::size_t best = 0;
                for (const auto& [k, n] : colourCount) {
                    if (k && n > best) {
                        best = n;
                        colour = k;
                    }
                }
            }
            if (!colour) colour = 0xFFB4B9BEu;
            auto mit = materials.find(colour);
            if (mit == materials.end()) {
                char hex[16];
                std::snprintf(hex, sizeof hex, "%06X", colour & 0xFFFFFFu);
                mit = materials.emplace(colour, std::string("colour_") + hex).first;
            }
            const std::string mesh_url = "package://" + package + "/meshes/" + meshFile;
            for (const char* kind : {"visual", "collision"}) {
                urdf += std::string("    <") + kind + ">\n      <geometry><mesh filename=\"" + escapeXml(mesh_url) + "\"/></geometry>\n";
                if (std::string(kind) == "visual") urdf += "      <material name=\"" + mit->second + "\"/>\n";
                urdf += std::string("    </") + kind + ">\n";
            }
        }
        urdf += "  </link>\n";
        ++out.links;
    }
    for (const auto& [colour, name] : materials) {
        urdf += "  <material name=\"" + name + "\"><color rgba=\"" + num(((colour >> 16) & 255) / 255.0) + " " + num(((colour >> 8) & 255) / 255.0) + " " +
                num((colour & 255) / 255.0) + " 1\"/></material>\n";
    }
    // Fixed joints for the roots, from base_link.
    for (auto id : rootsList) {
        const core::Component& c = *byId[id];
        urdf += "  <joint name=\"" + escapeXml(linkName[id]) + "_fixed\" type=\"fixed\">\n    <parent link=\"base_link\"/>\n    <child link=\"" + escapeXml(linkName[id]) +
                "\"/>\n    " + originText(metres(zUp * c.placement)) + "\n  </joint>\n";
    }
    // The moving joints, parents first.
    for (auto id : queue) {
        const auto it = parentJoint.find(id);
        if (it == parentJoint.end()) continue;
        const core::Joint& j = *it->second;
        const bool revolute = j.type == core::Joint::Type::Revolute;
        const Transform origin = linkFromComponent[j.base] * Transform::translation(j.point[0], j.point[1], j.point[2]);
        double len = std::sqrt(j.direction[0] * j.direction[0] + j.direction[1] * j.direction[1] + j.direction[2] * j.direction[2]);
        if (len < 1e-12) len = 1.0;
        const double unit = revolute ? kPi / 180.0 : 0.001;
        const std::string name = jointName[j.id];
        out.jointNames.push_back(name);
        const bool unlimited = j.low <= -1e8 || j.high >= 1e8;
        std::string type = revolute ? "revolute" : "prismatic";
        double low = j.low * unit, high = j.high * unit;
        if (unlimited) {
            if (revolute) type = "continuous";
            else {
                low = -10.0;
                high = 10.0;
            }
        }
        urdf += "  <joint name=\"" + escapeXml(name) + "\" type=\"" + type + "\">\n    <parent link=\"" + escapeXml(linkName[j.base]) + "\"/>\n    <child link=\"" +
                escapeXml(linkName[j.moving]) + "\"/>\n    " + originText(metres(origin)) + "\n    <axis xyz=\"" + num(j.direction[0] / len) + " " +
                num(j.direction[1] / len) + " " + num(j.direction[2] / len) + "\"/>\n";
        urdf += "    <limit " + (type == "continuous" ? std::string() : "lower=\"" + num(low) + "\" upper=\"" + num(high) + "\" ") + "effort=\"1000\" velocity=\"" +
                (revolute ? std::string("3.14") : std::string("1.0")) + "\"/>\n";
        if (j.driver) {
            const core::Joint* driver = nullptr;
            for (const auto& d : joints) {
                if (d.id == j.driver) driver = &d;
            }
            if (driver && usedJoints.count(driver->id)) {
                const double dunit = driver->type == core::Joint::Type::Revolute ? kPi / 180.0 : 0.001;
                urdf += "    <mimic joint=\"" + escapeXml(jointName[driver->id]) + "\" multiplier=\"" + num(j.ratio * unit / dunit) + "\" offset=\"" + num(j.offset * unit) +
                        "\"/>\n";
            }
        }
        urdf += "  </joint>\n";
        ++out.joints;
    }
    urdf += "</robot>\n";
    out.urdfPath = utf8Of(root / "urdf" / pathOf(package + ".urdf"));
    if (!writeFile(pathOf(out.urdfPath), urdf)) {
        if (error) *error = "cannot write " + out.urdfPath;
        return std::nullopt;
    }
    // package.xml, CMakeLists.txt, the launch files and RViz's settings.
    writeFile(root / "package.xml", "<?xml version=\"1.0\"?>\n<package format=\"3\">\n  <name>" + package +
                                        "</name>\n  <version>0.1.0</version>\n  <description>" + escapeXml(options.name) +
                                        ": written by ctrl3CAD.</description>\n  <maintainer email=\"user@example.com\">ctrl3CAD user</maintainer>\n  <license>Proprietary</license>\n"
                                        "  <buildtool_depend>ament_cmake</buildtool_depend>\n  <exec_depend>robot_state_publisher</exec_depend>\n"
                                        "  <exec_depend>joint_state_publisher_gui</exec_depend>\n  <exec_depend>rviz2</exec_depend>\n  <exec_depend>xacro</exec_depend>\n"
                                        "  <export>\n    <build_type>ament_cmake</build_type>\n  </export>\n</package>\n");
    writeFile(root / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.8)\nproject(" + package +
                                           ")\nfind_package(ament_cmake REQUIRED)\ninstall(DIRECTORY urdf meshes launch rviz config DESTINATION share/${PROJECT_NAME})\nament_package()\n");
    writeFile(root / "launch" / "display.launch.py",
              "# RViz with sliders for the joints: ros2 launch " + package + " display.launch.py\n"
              "import os\nfrom ament_index_python.packages import get_package_share_directory\nfrom launch import LaunchDescription\n"
              "from launch.actions import DeclareLaunchArgument\nfrom launch.conditions import IfCondition, UnlessCondition\n"
              "from launch.substitutions import LaunchConfiguration\nfrom launch_ros.actions import Node\n\n\ndef generate_launch_description():\n"
              "    share = get_package_share_directory('" + package + "')\n"
              "    with open(os.path.join(share, 'urdf', '" + package + ".urdf')) as f:\n        description = f.read()\n"
              "    gui = LaunchConfiguration('gui')\n    return LaunchDescription([\n"
              "        DeclareLaunchArgument('gui', default_value='true', description='Sliders for the joints (false: ctrl3CAD or another node publishes /joint_states)'),\n"
              "        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': description}]),\n"
              "        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', condition=IfCondition(gui)),\n"
              "        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')]),\n    ])\n");
    writeFile(root / "launch" / "ctrl3d_bridge.launch.py",
              "# ctrl3CAD's live link: rosbridge on port 9090, the robot's description, RViz.\n"
              "# ros2 launch " + package + " ctrl3d_bridge.launch.py  (needs ros-<distro>-rosbridge-server)\n"
              "import os\nfrom ament_index_python.packages import get_package_share_directory\nfrom launch import LaunchDescription\n"
              "from launch_ros.actions import Node\n\n\ndef generate_launch_description():\n"
              "    share = get_package_share_directory('" + package + "')\n"
              "    with open(os.path.join(share, 'urdf', '" + package + ".urdf')) as f:\n        description = f.read()\n"
              "    return LaunchDescription([\n"
              "        Node(package='rosbridge_server', executable='rosbridge_websocket', parameters=[{'port': 9090}]),\n"
              "        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': description}]),\n"
              "        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')]),\n    ])\n");
    writeFile(root / "rviz" / "display.rviz",
              "Panels:\n  - Class: rviz_common/Displays\n    Name: Displays\nVisualization Manager:\n  Class: \"\"\n  Displays:\n"
              "    - Class: rviz_default_plugins/Grid\n      Name: Grid\n      Enabled: true\n"
              "    - Class: rviz_default_plugins/RobotModel\n      Name: RobotModel\n      Enabled: true\n      Description Topic:\n        Value: /robot_description\n"
              "    - Class: rviz_default_plugins/TF\n      Name: TF\n      Enabled: false\n"
              "  Global Options:\n    Fixed Frame: base_link\n  Views:\n    Current:\n      Class: rviz_default_plugins/Orbit\n      Distance: 3\n      Name: Current View\n");
    std::string controllers = "# The moving joints, as ROS names them (for a controller or ros2_control).\njoints:\n";
    for (const auto& n : out.jointNames) controllers += "  - " + n + "\n";
    writeFile(root / "config" / "joints.yaml", controllers);
    writeFile(root / "README.md", "# " + package + "\n\nWritten by ctrl3CAD from an assembly: its components as links (meshes in metres), its joints as URDF joints, couplings as mimic joints, Z up.\n\n"
                                  "    colcon build --packages-select " + package + "\n    source install/setup.bash\n    ros2 launch " + package +
                                  " display.launch.py\n\nWith ctrl3CAD connected (Motion > ROS, rosbridge on port 9090):\n\n    ros2 launch " + package +
                                  " ctrl3d_bridge.launch.py\n");
    return out;
}

}  // namespace ctrl3d::geom
