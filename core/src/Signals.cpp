// The signal bus: the machine's signals to and from its PLC.

#include "ctrl3d/core/Signals.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <sstream>

namespace ctrl3d::core::bus {

namespace {

std::vector<std::string> split(const std::string& line, char sep) {
    std::vector<std::string> out;
    std::string cur;
    for (const char c : line) {
        if (c == sep) {
            out.push_back(cur);
            cur.clear();
        } else {
            cur += c;
        }
    }
    out.push_back(cur);
    return out;
}

std::string clean(std::string s) {
    for (char& c : s) {
        if (c == '|' || c == '\n' || c == '\r') c = ' ';
    }
    return s;
}

std::string upper(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string xmlEscape(const std::string& s) {
    std::string out;
    for (const char c : s) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default: out += c;
        }
    }
    return out;
}

std::string xmlUnescape(std::string s) {
    const std::pair<const char*, const char*> entities[] = {{"&lt;", "<"}, {"&gt;", ">"}, {"&quot;", "\""}, {"&apos;", "'"}, {"&amp;", "&"}};
    for (const auto& [from, to] : entities) {
        for (std::size_t at = 0; (at = s.find(from, at)) != std::string::npos; at += std::string(to).size()) s.replace(at, std::string(from).size(), to);
    }
    return s;
}

std::string jsonText(const std::string& s) {
    std::string out = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') out += '\\', out += c;
        else if (c == '\n') out += "\\n";
        else out += c;
    }
    return out + "\"";
}

// An IEC-style address: area (I or Q), size letter (X bit, B, W, D), byte, bit.
struct Iec {
    char area = 'I', size = 'X';
    int byte = 0, bit = 0;
};
std::optional<Iec> parseIec(const std::string& text) {
    std::string a = upper(text);
    a.erase(std::remove(a.begin(), a.end(), ' '), a.end());
    if (a.empty() || a[0] != '%') return std::nullopt;
    if (a.size() < 3) return std::nullopt;
    Iec out;
    out.area = a[1];
    if (out.area != 'I' && out.area != 'Q' && out.area != 'M') return std::nullopt;
    std::size_t at = 2;
    if (std::isalpha(static_cast<unsigned char>(a[at]))) out.size = a[at++];
    else out.size = 'X';  // S7: %I0.0
    const auto dot = a.find('.', at);
    out.byte = std::atoi(a.c_str() + at);
    if (dot != std::string::npos) out.bit = std::atoi(a.c_str() + dot + 1);
    else if (out.size == 'X') out.size = 'B';
    return out;
}
int sizeBytes(char size) { return size == 'X' ? 0 : size == 'B' ? 1 : size == 'W' ? 2 : 4; }
char sizeLetter(int bytes) { return bytes == 0 ? 'X' : bytes == 1 ? 'B' : bytes == 2 ? 'W' : 'D'; }

bool isIecTarget(const std::string& target) { return target == "s7" || target == "codesys" || target == "ctrl32"; }

std::string iecText(const std::string& target, char area, int bytes, int byte, int bit) {
    std::string out = "%";
    out += area;
    if (target == "s7") {
        if (bytes == 0) return out + std::to_string(byte) + "." + std::to_string(bit);
        return out + sizeLetter(bytes) + std::to_string(byte);
    }
    out += sizeLetter(bytes);
    if (bytes == 0) return out + std::to_string(byte) + "." + std::to_string(bit);
    return out + std::to_string(byte);
}

}  // namespace

const std::vector<std::string>& targets() {
    static const std::vector<std::string> list{"s7", "codesys", "modbus", "opcua", "ctrl32"};
    return list;
}

int typeBytes(const std::string& type) {
    const std::string t = upper(type);
    if (t == "BOOL") return 0;
    if (t == "BYTE" || t == "USINT" || t == "SINT") return 1;
    if (t == "WORD" || t == "INT" || t == "UINT") return 2;
    return 4;  // DWORD, DINT, UDINT, REAL
}

bool validType(const std::string& type) {
    static const std::set<std::string> ok{"BOOL", "BYTE", "USINT", "SINT", "WORD", "INT", "UINT", "DWORD", "DINT", "UDINT", "REAL"};
    return ok.count(upper(type)) != 0;
}

Bus merge(const Bus& kept, const std::vector<Signal>& generated) {
    Bus out;
    std::set<std::string> seen;
    for (Signal g : generated) {
        for (const auto& k : kept.list) {
            if (k.name != g.name) continue;
            g.address = k.address;
            if (!k.comment.empty()) g.comment = k.comment;
        }
        g.kept = false;
        if (seen.insert(g.name).second) out.list.push_back(g);
    }
    for (Signal k : kept.list) {
        if (seen.count(k.name)) continue;
        bool own = !k.address.empty();
        if (!own && k.comment.empty()) continue;
        k.kept = true;
        out.list.push_back(k);
        seen.insert(k.name);
    }
    return out;
}

void assignAddresses(Bus& bus, const std::string& target) {
    if (target == "opcua") {
        for (auto& s : bus.list) {
            // The nodes were called ctrl3D.<name> before the program was renamed.
            std::string& at = s.address[target];
            if (at.empty() || at == "ns=2;s=ctrl3D." + s.name) at = "ns=2;s=ctrl3CAD." + s.name;
        }
        return;
    }
    if (target == "modbus") {
        // Discrete inputs 1xxxx, coils 0xxxx, input registers 3xxxx, holding registers 4xxxx (1-based).
        std::map<int, int> next{{0, 1}, {1, 1}, {3, 1}, {4, 1}};
        std::map<int, std::set<int>> used;
        for (const auto& s : bus.list) {
            const auto a = s.address.find(target);
            if (a == s.address.end() || a->second.size() < 2) continue;
            const int table = a->second[0] - '0';
            const int n = std::atoi(a->second.c_str() + 1);
            const int regs = s.type == "BOOL" ? 1 : std::max(1, typeBytes(s.type) / 2);
            for (int r = 0; r < regs; ++r) used[table].insert(n + r);
        }
        for (auto& s : bus.list) {
            if (s.address.count(target) && !s.address[target].empty()) continue;
            const bool in = s.direction != "output";
            const bool bit = upper(s.type) == "BOOL";
            const int table = bit ? (in ? 1 : 0) : (in ? 3 : 4);
            const int regs = bit ? 1 : std::max(1, typeBytes(s.type) / 2);
            int n = next[table];
            for (;; ++n) {
                bool free = true;
                for (int r = 0; r < regs; ++r) free = free && !used[table].count(n + r);
                if (free) break;
            }
            for (int r = 0; r < regs; ++r) used[table].insert(n + r);
            next[table] = n + regs;
            char b[16];
            std::snprintf(b, sizeof b, "%d%04d", table, n);
            s.address[target] = b;
        }
        return;
    }
    if (!isIecTarget(target)) return;
    // Bytes and bits in use, per area.
    std::map<char, std::set<int>> bytesUsed;               // whole bytes taken by B/W/D
    std::map<char, std::set<std::pair<int, int>>> bitsUsed;  // single bits
    for (const auto& s : bus.list) {
        const auto a = s.address.find(target);
        if (a == s.address.end()) continue;
        const auto iec = parseIec(a->second);
        if (!iec) continue;
        if (iec->size == 'X') bitsUsed[iec->area].insert({iec->byte, iec->bit});
        else
            for (int k = 0; k < sizeBytes(iec->size); ++k) bytesUsed[iec->area].insert(iec->byte + k);
    }
    const auto byteHasBits = [&](char area, int byte) {
        const auto& bits = bitsUsed[area];
        const auto it = bits.lower_bound({byte, 0});
        return it != bits.end() && it->first == byte;
    };
    // Bits first (packed from byte 0), then words and double words after them.
    for (const bool bits : {true, false}) {
        for (auto& s : bus.list) {
            if (s.address.count(target) && !s.address[target].empty()) continue;
            const int bytes = typeBytes(s.type);
            if ((bytes == 0) != bits) continue;
            const char area = s.direction == "output" ? 'Q' : 'I';
            if (bytes == 0) {
                for (int byte = 0;; ++byte) {
                    if (bytesUsed[area].count(byte)) continue;
                    int bit = 0;
                    while (bit < 8 && bitsUsed[area].count({byte, bit})) ++bit;
                    if (bit == 8) continue;
                    bitsUsed[area].insert({byte, bit});
                    s.address[target] = iecText(target, area, 0, byte, bit);
                    break;
                }
            } else {
                const int align = bytes >= 2 ? 2 : 1;
                for (int byte = 0;; byte += align) {
                    bool free = true;
                    for (int k = 0; k < bytes && free; ++k) free = !bytesUsed[area].count(byte + k) && !byteHasBits(area, byte + k);
                    if (!free) continue;
                    for (int k = 0; k < bytes; ++k) bytesUsed[area].insert(byte + k);
                    s.address[target] = iecText(target, area, bytes, byte, 0);
                    break;
                }
            }
        }
    }
}

std::vector<std::string> check(const Bus& bus) {
    std::vector<std::string> out;
    std::set<std::string> names;
    for (const auto& s : bus.list) {
        if (s.name.empty()) out.push_back("a signal without a name");
        else if (!names.insert(s.name).second) out.push_back(s.name + ": the name twice");
        if (!validType(s.type)) out.push_back(s.name + ": no type " + s.type);
    }
    for (const auto& target : targets()) {
        if (!isIecTarget(target)) continue;
        std::map<std::string, std::string> taken;  // "I12.3" or "I12" -> signal
        for (const auto& s : bus.list) {
            const auto a = s.address.find(target);
            if (a == s.address.end() || a->second.empty()) continue;
            const auto iec = parseIec(a->second);
            if (!iec) {
                out.push_back(s.name + ": " + a->second + " is no " + target + " address");
                continue;
            }
            const int bytes = sizeBytes(iec->size);
            if (bytes != typeBytes(s.type)) out.push_back(s.name + ": " + a->second + " does not fit its type " + s.type);
            std::vector<std::string> keys;
            if (bytes == 0) {
                keys.push_back(std::string(1, iec->area) + std::to_string(iec->byte) + "." + std::to_string(iec->bit));
                keys.push_back(std::string(1, iec->area) + std::to_string(iec->byte));
            } else {
                for (int k = 0; k < bytes; ++k) keys.push_back(std::string(1, iec->area) + std::to_string(iec->byte + k));
            }
            for (const auto& key : keys) {
                const bool bitKey = key.find('.') != std::string::npos;
                // A bit clashes with a bit, and with a byte variable over its byte.
                if (const auto f = taken.find(key); f != taken.end() && f->second != s.name) {
                    if (bitKey || bytes > 0 || f->second.rfind("#byte:", 0) == 0) {
                        out.push_back(target + ": " + s.name + " and " + (f->second.rfind("#byte:", 0) == 0 ? f->second.substr(6) : f->second) + " share " + a->second);
                        break;
                    }
                }
                if (bitKey) taken[key] = s.name;
                else if (bytes > 0) taken[key] = "#byte:" + s.name;
                else if (!taken.count(key)) taken[key] = s.name;
            }
        }
    }
    return out;
}

std::string busText(const Bus& bus) {
    std::ostringstream out;
    out << "bus|1\n";
    for (const auto& s : bus.list) {
        out << "signal|" << clean(s.name) << "|" << clean(s.type) << "|" << clean(s.direction) << "|" << clean(s.source) << "|" << clean(s.comment) << "|"
            << (s.kept ? 1 : 0);
        for (const auto& [t, a] : s.address) {
            if (!a.empty()) out << "|" << clean(t) << "=" << clean(a);
        }
        out << "\n";
    }
    return out.str();
}

std::optional<Bus> busFromText(const std::string& text) {
    Bus bus;
    bool ok = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        if (f[0] == "bus") ok = true;
        if (f[0] != "signal" || f.size() < 7) continue;
        Signal s;
        s.name = f[1], s.type = f[2], s.direction = f[3], s.source = f[4], s.comment = f[5], s.kept = f[6] == "1";
        for (std::size_t i = 7; i < f.size(); ++i) {
            const auto eq = f[i].find('=');
            if (eq != std::string::npos) s.address[f[i].substr(0, eq)] = f[i].substr(eq + 1);
        }
        bus.list.push_back(s);
    }
    if (!ok) return std::nullopt;
    return bus;
}

std::string plcopenXml(const Bus& bus, const std::string& project) {
    std::ostringstream x;
    x << "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n"
      << "<project xmlns=\"http://www.plcopen.org/xml/tc6_0201\" xmlns:xhtml=\"http://www.w3.org/1999/xhtml\">\n"
      << "  <fileHeader companyName=\"\" productName=\"ctrl3CAD\" productVersion=\"1\" creationDateTime=\"2026-01-01T00:00:00\"/>\n"
      << "  <contentHeader name=\"" << xmlEscape(project) << "\">\n    <coordinateInfo><fbd><scaling x=\"1\" y=\"1\"/></fbd><ld><scaling x=\"1\" y=\"1\"/></ld><sfc><scaling x=\"1\" y=\"1\"/></sfc></coordinateInfo>\n  </contentHeader>\n"
      << "  <types><dataTypes/><pous/></types>\n"
      << "  <instances>\n    <configurations>\n      <configuration name=\"Config\">\n        <resource name=\"Resource\">\n          <globalVars name=\"" << xmlEscape(project) << "_IO\">\n";
    for (const auto& s : bus.list) {
        x << "            <variable name=\"" << xmlEscape(s.name) << "\"";
        if (const auto a = s.address.find("codesys"); a != s.address.end() && !a->second.empty()) x << " address=\"" << xmlEscape(a->second) << "\"";
        x << ">\n              <type><" << upper(s.type) << "/></type>\n";
        if (!s.comment.empty()) x << "              <documentation><xhtml:p><![CDATA[" << s.comment << "]]></xhtml:p></documentation>\n";
        x << "            </variable>\n";
    }
    x << "          </globalVars>\n        </resource>\n      </configuration>\n    </configurations>\n  </instances>\n</project>\n";
    return x.str();
}

std::optional<Bus> fromPlcopenXml(const std::string& xml, std::string* error) {
    Bus bus;
    for (std::size_t at = 0; (at = xml.find("<variable ", at)) != std::string::npos;) {
        const std::size_t end = xml.find("</variable>", at);
        const std::size_t tagEnd = xml.find('>', at);
        if (tagEnd == std::string::npos) break;
        const std::string tag = xml.substr(at, tagEnd - at);
        const std::string body = end == std::string::npos ? std::string() : xml.substr(tagEnd, end - tagEnd);
        const auto attr = [&](const std::string& name) {
            const auto p = tag.find(name + "=\"");
            if (p == std::string::npos) return std::string();
            const auto q = tag.find('"', p + name.size() + 2);
            return xmlUnescape(tag.substr(p + name.size() + 2, q - p - name.size() - 2));
        };
        Signal s;
        s.name = attr("name");
        const std::string address = attr("address");
        if (!address.empty()) s.address["codesys"] = address;
        const auto typeAt = body.find("<type>");
        if (typeAt != std::string::npos) {
            const auto open = body.find('<', typeAt + 6);
            const auto close = body.find_first_of("/ >", open + 1);
            if (open != std::string::npos && close != std::string::npos) s.type = upper(body.substr(open + 1, close - open - 1));
        }
        if (const auto iec = parseIec(address)) s.direction = iec->area == 'Q' ? "output" : "input";
        const auto cdata = body.find("<![CDATA[");
        if (cdata != std::string::npos) s.comment = body.substr(cdata + 9, body.find("]]>", cdata) - cdata - 9);
        else if (const auto p = body.find("<xhtml:p>"); p != std::string::npos) s.comment = xmlUnescape(body.substr(p + 9, body.find("</xhtml:p>", p) - p - 9));
        s.source = "PLCopen";
        if (!s.name.empty()) bus.list.push_back(s);
        at = end == std::string::npos ? tagEnd : end;
    }
    if (bus.list.empty()) {
        if (error) *error = "No variables in the PLCopen XML";
        return std::nullopt;
    }
    return bus;
}

std::vector<std::vector<std::string>> tiaRows(const Bus& bus, const std::string& table) {
    std::vector<std::vector<std::string>> rows{{"Name", "Path", "Data Type", "Logical Address", "Comment", "Hmi Visible", "Hmi Accessible", "Hmi Writeable"}};
    for (const auto& s : bus.list) {
        const auto a = s.address.find("s7");
        rows.push_back({s.name, table, upper(s.type) == "REAL" ? "Real" : s.type == "BOOL" ? "Bool" : upper(s.type) == "DINT" ? "DInt" : upper(s.type) == "INT" ? "Int" : upper(s.type) == "WORD" ? "Word" : upper(s.type) == "DWORD" ? "DWord" : upper(s.type) == "BYTE" ? "Byte" : upper(s.type) == "UINT" ? "UInt" : upper(s.type) == "UDINT" ? "UDInt" : s.type,
                        a == s.address.end() ? std::string() : a->second, s.comment, "True", "True", s.direction == "output" ? "True" : "False"});
    }
    return rows;
}

std::optional<Bus> fromTiaRows(const std::vector<std::vector<std::string>>& rows, std::string* error) {
    if (rows.empty()) {
        if (error) *error = "An empty tag table";
        return std::nullopt;
    }
    // The columns by their headings.
    std::map<std::string, std::size_t> col;
    for (std::size_t i = 0; i < rows[0].size(); ++i) col[upper(rows[0][i])] = i;
    if (!col.count("NAME") || !col.count("DATA TYPE")) {
        if (error) *error = "No Name and Data Type columns: not a TIA Portal PLC tag table";
        return std::nullopt;
    }
    Bus bus;
    for (std::size_t r = 1; r < rows.size(); ++r) {
        const auto cell = [&](const char* name) { const auto c = col.find(name); return c != col.end() && c->second < rows[r].size() ? rows[r][c->second] : std::string(); };
        Signal s;
        s.name = cell("NAME");
        if (s.name.empty()) continue;
        s.type = upper(cell("DATA TYPE"));
        const std::string address = cell("LOGICAL ADDRESS");
        if (!address.empty()) s.address["s7"] = address;
        if (const auto iec = parseIec(address)) s.direction = iec->area == 'Q' ? "output" : "input";
        s.comment = cell("COMMENT");
        s.source = "TIA Portal";
        bus.list.push_back(s);
    }
    return bus;
}

std::string ctrl32Json(const Bus& bus) {
    std::ostringstream out;
    out << "{\n  \"format\": \"ctrl32-io\",\n  \"version\": 1,\n  \"source\": \"ctrl3CAD\",\n  \"variables\": [\n";
    for (std::size_t i = 0; i < bus.list.size(); ++i) {
        const auto& s = bus.list[i];
        const auto a = s.address.find("ctrl32");
        out << "    {\"name\": " << jsonText(s.name) << ", \"type\": " << jsonText(upper(s.type)) << ", \"direction\": " << jsonText(s.direction)
            << ", \"address\": " << jsonText(a == s.address.end() ? std::string() : a->second) << ", \"comment\": " << jsonText(s.comment)
            << ", \"source\": " << jsonText(s.source) << "}" << (i + 1 < bus.list.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return out.str();
}

namespace {
// The ctrl32 variable type of an IEC type (a Modbus register or two).
std::string ctrl32Type(const std::string& iec) {
    const std::string t = upper(iec);
    if (t == "BOOL") return "bool";
    if (t == "INT" || t == "SINT") return "i16";
    if (t == "WORD" || t == "UINT" || t == "BYTE" || t == "USINT") return "u16";
    if (t == "DINT") return "i32";
    if (t == "DWORD" || t == "UDINT") return "u32";
    if (t == "LREAL") return "f64";
    return "f32";
}
std::string yamlText(const std::string& s) {
    std::string out = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + "\"";
}
}  // namespace

std::string ctrl32Project(const Bus& busIn, const Ctrl32Link& link) {
    Bus bus = busIn;
    assignAddresses(bus, "modbus");
    std::ostringstream y;
    y << "# ctrl32 project made by ctrl3CAD: the PLC of the machine's virtual commissioning.\n"
         "# Every variable below is a signal of the machine, read or written over Modbus TCP at\n"
         "# "
      << link.host << ":" << link.port << " (ctrl3CAD, Motion > Virtual Commissioning). Run it in a ctrl32 runtime\n"
         "# that reaches that address; write your machine program in place of the starter.\n"
         "project:\n  name: "
      << yamlText(link.name) << "\n  target: " << link.target << "\n\nmodbus:\n  poll_ms: " << link.pollMs << "\n\ntags:\n";
    std::vector<std::string> drives;
    for (const auto& s : bus.list) {
        const std::string tail = "_ControlWord";
        if (s.name.size() > tail.size() && s.name.compare(s.name.size() - tail.size(), tail.size(), tail) == 0)
            drives.push_back(s.name.substr(0, s.name.size() - tail.size()));
        const auto a = s.address.find("modbus");
        if (a == s.address.end() || a->second.size() < 2) continue;
        const int table = a->second[0] - '0';
        const int at = std::atoi(a->second.c_str() + 1) - 1;
        const char* fc = table == 0 ? "coil" : table == 1 ? "discrete" : table == 3 ? "input" : "holding";
        const std::string type = ctrl32Type(s.type);
        y << "  - name: " << s.name << "\n    datatype: " << type << "\n    access: " << (s.direction == "input" ? "ro" : "rw") << "\n";
        if (type == "f32" || type == "f64") y << "    deadband: 0\n";
        if (!s.comment.empty()) y << "    comment: " << yamlText(s.comment) << "\n";
        y << "    source: { modbus: { transport: tcp, ip: " << link.host << ", port: " << link.port << ", unit: " << link.unit << ", fc: " << fc
          << ", address: " << at << (table >= 3 ? ", word_order: big" : "") << " } }\n";
    }
    // The operator's variables of the starter program.
    for (const auto& d : drives) {
        y << "  - { name: " << d << "_Enable, datatype: bool, access: rw, comment: \"power the drive up (CiA 402)\" }\n"
          << "  - { name: " << d << "_Target, datatype: i32, access: rw, comment: \"target position, increments\" }\n"
          << "  - { name: " << d << "_Go, datatype: bool, access: rw, comment: \"move to the target (cleared when the drive took it)\" }\n";
    }
    // The starter program: each drive's CiA 402 state machine walked up, a new set-point on Go.
    y << "\npous:\n  - name: Commissioning\n    st: true\n    src: |\n      PROGRAM Commissioning\n";
    if (drives.empty()) y << "\n      (* the machine program: the signals are the variables of this project *)\n";
    for (const auto& d : drives) {
        const std::string sw = d + "_StatusWord", cw = d + "_ControlWord";
        y << "\n      (* " << d << ": CiA 402 power-up while " << d << "_Enable, profile position *)\n"
          << "      IF " << d << "_Enable THEN\n"
          << "          IF (" << sw << " AND 16#004F) = 16#0008 THEN\n"
          << "              " << cw << " := 128;\n"
          << "          ELSIF (" << sw << " AND 16#004F) = 16#0040 THEN\n"
          << "              " << cw << " := 6;\n"
          << "          ELSIF (" << sw << " AND 16#006F) = 16#0021 THEN\n"
          << "              " << cw << " := 7;\n"
          << "          ELSIF (" << sw << " AND 16#006F) = 16#0023 THEN\n"
          << "              " << cw << " := 15;\n"
          << "          ELSIF (" << sw << " AND 16#006F) = 16#0027 THEN\n"
          << "\n"
          << "              (* a new set-point: bit 4 until the drive acknowledges it (bit 12) *)\n"
          << "              IF " << d << "_Go AND (" << sw << " AND 16#1000) = 0 THEN\n"
          << "                  " << cw << " := 31;\n"
          << "              ELSE\n"
          << "                  " << cw << " := 15;\n"
          << "              END_IF;\n"
          << "              IF (" << sw << " AND 16#1000) <> 0 THEN\n"
          << "                  " << d << "_Go := FALSE;\n"
          << "              END_IF;\n"
          << "          END_IF;\n"
          << "      ELSE\n"
          << "          " << cw << " := 0;\n"
          << "      END_IF;\n";
        bool hasMode = false, hasTarget = false;
        for (const auto& s : bus.list) {
            hasMode = hasMode || s.name == d + "_ModesOfOperation";
            hasTarget = hasTarget || s.name == d + "_TargetPosition";
        }
        if (hasMode) y << "      " << d << "_ModesOfOperation := 1;\n";
        if (hasTarget) y << "      " << d << "_TargetPosition := " << d << "_Target;\n";
    }
    y << "      END_PROGRAM\n";
    // A web screen: the drives' controls, then every signal and its value.
    y << "\nweb_screens:\n  - name: machine\n    bg: 0x10A2\n    widgets:\n"
      << "      - { type: label, rect: [16, 10, 600, 26], text: " << yamlText(link.name + " - ctrl3CAD virtual commissioning") << ", fg: 0xFFFF, font: 1 }\n";
    int row = 0;
    for (const auto& d : drives) {
        const int yy = 46 + row * 44;
        y << "      - { type: label, rect: [16, " << yy + 4 << ", 80, 26], text: " << yamlText(d) << ", fg: 0xFFFF, font: 1 }\n"
          << "      - { type: switch, rect: [100, " << yy << ", 120, 32], tag: " << d << "_Enable, text: \"Power\" }\n"
          << "      - { type: input, rect: [236, " << yy + 2 << ", 140, 28], tag: " << d << "_Target }\n"
          << "      - { type: button, rect: [390, " << yy << ", 100, 32], tag: " << d << "_Go, text: \"Move\" }\n";
        ++row;
    }
    const int top = 56 + row * 44;
    for (std::size_t i = 0; i < bus.list.size(); ++i) {
        const int col = static_cast<int>(i % 2), line = static_cast<int>(i / 2);
        const int x = 16 + col * 390, yy = top + line * 30;
        y << "      - { type: label, rect: [" << x << ", " << yy << ", 220, 24], text: " << yamlText(bus.list[i].name) << ", fg: 0xC618, font: 1 }\n"
          << "      - { type: value, rect: [" << x + 226 << ", " << yy << ", 150, 24], tag: " << bus.list[i].name << ", fg: 0x07E0, font: 1 }\n";
    }
    return y.str();
}

std::string plan32Json(const Bus& bus) {
    std::ostringstream out;
    out << "{\n  \"format\": \"plan32-signals\",\n  \"version\": 1,\n  \"signals\": [\n";
    for (std::size_t i = 0; i < bus.list.size(); ++i) {
        const auto& s = bus.list[i];
        out << "    {\"name\": " << jsonText(s.name) << ", \"type\": " << jsonText(upper(s.type)) << ", \"direction\": " << jsonText(s.direction)
            << ", \"device\": " << jsonText(s.source) << ", \"comment\": " << jsonText(s.comment) << ", \"addresses\": {";
        bool first = true;
        for (const auto& [t, a] : s.address) {
            if (a.empty()) continue;
            out << (first ? "" : ", ") << jsonText(t) << ": " << jsonText(a);
            first = false;
        }
        out << "}}" << (i + 1 < bus.list.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return out.str();
}

std::string busCsv(const Bus& bus) {
    std::ostringstream out;
    out << "name;type;direction;source;comment";
    for (const auto& t : targets()) out << ";" << t;
    out << "\n";
    for (const auto& s : bus.list) {
        out << s.name << ";" << s.type << ";" << s.direction << ";" << s.source << ";" << s.comment;
        for (const auto& t : targets()) {
            const auto a = s.address.find(t);
            out << ";" << (a == s.address.end() ? std::string() : a->second);
        }
        out << "\n";
    }
    return out.str();
}

std::optional<Bus> fromCsv(const std::string& text, std::string* error) {
    std::istringstream in(text);
    std::string head;
    if (!std::getline(in, head)) {
        if (error) *error = "An empty file";
        return std::nullopt;
    }
    if (!head.empty() && head.back() == '\r') head.pop_back();
    const char sep = head.find(';') != std::string::npos ? ';' : ',';
    const auto cols = split(head, sep);
    std::map<std::string, std::size_t> col;
    for (std::size_t i = 0; i < cols.size(); ++i) col[cols[i]] = i;
    if (!col.count("name")) {
        if (error) *error = "No 'name' column";
        return std::nullopt;
    }
    Bus bus;
    for (std::string line; std::getline(in, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const auto f = split(line, sep);
        const auto cell = [&](const std::string& c) { const auto k = col.find(c); return k != col.end() && k->second < f.size() ? f[k->second] : std::string(); };
        Signal s;
        s.name = cell("name");
        if (s.name.empty()) continue;
        s.type = cell("type").empty() ? "BOOL" : upper(cell("type"));
        s.direction = cell("direction") == "output" ? "output" : "input";
        s.source = cell("source");
        s.comment = cell("comment");
        for (const auto& t : targets()) {
            if (!cell(t).empty()) s.address[t] = cell(t);
        }
        bus.list.push_back(s);
    }
    return bus;
}

}  // namespace ctrl3d::core::bus
