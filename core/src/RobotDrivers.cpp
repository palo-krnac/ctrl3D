// The robot controllers' external motion interfaces, as messages.

#include "ctrl3d/core/RobotDrivers.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

namespace ctrl3d::core::robot {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

std::string fixed(double v, int digits) {
    char b[64];
    std::snprintf(b, sizeof b, "%.*f", digits, v);
    return b;
}

// An XML attribute's value in a tag, e.g. A1="12.3".
std::optional<double> attribute(const std::string& tag, const std::string& name) {
    const std::string key = name + "=\"";
    std::size_t at = 0;
    while ((at = tag.find(key, at)) != std::string::npos) {
        if (at == 0 || tag[at - 1] == ' ' || tag[at - 1] == '\t') {
            const std::size_t start = at + key.size();
            const std::size_t end = tag.find('"', start);
            if (end == std::string::npos) return std::nullopt;
            return std::atof(tag.substr(start, end - start).c_str());
        }
        at += key.size();
    }
    return std::nullopt;
}

std::optional<std::string> element(const std::string& xml, const std::string& name) {
    const std::size_t open = xml.find("<" + name);
    if (open == std::string::npos) return std::nullopt;
    const std::size_t close = xml.find('>', open);
    if (close == std::string::npos) return std::nullopt;
    return xml.substr(open, close - open + 1);
}

// Protocol buffers: varints, fixed64 doubles, length-delimited fields.
void varint(std::string& out, std::uint64_t v) {
    while (v >= 0x80) {
        out.push_back(static_cast<char>((v & 0x7F) | 0x80));
        v >>= 7;
    }
    out.push_back(static_cast<char>(v));
}
void key(std::string& out, int field, int wire) { varint(out, static_cast<std::uint64_t>((field << 3) | wire)); }
void fieldVarint(std::string& out, int field, std::uint64_t v) {
    key(out, field, 0);
    varint(out, v);
}
void fieldBytes(std::string& out, int field, const std::string& bytes) {
    key(out, field, 2);
    varint(out, bytes.size());
    out += bytes;
}
std::string packedDoubles(const std::vector<double>& v) {
    std::string out;
    for (const double d : v) {
        std::uint64_t bits;
        std::memcpy(&bits, &d, 8);
        for (int k = 0; k < 8; ++k) out.push_back(static_cast<char>((bits >> (8 * k)) & 0xFF));
    }
    return out;
}

struct Reader {
    const std::string& s;
    std::size_t at = 0;
    bool ok = true;
    bool done() const { return at >= s.size() || !ok; }
    std::uint64_t varint() {
        std::uint64_t v = 0;
        for (int shift = 0; shift < 64; shift += 7) {
            if (at >= s.size()) {
                ok = false;
                return 0;
            }
            const auto b = static_cast<unsigned char>(s[at++]);
            v |= static_cast<std::uint64_t>(b & 0x7F) << shift;
            if (!(b & 0x80)) return v;
        }
        ok = false;
        return 0;
    }
    std::string bytes() {
        const auto n = varint();
        if (!ok || at + n > s.size()) {
            ok = false;
            return {};
        }
        std::string out = s.substr(at, n);
        at += n;
        return out;
    }
    double fixed64() {
        if (at + 8 > s.size()) {
            ok = false;
            return 0;
        }
        std::uint64_t bits = 0;
        for (int k = 0; k < 8; ++k) bits |= static_cast<std::uint64_t>(static_cast<unsigned char>(s[at + static_cast<std::size_t>(k)])) << (8 * k);
        at += 8;
        double d;
        std::memcpy(&d, &bits, 8);
        return d;
    }
    void skip(int wire) {
        if (wire == 0) varint();
        else if (wire == 1) at += 8;
        else if (wire == 2) bytes();
        else if (wire == 5) at += 4;
        else ok = false;
    }
};

// EgmJoints { repeated double joints = 1; } - packed or not.
std::vector<double> readJoints(const std::string& msg) {
    std::vector<double> out;
    Reader r{msg};
    while (!r.done()) {
        const auto k = r.varint();
        const int field = static_cast<int>(k >> 3), wire = static_cast<int>(k & 7);
        if (field == 1 && wire == 2) {
            const std::string packed = r.bytes();
            Reader p{packed};
            while (!p.done()) out.push_back(p.fixed64());
        } else if (field == 1 && wire == 1) {
            out.push_back(r.fixed64());
        } else {
            r.skip(wire);
        }
    }
    return out;
}

struct Header {
    std::uint32_t seqno = 0, tm = 0, mtype = 0;
};
Header readHeader(const std::string& msg) {
    Header h;
    Reader r{msg};
    while (!r.done()) {
        const auto k = r.varint();
        const int field = static_cast<int>(k >> 3), wire = static_cast<int>(k & 7);
        if (wire == 0 && field >= 1 && field <= 3) {
            const auto v = static_cast<std::uint32_t>(r.varint());
            (field == 1 ? h.seqno : field == 2 ? h.tm : h.mtype) = v;
        } else {
            r.skip(wire);
        }
    }
    return h;
}
std::string header(std::uint32_t seqno, std::uint32_t tm, std::uint32_t mtype) {
    std::string h;
    fieldVarint(h, 1, seqno);
    fieldVarint(h, 2, tm);
    fieldVarint(h, 3, mtype);
    return h;
}

// An EGM message with a header (field 1) and joints at fields 'outer' (2) > 1 (joints).
std::optional<EgmRobot> parseWithJoints(const std::string& bytes) {
    EgmRobot out;
    Reader r{bytes};
    bool any = false;
    while (!r.done()) {
        const auto k = r.varint();
        const int field = static_cast<int>(k >> 3), wire = static_cast<int>(k & 7);
        if (field == 1 && wire == 2) {
            const Header h = readHeader(r.bytes());
            out.seqno = h.seqno, out.tm = h.tm;
            any = true;
        } else if (field == 2 && wire == 2) {
            // feedBack / planned: joints = 1 (EgmJoints).
            const std::string inner = r.bytes();
            Reader q{inner};
            while (!q.done()) {
                const auto k2 = q.varint();
                const int f2 = static_cast<int>(k2 >> 3), w2 = static_cast<int>(k2 & 7);
                if (f2 == 1 && w2 == 2) out.joints = readJoints(q.bytes());
                else q.skip(w2);
            }
            any = true;
        } else {
            r.skip(wire);
        }
    }
    if (!r.ok || !any) return std::nullopt;
    return out;
}

// Big-endian.
void put32(std::string& out, std::uint32_t v) {
    for (int k = 3; k >= 0; --k) out.push_back(static_cast<char>((v >> (8 * k)) & 0xFF));
}
void put16(std::string& out, std::uint16_t v) {
    out.push_back(static_cast<char>(v >> 8));
    out.push_back(static_cast<char>(v & 0xFF));
}
void putFloat(std::string& out, float f) {
    std::uint32_t bits;
    std::memcpy(&bits, &f, 4);
    put32(out, bits);
}
std::uint32_t get32(const std::string& s, std::size_t at) {
    std::uint32_t v = 0;
    for (int k = 0; k < 4; ++k) v = (v << 8) | static_cast<unsigned char>(s[at + static_cast<std::size_t>(k)]);
    return v;
}
float getFloat(const std::string& s, std::size_t at) {
    const std::uint32_t bits = get32(s, at);
    float f;
    std::memcpy(&f, &bits, 4);
    return f;
}
double getDoubleBE(const std::string& s, std::size_t at) {
    std::uint64_t bits = 0;
    for (int k = 0; k < 8; ++k) bits = (bits << 8) | static_cast<unsigned char>(s[at + static_cast<std::size_t>(k)]);
    double d;
    std::memcpy(&d, &bits, 8);
    return d;
}
void putDoubleBE(std::string& out, double d) {
    std::uint64_t bits;
    std::memcpy(&bits, &d, 8);
    for (int k = 7; k >= 0; --k) out.push_back(static_cast<char>((bits >> (8 * k)) & 0xFF));
}

}  // namespace

// ---- KUKA RSI ----

std::optional<RsiState> rsiParse(const std::string& xml) {
    if (xml.find("<Rob") == std::string::npos) return std::nullopt;
    RsiState out;
    const std::size_t ipoc = xml.find("<IPOC>");
    if (ipoc == std::string::npos) return std::nullopt;
    out.ipoc = std::atoll(xml.c_str() + ipoc + 6);
    if (const auto t = element(xml, "AIPos")) {
        for (int k = 1; k <= 6; ++k) {
            if (const auto v = attribute(*t, "A" + std::to_string(k))) out.axes.push_back(*v);
        }
    }
    if (const auto t = element(xml, "RIst")) {
        for (const char* n : {"X", "Y", "Z", "A", "B", "C"}) {
            if (const auto v = attribute(*t, n)) out.cartesian.push_back(*v);
        }
    }
    return out;
}

std::string rsiReply(long long ipoc, const std::vector<double>& c, bool stop) {
    std::string out = "<Sen Type=\"ImFree\"><EStr>ctrl3CAD</EStr><AKorr";
    for (std::size_t k = 0; k < 6; ++k) out += " A" + std::to_string(k + 1) + "=\"" + fixed(k < c.size() ? c[k] : 0.0, 4) + "\"";
    out += " /><Stop>" + std::string(stop ? "1" : "0") + "</Stop><IPOC>" + std::to_string(ipoc) + "</IPOC></Sen>";
    return out;
}

std::vector<double> rsiCorrection(const std::vector<double>& actual, const std::vector<double>& target, double step) {
    std::vector<double> out(std::min(actual.size(), target.size()), 0.0);
    for (std::size_t k = 0; k < out.size(); ++k) out[k] = std::clamp(target[k] - actual[k], -step, step);
    return out;
}

// ---- ABB EGM ----

std::optional<EgmRobot> egmParseRobot(const std::string& bytes) { return parseWithJoints(bytes); }
std::optional<EgmRobot> egmParseSensor(const std::string& bytes) { return parseWithJoints(bytes); }

std::string egmSensor(std::uint32_t seqno, std::uint32_t tm, const std::vector<double>& joints) {
    // EgmSensor { header = 1; planned = 2 { joints = 1 { joints = 1 (packed) } } }, mtype CORRECTION (3).
    std::string j, planned, out;
    fieldBytes(j, 1, packedDoubles(joints));
    fieldBytes(planned, 1, j);
    fieldBytes(out, 1, header(seqno, tm, 3));
    fieldBytes(out, 2, planned);
    return out;
}

std::string egmRobot(std::uint32_t seqno, std::uint32_t tm, const std::vector<double>& joints) {
    // EgmRobot { header = 1 (mtype DATA, 2); feedBack = 2 { joints = 1 } }.
    std::string j, feedback, out;
    fieldBytes(j, 1, packedDoubles(joints));
    fieldBytes(feedback, 1, j);
    fieldBytes(out, 1, header(seqno, tm, 2));
    fieldBytes(out, 2, feedback);
    return out;
}

// ---- FANUC Stream Motion ----

std::string streamStart() {
    std::string out;
    put32(out, 0);  // start
    put32(out, 1);  // version
    return out;
}

std::string streamStop() {
    std::string out;
    put32(out, 2);  // stop
    put32(out, 1);
    return out;
}

std::string streamCommand(std::uint32_t sequence, const std::vector<double>& joints, bool last) {
    std::string out;
    put32(out, 1);  // command
    put32(out, 1);  // version
    put32(out, sequence);
    out.push_back(static_cast<char>(last ? 1 : 0));  // last data
    out.push_back(0);                                 // read IO type
    put16(out, 0);                                    // read IO index
    put16(out, 0);                                    // read IO mask
    out.push_back(1);                                 // data style: joints
    out.push_back(0);                                 // write IO type
    put16(out, 0);                                    // write IO index
    put16(out, 0);                                    // write IO mask
    put16(out, 0);                                    // write IO value
    put16(out, 0);                                    // unused
    for (std::size_t k = 0; k < 9; ++k) putFloat(out, static_cast<float>(k < joints.size() ? joints[k] : 0.0));
    return out;
}

std::optional<StreamCommand> streamParse(const std::string& b) {
    if (b.size() < 8) return std::nullopt;
    StreamCommand c;
    c.type = get32(b, 0);
    if (c.type != 1) return c;
    if (b.size() < 64) return std::nullopt;
    c.sequence = get32(b, 8);
    c.last = b[12] != 0;
    for (std::size_t k = 0; k < 9; ++k) c.joints.push_back(getFloat(b, 28 + 4 * k));
    return c;
}

std::string streamStatus(std::uint32_t sequence, std::uint8_t status, const std::vector<double>& joints) {
    std::string out;
    put32(out, 0);  // status
    put32(out, 1);
    put32(out, sequence);
    out.push_back(static_cast<char>(status));
    out.push_back(0);  // read IO type
    put16(out, 0);     // read IO index
    put16(out, 0);     // read IO mask
    put16(out, 0);     // read IO value
    put32(out, 0);     // time stamp
    for (int k = 0; k < 9; ++k) putFloat(out, 0.0f);  // cartesian
    for (std::size_t k = 0; k < 9; ++k) putFloat(out, static_cast<float>(k < joints.size() ? joints[k] : 0.0));
    for (int k = 0; k < 9; ++k) putFloat(out, 0.0f);  // motor currents
    return out;
}

std::optional<StreamStatus> streamParseStatus(const std::string& b) {
    if (b.size() < 96 || get32(b, 0) != 0) return std::nullopt;
    StreamStatus s;
    s.sequence = get32(b, 8);
    s.status = static_cast<std::uint8_t>(b[12]);
    s.time = get32(b, 20);
    for (std::size_t k = 0; k < 9; ++k) s.cartesian.push_back(getFloat(b, 24 + 4 * k));
    for (std::size_t k = 0; k < 9; ++k) s.joints.push_back(getFloat(b, 60 + 4 * k));
    return s;
}

// ---- Universal Robots ----

std::string urServoScript(const std::vector<std::vector<double>>& points, double dt, const std::string& name) {
    std::ostringstream s;
    s << "def " << name << "():\n";
    s << "  # Written by ctrl3CAD: " << points.size() << " points " << fixed(dt, 3) << " s apart, servoj. Try it slowly first.\n";
    s << "  path = [";
    for (std::size_t i = 0; i < points.size(); ++i) {
        s << (i ? ", " : "") << "[";
        for (std::size_t k = 0; k < 6; ++k) s << (k ? ", " : "") << fixed((k < points[i].size() ? points[i][k] : 0.0) * kDeg, 6);
        s << "]";
    }
    s << "]\n";
    if (!points.empty()) s << "  movej(path[0], a=0.5, v=0.3)\n";
    s << "  i = 1\n  while i < " << points.size() << ":\n    servoj(path[i], t=" << fixed(dt, 4) << ", lookahead_time=0.1, gain=300)\n    i = i + 1\n  end\n";
    s << "  stopj(2.0)\nend\n" << name << "()\n";
    return s.str();
}

std::optional<std::vector<double>> urRealtimeJoints(const std::string& p) {
    // int32 length, double time, then q_target, qd_target, qdd_target, I_target, M_target (6 doubles each), q_actual.
    constexpr std::size_t at = 4 + 8 + 5 * 48;
    if (p.size() < at + 48) return std::nullopt;
    std::vector<double> q;
    for (std::size_t k = 0; k < 6; ++k) q.push_back(getDoubleBE(p, at + 8 * k) / kDeg);
    return q;
}

std::string urRealtimePacket(const std::vector<double>& joints) {
    std::string body;
    putDoubleBE(body, 0.0);  // time
    for (int k = 0; k < 30; ++k) putDoubleBE(body, 0.0);
    for (std::size_t k = 0; k < 6; ++k) putDoubleBE(body, (k < joints.size() ? joints[k] : 0.0) * kDeg);
    for (int k = 0; k < 100; ++k) putDoubleBE(body, 0.0);  // the rest of the packet
    std::string out;
    put32(out, static_cast<std::uint32_t>(body.size() + 4));
    return out + body;
}

}  // namespace ctrl3d::core::robot
