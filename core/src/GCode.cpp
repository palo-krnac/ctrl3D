// G-code: the reader and the planner.

#include "ctrl3d/core/GCode.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <sstream>

namespace ctrl3d::core::gcode {

namespace {
constexpr double kPi = 3.14159265358979323846;
const char* const kNames[kAxes] = {"X", "Y", "Z", "A", "B", "C", "E"};
bool linearAxis(int a) { return a < 3 || a == 6; }

std::string at(int line, const std::string& what) { return "line " + std::to_string(line) + ": " + what; }
std::string num(double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%.4g", v);
    return b;
}

// One word of a block: its letter and its number.
struct Word {
    char letter;
    double value;
    std::string text;  // as written, for G and M codes with a decimal part (G90.1, G92.1)
};

// The plane's two axes and its normal.
void planeAxes(int plane, int& a, int& b, int& n) {
    if (plane == 18) a = 2, b = 0, n = 1;
    else if (plane == 19) a = 1, b = 2, n = 0;
    else a = 0, b = 1, n = 2;
}
}  // namespace

const char* axisName(int axis) { return axis >= 0 && axis < kAxes ? kNames[axis] : "?"; }
int axisIndex(char letter) {
    switch (std::toupper(static_cast<unsigned char>(letter))) {
        case 'X': return 0;
        case 'Y': return 1;
        case 'Z': return 2;
        case 'A': return 3;
        case 'B': return 4;
        case 'C': return 5;
        case 'E': return 6;
        default: return -1;
    }
}
const char* dialectName(Dialect d) { return d == Dialect::Fanuc ? "fanuc" : d == Dialect::Marlin ? "marlin" : "linuxcnc"; }
std::optional<Dialect> dialectFrom(const std::string& name) {
    std::string n;
    for (const char c : name) n += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (n == "linuxcnc" || n == "iso" || n == "rs274" || n == "rs-274" || n.empty()) return Dialect::LinuxCNC;
    if (n == "fanuc") return Dialect::Fanuc;
    if (n == "marlin" || n == "reprap" || n == "3d") return Dialect::Marlin;
    return std::nullopt;
}

Program parse(const std::string& text, Dialect dialect) {
    Program p;
    p.dialect = dialect;
    {
        std::istringstream in(text);
        std::string l;
        while (std::getline(in, l)) {
            if (!l.empty() && l.back() == '\r') l.pop_back();
            p.lines.push_back(l);
        }
    }
    const bool marlin = dialect == Dialect::Marlin;
    // The modal state.
    int motion = marlin ? 1 : 0;
    int plane = 17;
    double unit = 1.0;  // mm per program unit
    bool absolute = true, arcAbsolute = false, extruderAbsolute = true;
    int workIndex = 0;
    std::array<Point, 6> work{};
    Point g92{};
    Point pos{};  // machine coordinates
    double feed = 0.0;  // mm/s
    double spindleSpeed = 0.0, spindle = 0.0;
    int tool = 0, nextTool = 0;
    bool coolant = false, ended = false;
    std::set<std::string> warned;
    const auto warnOnce = [&](const std::string& code, const std::string& message) {
        if (warned.insert(code).second) p.warnings.push_back(message);
    };
    const auto addMove = [&](Move m) {
        m.tool = tool;
        m.spindle = spindle;
        m.coolant = coolant;
        for (int a = 0; a < kAxes; ++a) {
            for (const double v : {m.from[a], m.to[a]}) {
                if (!p.hasBounds) p.low[a] = p.high[a] = v;
                p.low[a] = std::min(p.low[a], v);
                p.high[a] = std::max(p.high[a], v);
            }
        }
        p.hasBounds = true;
        p.moves.push_back(m);
    };

    for (std::size_t li = 0; li < p.lines.size() && !ended; ++li) {
        const int lineNo = static_cast<int>(li) + 1;
        std::string s = p.lines[li];
        // Comments: ( ... ) and ; to the end; a checksum (*nn); a block delete '/' skips the block.
        std::string clean;
        int depth = 0;
        for (std::size_t k = 0; k < s.size(); ++k) {
            const char c = s[k];
            if (c == '(') ++depth;
            else if (c == ')' && depth > 0) --depth;
            else if (depth == 0 && c == ';') break;
            else if (depth == 0 && c == '*' && marlin) break;
            else if (depth == 0) clean += c;
        }
        std::size_t first = clean.find_first_not_of(" \t");
        if (first == std::string::npos) continue;
        if (clean[first] == '%') continue;
        if (clean[first] == '/') continue;
        // The words.
        std::vector<Word> words;
        bool bad = false;
        for (std::size_t k = first; k < clean.size();) {
            const char c = static_cast<char>(std::toupper(static_cast<unsigned char>(clean[k])));
            if (c == ' ' || c == '\t') {
                ++k;
                continue;
            }
            if (c == '#' || c == '[' || c == '<' || (c == 'O' && k + 1 < clean.size() && clean[k + 1] == '<')) {
                p.problems.push_back(at(lineNo, "parameters and expressions (#, [...]) are not carried"));
                bad = true;
                break;
            }
            if (!std::isalpha(static_cast<unsigned char>(c))) {
                p.problems.push_back(at(lineNo, std::string("'") + clean[k] + "' is not a word"));
                bad = true;
                break;
            }
            ++k;
            while (k < clean.size() && (clean[k] == ' ' || clean[k] == '\t')) ++k;
            if (k < clean.size() && (clean[k] == '#' || clean[k] == '[')) {
                p.problems.push_back(at(lineNo, "parameters and expressions (#, [...]) are not carried"));
                bad = true;
                break;
            }
            std::size_t start = k;
            if (k < clean.size() && (clean[k] == '+' || clean[k] == '-')) ++k;
            while (k < clean.size() && (std::isdigit(static_cast<unsigned char>(clean[k])) || clean[k] == '.')) ++k;
            const std::string number = clean.substr(start, k - start);
            if (number.empty() || number == "+" || number == "-") {
                if (c == 'O' || c == 'N') continue;
                if (marlin && axisIndex(c) >= 0 && c != 'E') {  // "G28 X Y": the axes named without a value
                    words.push_back({c, std::nan(""), ""});
                    continue;
                }
                p.problems.push_back(at(lineNo, std::string(1, c) + " has no value"));
                bad = true;
                break;
            }
            words.push_back({c, std::atof(number.c_str()), number});
        }
        if (bad) continue;
        // Sorted out: G and M codes, the other words.
        std::vector<std::string> gs, ms;
        std::map<char, double> w;
        for (const auto& word : words) {
            if (word.letter == 'N' || word.letter == 'O') continue;
            if (word.letter == 'G') {
                std::string code = word.text;
                while (code.size() > 1 && code[0] == '0' && code[1] != '.') code.erase(0, 1);
                gs.push_back(code);
            } else if (word.letter == 'M') {
                ms.push_back(std::to_string(static_cast<int>(word.value)));
            } else {
                if (w.count(word.letter) && word.letter != 'M') {
                    p.problems.push_back(at(lineNo, std::string(1, word.letter) + " twice"));
                    bad = true;
                }
                w[word.letter] = word.value;
            }
        }
        if (bad) continue;
        const auto has = [&](char c) { return w.count(c) > 0; };
        // The modal groups: one code each per block.
        std::map<int, std::string> groups;
        const auto groupOf = [](const std::string& g) {
            if (g == "0" || g == "1" || g == "2" || g == "3" || g == "80") return 1;
            if (g == "17" || g == "18" || g == "19") return 2;
            if (g == "90" || g == "91") return 3;
            if (g == "90.1" || g == "91.1") return 4;
            if (g == "20" || g == "21") return 6;
            if (g == "54" || g == "55" || g == "56" || g == "57" || g == "58" || g == "59") return 12;
            if (g == "4" || g == "10" || g == "28" || g == "53" || g == "92" || g == "92.1") return 0;
            if (g == "93" || g == "94") return 5;
            return -1;
        };
        int nonModal = 0;  // codes of group 0 (one per block too)
        bool machineCoords = false;
        int motionHere = -1;
        for (const auto& g : gs) {
            const int group = groupOf(g);
            if (group < 0) {
                warnOnce("G" + g, at(lineNo, "G" + g + " is not carried (read past)"));
                continue;
            }
            if (group == 0) {
                if (g == "53") {
                    machineCoords = true;
                    continue;
                }
                if (++nonModal > 1) {
                    p.problems.push_back(at(lineNo, "two codes of one group (G" + groups[0] + ", G" + g + ")"));
                    bad = true;
                }
                groups[0] = g;
                continue;
            }
            if (groups.count(group)) {
                p.problems.push_back(at(lineNo, "two codes of one group (G" + groups[group] + ", G" + g + ")"));
                bad = true;
            }
            groups[group] = g;
        }
        if (bad) continue;
        // The block's settings first (the order a controller takes them in).
        if (groups.count(6)) unit = groups[6] == "20" ? 25.4 : 1.0;
        if (groups.count(2)) plane = std::atoi(groups[2].c_str());
        if (groups.count(3)) absolute = groups[3] == "90";
        if (groups.count(4)) arcAbsolute = groups[4] == "90.1";
        if (groups.count(12)) workIndex = std::atoi(groups[12].c_str()) - 54;
        if (groups.count(5) && groups[5] == "93") p.problems.push_back(at(lineNo, "inverse-time feed (G93) is not carried"));
        if (groups.count(1)) motionHere = groups[1] == "80" ? -2 : std::atoi(groups[1].c_str());
        if (has('F')) feed = w['F'] * (linearAxis(0) ? unit : 1.0) / 60.0;
        if (has('S')) spindleSpeed = w['S'];
        if (has('T')) nextTool = static_cast<int>(w['T']);
        for (const auto& m : ms) {
            const int code = std::atoi(m.c_str());
            if (code == 3) spindle = spindleSpeed;
            else if (code == 4) spindle = -spindleSpeed;
            else if (code == 5) spindle = 0.0;
            else if (code == 6) tool = nextTool;
            else if (code == 7 || code == 8) coolant = true;
            else if (code == 9) coolant = false;
            else if (code == 2 || code == 30) ended = true;
            else if (code == 0 || code == 1 || code == 60) {
            } else if (marlin && code == 82) extruderAbsolute = true;
            else if (marlin && code == 83) extruderAbsolute = false;
            else if (marlin && (code == 104 || code == 109 || code == 140 || code == 190 || code == 106 || code == 107 || code == 84 || code == 17 ||
                                code == 18 || code == 117 || code == 73 || code == 220 || code == 221 || code == 201 || code == 203 || code == 204 ||
                                code == 205 || code == 900 || code == 486 || code == 141 || code == 191 || code == 155 || code == 105)) {
                // temperatures, fans, motors and settings: nothing that moves
            } else {
                warnOnce("M" + m, at(lineNo, "M" + m + " is not carried (read past)"));
            }
        }
        if (has('T') && marlin) tool = nextTool;
        // Where the block's axis words take the machine.
        const auto target = [&](bool forceMachine) {
            Point t = pos;
            for (int a = 0; a < kAxes; ++a) {
                const char letter = kNames[a][0];
                if (!has(letter) || std::isnan(w[letter])) continue;
                double v = w[letter] * (linearAxis(a) ? unit : 1.0);
                const bool abs = a == 6 && marlin ? extruderAbsolute && absolute : absolute;
                if (forceMachine) t[a] = v;
                else if (abs) t[a] = v + work[workIndex][a] + g92[a];
                else t[a] = pos[a] + v;
            }
            return t;
        };
        // The non-modal codes.
        if (groups.count(0)) {
            const std::string g = groups[0];
            if (g == "4") {
                Move m;
                m.kind = Move::Kind::Dwell;
                m.from = m.to = pos;
                m.line = lineNo;
                if (dialect == Dialect::LinuxCNC) m.seconds = has('P') ? w['P'] : 0.0;
                else if (dialect == Dialect::Fanuc) m.seconds = has('X') ? w['X'] : has('P') ? w['P'] / 1000.0 : 0.0;
                else m.seconds = has('S') ? w['S'] : has('P') ? w['P'] / 1000.0 : 0.0;
                if (m.seconds < 0) p.problems.push_back(at(lineNo, "a dwell cannot be negative"));
                else addMove(m);
                continue;
            }
            if (g == "10") {
                if (!has('L') || static_cast<int>(w['L']) != 2) {
                    warnOnce("G10", at(lineNo, "G10 is carried only as L2 (a work offset)"));
                    continue;
                }
                int n = has('P') ? static_cast<int>(w['P']) : 0;
                n = n == 0 ? workIndex : n - 1;
                if (n < 0 || n > 5) {
                    p.problems.push_back(at(lineNo, "G10 L2 P" + num(w['P']) + ": no such work offset (1..6)"));
                    continue;
                }
                for (int a = 0; a < kAxes; ++a) {
                    const char letter = kNames[a][0];
                    if (has(letter)) work[n][a] = w[letter] * (linearAxis(a) ? unit : 1.0);
                }
                continue;
            }
            if (g == "92") {
                bool any = false;
                for (int a = 0; a < kAxes; ++a) {
                    const char letter = kNames[a][0];
                    if (!has(letter)) continue;
                    any = true;
                    g92[a] = pos[a] - work[workIndex][a] - w[letter] * (linearAxis(a) ? unit : 1.0);
                }
                if (!any && marlin) g92 = Point{};
                continue;
            }
            if (g == "92.1") {
                g92 = Point{};
                continue;
            }
            if (g == "28") {
                // Home: Marlin the axes named (none: X Y Z) straight to 0; LinuxCNC / Fanuc through the
                // point named to the home of the axes named (none: every axis).
                bool named = false;
                for (int a = 0; a < kAxes; ++a) named = named || has(kNames[a][0]);
                Point via = pos;
                if (!marlin && named) via = target(false);
                Point home = via;
                for (int a = 0; a < kAxes; ++a) {
                    const bool take = marlin ? (named ? has(kNames[a][0]) : a < 3) : (named ? has(kNames[a][0]) : a < 6);
                    if (take) home[a] = 0.0;
                }
                for (const Point& to : {via, home}) {
                    if (to == pos) continue;
                    Move m;
                    m.kind = Move::Kind::Rapid;
                    m.from = pos;
                    m.to = to;
                    m.line = lineNo;
                    addMove(m);
                    pos = to;
                }
                continue;
            }
        }
        if (motionHere == -2) {
            motion = -1;
            continue;
        }
        if (motionHere >= 0) motion = motionHere;
        bool axisWords = false;
        for (int a = 0; a < kAxes; ++a) axisWords = axisWords || has(kNames[a][0]);
        if (!axisWords && !(motion == 2 || motion == 3) ) continue;
        if (!axisWords && (motion == 2 || motion == 3) && !(has('I') || has('J') || has('K') || has('R'))) continue;
        if (motion < 0) {
            p.problems.push_back(at(lineNo, "axis words without a motion (G80 is in force)"));
            continue;
        }
        const Point to = target(machineCoords);
        if (machineCoords && motion > 1) p.problems.push_back(at(lineNo, "G53 is for G0 and G1 only"));
        Move m;
        m.from = pos;
        m.to = to;
        m.line = lineNo;
        m.plane = plane;
        if (motion == 0 && !marlin) {
            m.kind = Move::Kind::Rapid;
        } else {
            m.kind = motion == 2 ? Move::Kind::ArcCW : motion == 3 ? Move::Kind::ArcCCW : Move::Kind::Feed;
            if (feed <= 0) {
                p.problems.push_back(at(lineNo, "a feed move without a feed (F)"));
                pos = to;
                continue;
            }
            m.feed = feed;
        }
        if (motion == 2 || motion == 3) {
            int a0, a1, n;
            planeAxes(plane, a0, a1, n);
            const char letters[3] = {'I', 'J', 'K'};
            const double sx = m.from[a0], sy = m.from[a1], ex = m.to[a0], ey = m.to[a1];
            double cx, cy;
            if (has('R')) {
                const double r = w['R'] * unit;
                const double dx = ex - sx, dy = ey - sy, d = std::hypot(dx, dy);
                if (d < 1e-9) {
                    p.problems.push_back(at(lineNo, "an arc by R cannot be a full circle"));
                    pos = to;
                    continue;
                }
                if (d > 2 * std::fabs(r) + 1e-6) {
                    p.problems.push_back(at(lineNo, "the arc's radius " + num(std::fabs(r)) + " is too small for its ends " + num(d) + " apart"));
                    pos = to;
                    continue;
                }
                const double h = std::sqrt(std::max(0.0, r * r - d * d / 4.0));
                // The centre left of the chord for a CCW minor arc (R > 0); mirrored for CW or R < 0.
                double side = (motion == 3) ? 1.0 : -1.0;
                if (r < 0) side = -side;
                cx = sx + dx / 2 - side * h * dy / d;
                cy = sy + dy / 2 + side * h * dx / d;
            } else {
                const double i = has(letters[a0]) ? w[letters[a0]] * unit : 0.0;
                const double j = has(letters[a1]) ? w[letters[a1]] * unit : 0.0;
                if (!has(letters[a0]) && !has(letters[a1])) {
                    p.problems.push_back(at(lineNo, "an arc without its centre (I J K) or radius (R)"));
                    pos = to;
                    continue;
                }
                if (arcAbsolute) {
                    cx = i + work[workIndex][a0] + g92[a0];
                    cy = j + work[workIndex][a1] + g92[a1];
                } else {
                    cx = sx + i;
                    cy = sy + j;
                }
                const double r0 = std::hypot(sx - cx, sy - cy), r1 = std::hypot(ex - cx, ey - cy);
                if (std::fabs(r0 - r1) > std::max(0.005, 0.001 * r0)) {
                    p.problems.push_back(at(lineNo, "the arc's end is not on its circle (radius " + num(r0) + " at the start, " + num(r1) + " at the end)"));
                    pos = to;
                    continue;
                }
            }
            m.center = {cx, cy};
            m.turns = has('P') ? std::max(0, static_cast<int>(w['P']) - 1) : 0;
        }
        addMove(m);
        pos = to;
    }
    return p;
}

// ------------------------------------------------------------------------------------------ plan

namespace {
struct Seg {
    Point from{}, to{};
    Point u{};          // per mm of path
    double length = 0;  // mm (or degrees for rotary-only moves)
    double vmax = 0, amax = 0;
    double v0 = 0, v1 = 0;
    double dwell = -1;  // a dwell segment: its seconds
    bool rapid = false;
    int line = 0;
};
}  // namespace

Run plan(const Program& program, const Machine& machine, double dt) {
    Run run;
    dt = std::max(dt, 1e-4);
    // 1. The moves as straight segments (arcs to chords within the tolerance).
    std::vector<Seg> segs;
    const auto pushLine = [&](const Point& a, const Point& b, double feed, bool rapid, int line, double radius = 0.0, int plane = 17) {
        Seg s;
        s.from = a;
        s.to = b;
        s.rapid = rapid;
        s.line = line;
        Point d{};
        double xyz = 0, rest = 0;
        for (int k = 0; k < kAxes; ++k) {
            d[k] = b[k] - a[k];
            (k < 3 ? xyz : rest) += d[k] * d[k];
        }
        s.length = xyz > 1e-18 ? std::sqrt(xyz) : std::sqrt(rest);
        if (s.length < 1e-9) return;
        double vmax = rapid ? (machine.rapid > 0 ? machine.rapid : 1e12) : feed;
        double amax = 1e12;
        for (int k = 0; k < kAxes; ++k) {
            s.u[k] = d[k] / s.length;
            const double c = std::fabs(s.u[k]);
            if (c < 1e-12) continue;
            run.used[k] = true;
            const Axis& ax = machine.axes[k];
            vmax = std::min(vmax, ax.speed / c);
            amax = std::min(amax, ax.accel / c);
        }
        // On an arc the axes turn the path: its speed no more than the acceleration lets go round.
        // Half the acceleration for speeding up along it, the rest (its square's complement) for
        // turning: the two at right angles add up to the limit.
        // The plane's weaker axis decides, whatever way the chord points: the speed stays even round
        // the arc instead of swelling where both axes share the turn.
        if (radius > 0) {
            int p0, p1, pn;
            planeAxes(plane, p0, p1, pn);
            const double weakest = std::min(machine.axes[p0].accel, machine.axes[p1].accel);
            amax = std::min(amax, weakest);
            vmax = std::min(vmax, std::sqrt(0.866 * weakest * radius));
            amax *= 0.5;
        }
        s.vmax = std::max(vmax, 1e-6);
        s.amax = std::max(amax, 1e-6);
        segs.push_back(s);
    };
    for (const Move& m : program.moves) {
        if (m.kind == Move::Kind::Dwell) {
            Seg s;
            s.from = s.to = m.from;
            s.dwell = m.seconds;
            s.line = m.line;
            segs.push_back(s);
            continue;
        }
        if (m.kind == Move::Kind::Rapid || m.kind == Move::Kind::Feed) {
            pushLine(m.from, m.to, m.feed, m.kind == Move::Kind::Rapid, m.line);
            continue;
        }
        int a0, a1, n;
        planeAxes(m.plane, a0, a1, n);
        const double cx = m.center[0], cy = m.center[1];
        const double r = std::hypot(m.from[a0] - cx, m.from[a1] - cy);
        double t0 = std::atan2(m.from[a1] - cy, m.from[a0] - cx), t1 = std::atan2(m.to[a1] - cy, m.to[a0] - cx);
        const bool ccw = m.kind == Move::Kind::ArcCCW;
        double sweep = ccw ? t1 - t0 : t0 - t1;
        while (sweep <= 1e-9) sweep += 2 * kPi;
        sweep += 2 * kPi * m.turns;
        const double tol = std::min(machine.arcTolerance, r * 0.5);
        const double step = r > 1e-9 ? 2.0 * std::acos(std::max(-1.0, 1.0 - tol / r)) : kPi;
        const int pieces = std::max(1, static_cast<int>(std::ceil(sweep / std::max(step, 1e-4))));
        Point prev = m.from;
        for (int i = 1; i <= pieces; ++i) {
            const double f = static_cast<double>(i) / pieces;
            Point q;
            for (int k = 0; k < kAxes; ++k) q[k] = m.from[k] + (m.to[k] - m.from[k]) * f;  // the helix and the other axes
            const double ang = t0 + (ccw ? 1 : -1) * sweep * f;
            q[a0] = i == pieces ? m.to[a0] : cx + r * std::cos(ang);
            q[a1] = i == pieces ? m.to[a1] : cy + r * std::sin(ang);
            pushLine(prev, q, m.feed, false, m.line, r, m.plane);
            prev = q;
        }
    }
    // 2. The speed at each junction: what keeps the corner within its tolerance.
    for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
        Seg &a = segs[i], &b = segs[i + 1];
        if (a.dwell >= 0 || b.dwell >= 0) continue;
        double cosT = 0;
        for (int k = 0; k < kAxes; ++k) cosT -= a.u[k] * b.u[k];
        double v;
        if (cosT > 0.999999) v = 0.0;
        else if (cosT < -0.999999) v = std::min(a.vmax, b.vmax);
        else {
            const double sinHalf = std::sqrt(0.5 * (1.0 - cosT));
            const double acc = std::min(a.amax, b.amax);
            v = std::sqrt(acc * machine.cornerTolerance * sinHalf / (1.0 - sinHalf));
            v = std::min({v, a.vmax, b.vmax});
        }
        a.v1 = b.v0 = v;
    }
    // 3. Looked ahead: back from every stop, forward from every start.
    for (std::size_t i = segs.size(); i-- > 0;) {
        Seg& s = segs[i];
        if (s.dwell >= 0) continue;
        s.v0 = std::min(s.v0, std::sqrt(s.v1 * s.v1 + 2 * s.amax * s.length));
        if (i > 0 && segs[i - 1].dwell < 0) segs[i - 1].v1 = std::min(segs[i - 1].v1, s.v0);
    }
    for (std::size_t i = 0; i < segs.size(); ++i) {
        Seg& s = segs[i];
        if (s.dwell >= 0) continue;
        s.v1 = std::min(s.v1, std::sqrt(s.v0 * s.v0 + 2 * s.amax * s.length));
        if (i + 1 < segs.size() && segs[i + 1].dwell < 0) segs[i + 1].v0 = std::min(segs[i + 1].v0, s.v1);
    }
    // 4. The axes on a fine clock: each segment's trapezoid.
    double total = 0;
    struct Timing {
        double t1, t2, t3, vc, total;
    };
    std::vector<Timing> times(segs.size());
    for (std::size_t i = 0; i < segs.size(); ++i) {
        const Seg& s = segs[i];
        if (s.dwell >= 0) {
            times[i] = {0, s.dwell, 0, 0, s.dwell};
            total += s.dwell;
            run.dwellTime += s.dwell;
            continue;
        }
        const double a = s.amax;
        double vc = std::min(s.vmax, std::sqrt((2 * a * s.length + s.v0 * s.v0 + s.v1 * s.v1) / 2.0));
        vc = std::max({vc, s.v0, s.v1, 1e-9});
        const double t1 = (vc - s.v0) / a, t3 = (vc - s.v1) / a;
        const double s1 = (s.v0 + vc) / 2 * t1, s3 = (s.v1 + vc) / 2 * t3;
        const double t2 = std::max(0.0, (s.length - s1 - s3) / vc);
        times[i] = {t1, t2, t3, vc, t1 + t2 + t3};
        total += t1 + t2 + t3;
        (s.rapid ? run.rapidTime : run.feedTime) += t1 + t2 + t3;
        run.distance += s.length;
    }
    // The jerk: the path through a moving average as long as the slowest axis takes to reach its
    // acceleration (a / j) - its acceleration then rises no faster than its jerk, the corners round
    // a little, the motion takes that much longer.
    double window = 0;
    for (int k = 0; k < kAxes; ++k) {
        if (run.used[k] && machine.axes[k].jerk > 0) window = std::max(window, machine.axes[k].accel / machine.axes[k].jerk);
    }
    double fine = 0.001;
    if (total / fine > 400000) fine = total / 400000;
    const int win = window > 0 ? std::max(1, static_cast<int>(std::lround(window / fine))) : 0;
    const std::size_t count = static_cast<std::size_t>(std::ceil(total / fine)) + 1;
    std::vector<Point> pts(count);
    std::vector<int> lines(count, 0);
    {
        std::size_t idx = 0;
        double t0 = 0;
        Point last = segs.empty() ? Point{} : segs.front().from;
        int lastLine = segs.empty() ? 0 : segs.front().line;
        for (std::size_t i = 0; i < segs.size(); ++i) {
            const Seg& s = segs[i];
            const Timing& tm = times[i];
            if (run.lineStart.empty() || run.lineStart.back().first != s.line) run.lineStart.push_back({s.line, t0 + (win > 1 ? win / 2 * fine : 0.0)});
            while (idx < count && idx * fine <= t0 + tm.total + 1e-12) {
                const double t = idx * fine - t0;
                double d;
                if (s.dwell >= 0) d = 0;
                else if (t < tm.t1) d = s.v0 * t + 0.5 * s.amax * t * t;
                else if (t < tm.t1 + tm.t2) d = (s.v0 + tm.vc) / 2 * tm.t1 + tm.vc * (t - tm.t1);
                else {
                    const double u = std::min(t - tm.t1 - tm.t2, tm.t3);
                    d = (s.v0 + tm.vc) / 2 * tm.t1 + tm.vc * tm.t2 + tm.vc * u - 0.5 * s.amax * u * u;
                }
                d = std::clamp(d, 0.0, s.length);
                for (int k = 0; k < kAxes; ++k) pts[idx][k] = s.dwell >= 0 ? s.from[k] : s.from[k] + s.u[k] * d;
                lines[idx] = s.line;
                ++idx;
            }
            t0 += tm.total;
            last = s.to;
            lastLine = s.line;
        }
        for (; idx < count; ++idx) pts[idx] = last, lines[idx] = lastLine;
    }
    // The moving average (trailing: out[j] = the mean of the last 'win' fine points, the points
    // before the first and after the last being the first and the last), the lines labelled half a
    // window late.
    if (win > 1 && count > 1) {
        const std::size_t W = static_cast<std::size_t>(win);
        const std::size_t outCount = count + W - 1;
        const auto src = [&](long long i) { return pts[static_cast<std::size_t>(std::clamp<long long>(i, 0, static_cast<long long>(count) - 1))]; };
        std::vector<Point> out(outCount);
        std::vector<int> outLines(outCount);
        Point sum{};
        for (std::size_t m = 0; m < W; ++m) {
            const Point q = src(static_cast<long long>(m) - static_cast<long long>(W) + 1);
            for (int k = 0; k < kAxes; ++k) sum[k] += q[k];
        }
        for (std::size_t j = 0; j < outCount; ++j) {
            if (j > 0) {
                const Point in = src(static_cast<long long>(j)), outp = src(static_cast<long long>(j) - static_cast<long long>(W));
                for (int k = 0; k < kAxes; ++k) sum[k] += in[k] - outp[k];
            }
            for (int k = 0; k < kAxes; ++k) out[j][k] = sum[k] / static_cast<double>(W);
            outLines[j] = lines[static_cast<std::size_t>(std::clamp<long long>(static_cast<long long>(j) - static_cast<long long>(W / 2), 0,
                                                                               static_cast<long long>(count) - 1))];
        }
        pts.swap(out);
        lines.swap(outLines);
        total += (W - 1) * fine;
    }
    run.duration = total;
    // 5. What the axes did: speed, acceleration, force, travel; and where they went beyond it.
    const std::size_t n = pts.size();
    std::array<bool, kAxes> outside{};
    const std::size_t h = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.01 / fine)));
    std::vector<double> pathSpeed(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        for (int k = 0; k < kAxes; ++k) {
            if (!run.used[k]) continue;
            AxisLoad& l = run.loads[k];
            if (i == 0) l.low = l.high = pts[i][k];
            l.low = std::min(l.low, pts[i][k]);
            l.high = std::max(l.high, pts[i][k]);
            const Axis& ax = machine.axes[k];
            const bool beyond = ax.high > ax.low && (pts[i][k] < ax.low - 1e-6 || pts[i][k] > ax.high + 1e-6);
            const bool entering = beyond && !outside[k];
            outside[k] = beyond;
            if (entering && run.overtravel.size() < 40) {
                const bool over = pts[i][k] > ax.high;
                run.overtravel.push_back(at(lines[i], std::string(kNames[k]) + " " + num(pts[i][k]) + (over ? " beyond " : " below ") +
                                                          num(over ? ax.high : ax.low)));
            }
            if (i > 0) {
                const double v = (pts[i][k] - pts[i - 1][k]) / fine;
                l.speed = std::max(l.speed, std::fabs(v));
            }
            // The acceleration over 10 ms either side: what the axis's drive feels, not the kink a
            // chord's end makes in a straight-line interpolation.
            if (i >= h && i + h < n) {
                const double a = (pts[i + h][k] - 2 * pts[i][k] + pts[i - h][k]) / (h * fine * h * fine);
                l.accel = std::max(l.accel, std::fabs(a));
                const double moving = std::fabs(pts[i + 1][k] - pts[std::max<std::size_t>(i, 1) - 1][k]) > 1e-9 ? ax.friction : 0.0;
                l.force = std::max(l.force, ax.mass * std::fabs(a) / (linearAxis(k) ? 1000.0 : 1.0) + moving);
            }
        }
        if (i > 0) {
            double sq = 0, rest = 0;
            for (int k = 0; k < kAxes; ++k) (k < 3 ? sq : rest) += (pts[i][k] - pts[i - 1][k]) * (pts[i][k] - pts[i - 1][k]);
            pathSpeed[i] = std::sqrt(sq > 1e-18 ? sq : rest) / fine;
        }
    }
    // 6. The samples every dt.
    const std::size_t outN = static_cast<std::size_t>(std::floor(total / dt + 1e-9)) + 1;
    run.samples.reserve(outN + 1);
    for (std::size_t j = 0; j < outN; ++j) {
        const double t = j * dt;
        const std::size_t i = std::min(n - 1, static_cast<std::size_t>(std::lround(t / fine)));
        run.samples.push_back({t, pts[i], pathSpeed[i], lines[i]});
    }
    if (n > 0 && (run.samples.empty() || run.samples.back().t < total - 1e-9)) run.samples.push_back({total, pts[n - 1], 0.0, lines[n - 1]});
    if (segs.empty()) run.problems.push_back("the program does not move");
    return run;
}

Sample at(const Run& run, double t) {
    if (run.samples.empty()) return {};
    if (t <= run.samples.front().t) return run.samples.front();
    if (t >= run.samples.back().t) return run.samples.back();
    const auto it = std::upper_bound(run.samples.begin(), run.samples.end(), t, [](double v, const Sample& s) { return v < s.t; });
    const Sample& b = *it;
    const Sample& a = *(it - 1);
    const double f = (t - a.t) / std::max(b.t - a.t, 1e-12);
    Sample s = a;
    s.t = t;
    for (int k = 0; k < kAxes; ++k) s.at[k] = a.at[k] + (b.at[k] - a.at[k]) * f;
    s.speed = a.speed + (b.speed - a.speed) * f;
    return s;
}

double lineEnd(const Run& run, int line) {
    double end = -1;
    bool seen = false;
    for (const auto& s : run.samples) {
        if (s.line == line) end = s.t, seen = true;
        else if (seen && s.line > line) break;
    }
    return end;
}

}  // namespace ctrl3d::core::gcode
