// Electrical panels laid out: an enclosure, DIN rails across its mounting plate with wiring ducts
// between them, the devices along the rails; the text a panel is kept in, its list for plan32.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

std::string num(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.6g", v);
    return buffer;
}

// "-Q1" -> "-Q2": the number at its end one on (none: "2" put on).
std::string nextTag(const std::string& tag) {
    std::size_t digits = tag.size();
    while (digits > 0 && std::isdigit(static_cast<unsigned char>(tag[digits - 1]))) --digits;
    if (digits == tag.size()) return tag + "2";
    return tag.substr(0, digits) + std::to_string(std::atoi(tag.c_str() + digits) + 1);
}

std::string jsonText(const std::string& s) {
    std::string out = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') out += '\\';
        if (c == '\n') {
            out += "\\n";
            continue;
        }
        out += c;
    }
    return out + "\"";
}

// Where a wire's end is: the device and its terminal ("-X1:3" is terminal block -X1:3 itself when
// there is one, else device -X1's terminal 3: the longest tag that fits).
const PanelPlace* endOf(const PanelPlan& plan, const std::string& end, std::string& terminal) {
    const PanelPlace* best = nullptr;
    for (const PanelPlace& p : plan.places) {
        if ((end == p.tag || (end.size() > p.tag.size() && end.compare(0, p.tag.size(), p.tag) == 0 && end[p.tag.size()] == ':')) &&
            (best == nullptr || p.tag.size() > best->tag.size())) {
            best = &p;
        }
    }
    if (best != nullptr) terminal = end.size() > best->tag.size() ? end.substr(best->tag.size() + 1) : std::string();
    return best;
}

// A terminal on its device: odd numbers (1, 3, 5, A1, 13) at its top, even ones at its bottom; the
// poles across its width (17.5 mm a module).
std::array<double, 2> terminalPoint(const PanelPlace& p, const std::string& terminal, bool& top) {
    std::size_t digits = terminal.size();
    while (digits > 0 && std::isdigit(static_cast<unsigned char>(terminal[digits - 1]))) --digits;
    const int n = digits < terminal.size() ? std::atoi(terminal.c_str() + digits) : 1;
    top = n % 2 == 1;
    double x = p.left + p.width / 2.0;
    const int poles = std::max(1, static_cast<int>(std::round(p.width / 17.5)));
    if (digits == 0 && poles > 1 && !terminal.empty()) {
        const int pole = std::clamp((n + 1) / 2, 1, poles);
        x = p.left + p.width * (pole - 0.5) / poles;
    }
    return {x, p.middle + (top ? 1.0 : -1.0) * (p.height / 2.0 - 5.0)};
}

// Each wire through the ducts: out of its terminal into the duct over (or under) its rail, along
// it, up or down a side duct to the other end's duct, along that, into the other terminal; the
// ducts' fill counted.
void layWires(const PanelSpec& panel, PanelPlan& out) {
    std::vector<std::size_t> across;  // the ducts across, top down
    std::size_t left = out.ducts.size(), right = out.ducts.size();
    for (std::size_t i = 0; i < out.ducts.size(); ++i) {
        if (out.ducts[i].name == "DL") left = i;
        else if (out.ducts[i].name == "DR") right = i;
        else across.push_back(i);
    }
    if (across.empty() || left == out.ducts.size() || right == out.ducts.size()) return;
    std::vector<double> area(out.ducts.size(), 0.0);
    int number = 0;
    for (const PanelWire& wire : panel.wires) {
        ++number;
        std::string ta, tb;
        const PanelPlace* a = endOf(out, wire.from, ta);
        const PanelPlace* b = endOf(out, wire.to, tb);
        if (a == nullptr || b == nullptr) {
            out.plan.problems.push_back("wire " + std::to_string(number) + ": no device " + (a == nullptr ? wire.from : wire.to));
            continue;
        }
        bool topA = true, topB = true;
        const auto pa = terminalPoint(*a, ta, topA), pb = terminalPoint(*b, tb, topB);
        // The duct over a rail is the one of its index, under it the next.
        const std::size_t da = across[std::min(across.size() - 1, static_cast<std::size_t>(a->rail - 1 + (topA ? 0 : 1)))];
        const std::size_t db = across[std::min(across.size() - 1, static_cast<std::size_t>(b->rail - 1 + (topB ? 0 : 1)))];
        const double ya = (out.ducts[da].y0 + out.ducts[da].y1) / 2.0, yb = (out.ducts[db].y0 + out.ducts[db].y1) / 2.0;
        PanelWireRun run;
        run.number = number;
        run.wire = wire;
        run.path = {pa, {pa[0], ya}};
        run.ducts = {out.ducts[da].name};
        std::vector<std::size_t> used = {da};
        area[da] += 0.25 * 3.14159265358979323846 * wireOutside(wire.section) * wireOutside(wire.section);
        if (da != db) {
            // The nearer side.
            const double xl = (out.ducts[left].x0 + out.ducts[left].x1) / 2.0, xr = (out.ducts[right].x0 + out.ducts[right].x1) / 2.0;
            const bool viaLeft = std::fabs(pa[0] - xl) + std::fabs(pb[0] - xl) <= std::fabs(pa[0] - xr) + std::fabs(pb[0] - xr);
            const std::size_t side = viaLeft ? left : right;
            const double xs = viaLeft ? xl : xr;
            run.path.push_back({xs, ya});
            run.path.push_back({xs, yb});
            run.ducts.push_back(out.ducts[side].name);
            run.ducts.push_back(out.ducts[db].name);
            used.push_back(side);
            used.push_back(db);
            area[side] += 0.25 * 3.14159265358979323846 * wireOutside(wire.section) * wireOutside(wire.section);
            area[db] += 0.25 * 3.14159265358979323846 * wireOutside(wire.section) * wireOutside(wire.section);
        }
        run.path.push_back({pb[0], yb});
        run.path.push_back(pb);
        double length = 200.0;
        for (std::size_t k = 0; k + 1 < run.path.size(); ++k) length += std::hypot(run.path[k + 1][0] - run.path[k][0], run.path[k + 1][1] - run.path[k][1]);
        run.length = std::ceil(length / 10.0) * 10.0;
        for (const std::size_t d : used) ++out.ducts[d].wires;
        out.wires.push_back(run);
    }
    for (std::size_t i = 0; i < out.ducts.size(); ++i) {
        PanelDuct& d = out.ducts[i];
        d.fill = area[i] / (d.width * d.depth);
        if (d.fill > 0.7) {
            out.warnings.push_back("duct " + d.name + " is " + std::to_string(static_cast<int>(std::round(d.fill * 100.0))) +
                                   " % full (70 % at most): a wider duct, or fewer wires through it");
        }
    }
}

}  // namespace

double wireOutside(const std::string& section) {
    static const std::vector<std::pair<double, double>> table = {{0.5, 2.1}, {0.75, 2.4}, {1.0, 2.6},  {1.5, 3.0},  {2.5, 3.6},
                                                                 {4.0, 4.2}, {6.0, 5.0},  {10.0, 6.4}, {16.0, 7.6}, {25.0, 9.4}};
    const double s = std::atof(section.c_str());
    for (const auto& [mm2, outside] : table) {
        if (s <= mm2 + 1e-9) return outside;
    }
    return 1.2 * std::sqrt(s) + 3.5;
}

PanelPlan planPanel(const PanelSpec& panel) {
    PanelPlan out;
    RoutePlan& plan = out.plan;
    const auto box = pipingFields(PipingKind::PanelEnclosure, panel.enclosure);
    PipingChoice enclosure;
    for (const PipingField& f : box) enclosure[f.id] = f.value;
    const auto value = [&](const std::string& id) {
        for (const PipingField& f : box) {
            if (f.id == id) return std::atof(f.value.c_str());
        }
        return 0.0;
    };
    const double w = value("width"), h = value("height");
    const double face = 23.0;  // the mounting plate's face from the back
    const auto at = [&](double x, double y, double z) { return Transform::translation(panel.at[0] + x, panel.at[1] + y, panel.at[2] + z); };
    const auto put = [&](PipingKind kind, const PipingChoice& choice, const Transform& placement) {
        RoutePiece piece;
        piece.kind = kind;
        piece.choice = choice;
        piece.name = pipingDesignation(kind, choice);
        piece.placement = placement;
        plan.pieces.push_back(piece);
    };
    put(PipingKind::PanelEnclosure, enclosure, at(0, 0, 0));
    // The plate 25 mm in from the sides; ducts 40 wide on a narrow plate, else 60; 60 deep.
    const double x0 = 25.0, x1 = w - 25.0, y0 = 25.0, y1 = h - 25.0;
    const double duct = x1 - x0 < 450.0 ? 40.0 : 60.0, deep = 60.0, gap = 2.0;
    const std::string ductW = num(duct), ductH = num(deep);
    // Up its sides.
    const double sideLength = std::floor(y1 - y0 - 2.0 * gap);
    for (const double x : {x0 + gap + duct / 2.0, x1 - gap - duct / 2.0}) {
        put(PipingKind::WireDuct, {{"width", ductW}, {"height", ductH}, {"length", num(sideLength)}},
            at(x, y0 + gap, face) * Transform::rotation(0, 0, 1, 3.14159265358979323846 / 2.0));
    }
    const double inLeft = x0 + 2.0 * gap + duct, inRight = x1 - 2.0 * gap - duct;
    const double across = std::floor(inRight - inLeft);
    // The rows from the top: a duct, then a rail with its devices (100 mm), a duct...
    const double band = 105.0;
    std::vector<double> rails;
    double y = y1 - gap;
    const auto across_duct = [&](double middle) {
        put(PipingKind::WireDuct, {{"width", ductW}, {"height", ductH}, {"length", num(across)}}, at(inLeft, middle, face));
        PanelDuct d;
        d.name = "D" + std::to_string(out.ducts.size() + 1);
        d.x0 = inLeft, d.x1 = inLeft + across, d.y0 = middle - duct / 2.0, d.y1 = middle + duct / 2.0;
        d.width = duct, d.depth = deep;
        out.ducts.push_back(d);
    };
    across_duct(y - duct / 2.0);
    y -= duct;
    while (y - band - duct >= y0 + gap - 1e-6) {
        rails.push_back(y - band / 2.0);
        y -= band;
        across_duct(y - duct / 2.0);
        y -= duct;
    }
    for (const double x : {x0 + gap + duct / 2.0, x1 - gap - duct / 2.0}) {
        PanelDuct d;
        d.name = x < w / 2.0 ? "DL" : "DR";
        d.x0 = x - duct / 2.0, d.x1 = x + duct / 2.0, d.y0 = y0 + gap, d.y1 = y0 + gap + sideLength;
        d.width = duct, d.depth = deep;
        out.ducts.push_back(d);
    }
    out.railY = rails;
    out.rails = static_cast<int>(rails.size());
    if (rails.empty()) {
        plan.problems.push_back("the enclosure is too small for a rail with ducts above and below");
        return out;
    }
    const double railLength = std::floor(across - 10.0);
    out.railLength = railLength;
    out.railUsed.assign(rails.size(), 0.0);
    for (const double r : rails) put(PipingKind::DinRail, {{"rail", "ts35x7.5"}, {"length", num(railLength)}}, at(inLeft + 5.0, r, face));
    // The devices: the others from the top rail down, the terminals from the bottom rail up.
    struct Item {
        std::string tag;
        PipingChoice choice;
        double width;
        bool terminal;
    };
    std::vector<Item> items;
    for (const PanelDeviceEntry& entry : panel.devices) {
        PipingChoice choice;
        for (const PipingField& f : pipingFields(PipingKind::PanelDevice, entry.device)) choice[f.id] = f.value;
        std::string tag = entry.tag;
        for (int k = 0; k < std::max(1, entry.count); ++k) {
            const std::string device = choice["device"];
            items.push_back({tag, choice, panelDeviceWidth(choice), device.rfind("terminal", 0) == 0});
            tag = nextTag(tag);
        }
    }
    const double usable = railLength * (1.0 - std::clamp(panel.reserve, 0.0, 0.9));
    std::size_t rail = 0;
    double cursor = 0.0;
    int lastMain = -1;
    const auto place = [&](const Item& item, std::size_t r, double x) {
        put(PipingKind::PanelDevice, item.choice, at(inLeft + 5.0 + x, rails[r], face + 7.5));
        PanelPlace p;
        p.tag = item.tag;
        p.name = pipingDesignation(PipingKind::PanelDevice, item.choice);
        p.device = item.choice.at("device");
        p.rail = static_cast<int>(r) + 1;
        p.x = x;
        p.width = item.width;
        p.left = inLeft + 5.0 + x;
        p.middle = rails[r];
        p.height = panelDeviceHeight(p.device);
        out.places.push_back(p);
        out.railUsed[r] = std::max(out.railUsed[r], x + item.width);
    };
    double terminalsNeeded = 0.0;
    for (const Item& item : items) {
        if (item.terminal) {
            terminalsNeeded += item.width;
            continue;
        }
        if (cursor + item.width > usable && cursor > 0.0) {
            ++rail;
            cursor = 0.0;
        }
        if (rail >= rails.size()) {
            plan.problems.push_back("the devices need more rail than the enclosure has: a bigger enclosure, or less reserve");
            return out;
        }
        place(item, rail, cursor);
        lastMain = static_cast<int>(rail);
        cursor += item.width;
    }
    // The terminals: on the rails under the devices', from the bottom one up, the whole rail each;
    // on the devices' last rail after them when no rail is left.
    int r = static_cast<int>(rails.size()) - 1;
    double x = 0.0;
    for (const Item& item : items) {
        if (!item.terminal) continue;
        if (x + item.width > railLength - 10.0) {
            --r;
            x = 0.0;
        }
        if (r <= lastMain) {
            if (r == lastMain && x == 0.0) x = out.railUsed[static_cast<std::size_t>(r)] + 10.0;
            if (r < lastMain || x + item.width > railLength) {
                plan.problems.push_back("no room left on the rails for the terminals: a bigger enclosure, or less reserve");
                return out;
            }
        }
        place(item, static_cast<std::size_t>(r), x);
        x += item.width;
    }
    layWires(panel, out);
    return out;
}

std::string panelText(const PanelSpec& panel) {
    std::ostringstream out;
    out << "panel|" << panel.name << "\n";
    out << "enclosure";
    for (const auto& [k, v] : panel.enclosure) out << "|" << k << "=" << v;
    out << "\nreserve|" << num(panel.reserve) << "\nat|" << num(panel.at[0]) << "|" << num(panel.at[1]) << "|" << num(panel.at[2]) << "\n";
    for (const PanelDeviceEntry& d : panel.devices) {
        out << "device|" << d.tag << "|" << d.count;
        for (const auto& [k, v] : d.device) out << "|" << k << "=" << v;
        out << "\n";
    }
    for (const PanelWire& w : panel.wires) out << "wire|" << w.from << "|" << w.to << "|" << w.section << "|" << w.color << "\n";
    return out.str();
}

std::optional<PanelSpec> panelFromText(const std::string& text) {
    PanelSpec panel;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        std::vector<std::string> f;
        std::size_t from = 0;
        for (std::size_t bar = line.find('|');; bar = line.find('|', from)) {
            f.push_back(line.substr(from, bar == std::string::npos ? std::string::npos : bar - from));
            if (bar == std::string::npos) break;
            from = bar + 1;
        }
        const auto pairs = [&](std::size_t first) {
            PipingChoice c;
            for (std::size_t i = first; i < f.size(); ++i) {
                const auto eq = f[i].find('=');
                if (eq != std::string::npos) c[f[i].substr(0, eq)] = f[i].substr(eq + 1);
            }
            return c;
        };
        if (f[0] == "panel" && f.size() >= 2) {
            panel.name = f[1];
            named = true;
        } else if (f[0] == "enclosure") {
            panel.enclosure = pairs(1);
        } else if (f[0] == "reserve" && f.size() >= 2) {
            panel.reserve = std::atof(f[1].c_str());
        } else if (f[0] == "at" && f.size() >= 4) {
            panel.at = {std::atof(f[1].c_str()), std::atof(f[2].c_str()), std::atof(f[3].c_str())};
        } else if (f[0] == "device" && f.size() >= 3) {
            panel.devices.push_back({f[1], pairs(3), std::max(1, std::atoi(f[2].c_str()))});
        } else if (f[0] == "wire" && f.size() >= 5) {
            panel.wires.push_back({f[1], f[2], f[3], f[4]});
        }
    }
    if (!named) return std::nullopt;
    return panel;
}

std::string panelPlan32(const PanelSpec& panel, const PanelPlan& plan) {
    std::ostringstream out;
    out << "{\n  \"format\": \"plan32-panel\",\n  \"version\": 1,\n  \"panel\": " << jsonText(panel.name) << ",\n  \"enclosure\": "
        << jsonText(pipingDesignation(PipingKind::PanelEnclosure, panel.enclosure)) << ",\n  \"rails\": " << plan.rails
        << ",\n  \"railLength\": " << num(plan.railLength) << ",\n  \"devices\": [";
    for (std::size_t i = 0; i < plan.places.size(); ++i) {
        const PanelPlace& p = plan.places[i];
        out << (i ? "," : "") << "\n    {\"tag\": " << jsonText(p.tag) << ", \"type\": " << jsonText(p.device) << ", \"description\": " << jsonText(p.name)
            << ", \"rail\": " << p.rail << ", \"x\": " << num(p.x) << ", \"width\": " << num(p.width) << "}";
    }
    out << "\n  ],\n  \"wires\": [";
    for (std::size_t i = 0; i < plan.wires.size(); ++i) {
        const PanelWireRun& w = plan.wires[i];
        out << (i ? "," : "") << "\n    {\"number\": " << w.number << ", \"from\": " << jsonText(w.wire.from) << ", \"to\": " << jsonText(w.wire.to)
            << ", \"section\": " << num(std::atof(w.wire.section.c_str())) << ", \"color\": " << jsonText(w.wire.color) << ", \"length\": " << num(w.length)
            << ", \"ducts\": [";
        for (std::size_t k = 0; k < w.ducts.size(); ++k) out << (k ? ", " : "") << jsonText(w.ducts[k]);
        out << "]}";
    }
    out << "\n  ],\n  \"ducts\": [";
    for (std::size_t i = 0; i < plan.ducts.size(); ++i) {
        const PanelDuct& d = plan.ducts[i];
        out << (i ? "," : "") << "\n    {\"name\": " << jsonText(d.name) << ", \"width\": " << num(d.width) << ", \"depth\": " << num(d.depth)
            << ", \"wires\": " << d.wires << ", \"fill\": " << num(std::round(d.fill * 1000.0) / 1000.0) << "}";
    }
    out << "\n  ],\n  \"bill\": [";
    const auto bill = routeBill(plan.plan);
    for (std::size_t i = 0; i < bill.size(); ++i) {
        out << (i ? "," : "") << "\n    {\"name\": " << jsonText(bill[i].name) << ", \"count\": " << bill[i].count << "}";
    }
    out << "\n  ]\n}\n";
    return out.str();
}

}  // namespace ctrl3d::core::piping
