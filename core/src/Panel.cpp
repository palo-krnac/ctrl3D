// Electrical panels laid out: an enclosure, DIN rails across its mounting plate with wiring ducts
// between them, the devices along the rails; the text a panel is kept in, its list for plan32.

#include <algorithm>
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

}  // namespace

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
    put(PipingKind::WireDuct, {{"width", ductW}, {"height", ductH}, {"length", num(across)}}, at(inLeft, y - duct / 2.0, face));
    y -= duct;
    while (y - band - duct >= y0 + gap - 1e-6) {
        rails.push_back(y - band / 2.0);
        y -= band;
        put(PipingKind::WireDuct, {{"width", ductW}, {"height", ductH}, {"length", num(across)}}, at(inLeft, y - duct / 2.0, face));
        y -= duct;
    }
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
    out << "\n  ],\n  \"bill\": [";
    const auto bill = routeBill(plan.plan);
    for (std::size_t i = 0; i < bill.size(); ++i) {
        out << (i ? "," : "") << "\n    {\"name\": " << jsonText(bill[i].name) << ", \"count\": " << bill[i].count << "}";
    }
    out << "\n  ]\n}\n";
    return out.str();
}

}  // namespace ctrl3d::core::piping
