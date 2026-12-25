#include <algorithm>
#include <cmath>
#include <map>

#include "ctrl3d/io/Xlsx.h"

#define FIELD(text) text

namespace ctrl3d::io {

std::vector<XlsxSheet> billSheets(const core::Bill& bill, const core::BillSettings& s, const std::function<std::string(const char*)>& say, const std::function<std::string(const std::string&)>& name) {
    const auto tr = [&](const char* text) { return say ? say(text) : std::string(text); };
    const auto named = [&](const std::string& text) { return name ? name(text) : text; };
    // --- The prices: changed here, everything follows --------------------------------------------------
    XlsxSheet prices{tr(FIELD("Unit prices")), {{tr(FIELD("Bill item")), tr(FIELD("Unit")), tr(FIELD("Price of a unit")) + ", " + s.currency}}, {-1, -1, 2}, {}};
    std::map<std::string, std::size_t> rowOf;
    for (const core::BillKind& kind : core::billKinds()) {
        if (std::none_of(bill.lines.begin(), bill.lines.end(), [&](const core::BillLine& l) { return l.kind == kind.id; })) continue;
        const auto at = s.prices.find(kind.id);
        prices.rows.push_back({tr(kind.label), tr(kind.unit), at == s.prices.end() ? 0.0 : at->second});
        rowOf[kind.id] = prices.rows.size();
    }
    prices.rows.push_back({tr(FIELD("Value added tax")), std::string("%"), s.vat});
    const std::string ref = xlsxSheetRef(prices.name) + "$C$", taxRow = std::to_string(prices.rows.size());
    // --- What it costs -------------------------------------------------------------------------------------
    XlsxSheet cost{tr(FIELD("Bill")), {{tr(FIELD("Group")), tr(FIELD("Bill item")), tr(FIELD("Which")), tr(FIELD("Unit")), tr(FIELD("In the structure")), tr(FIELD("To buy")), tr(FIELD("Price of a unit")) + ", " + s.currency, tr(FIELD("Total")) + ", " + s.currency}},
                   {-1, -1, -1, -1, 1, 1, 2, 2}, {}};
    double net = 0.0;
    std::string group;
    for (const core::BillLine& line : bill.lines) {
        const core::BillKind* kind = core::findBillKind(line.kind);
        if (kind == nullptr) continue;
        const std::string row = std::to_string(cost.rows.size() + 1);
        const auto at = s.prices.find(line.kind);
        const double price = at == s.prices.end() ? 0.0 : at->second, quantity = std::round(line.quantity * 1000.0) / 1000.0, value = std::round(quantity * price * 100.0) / 100.0;
        const std::string head = group == kind->group ? std::string() : tr(kind->group);
        group = kind->group;
        std::string which = named(line.name);
        cost.rows.push_back({head, tr(kind->label), which, tr(kind->unit), std::round((line.net > 0.0 ? line.net : line.quantity) * 1000.0) / 1000.0, quantity,
                             XlsxFormula{ref + std::to_string(rowOf[line.kind]), price}, XlsxFormula{"ROUND(F" + row + "*G" + row + ",2)", value}});
        net += value;
    }
    const std::size_t last = cost.rows.size();
    const auto total = [&](const char* what, const std::string& formula, double value) {
        cost.bold.push_back(cost.rows.size());
        cost.rows.push_back({tr(what), std::string(), std::string(), std::string(), std::string(), std::string(), std::string(), XlsxFormula{formula, value}});
    };
    const double tax = std::round(net * s.vat) / 100.0;
    total(FIELD("Total without tax"), last > 1 ? "SUM(H2:H" + std::to_string(last) + ")" : "0", net);
    total(FIELD("Value added tax"), "ROUND(H" + std::to_string(last + 1) + "*" + ref + taxRow + "/100,2)", tax);
    total(FIELD("Total with tax"), "H" + std::to_string(last + 1) + "+H" + std::to_string(last + 2), net + tax);
    // --- The bars, as they are cut ------------------------------------------------------------------------
    XlsxSheet cuts{tr(FIELD("Cutting plan")), {{tr(FIELD("Profile")), tr(FIELD("Bars")), tr(FIELD("Length bought")) + ", mm", tr(FIELD("Rest")) + ", mm", tr(FIELD("Used")) + ", %", tr(FIELD("Cuts, mm"))}}, {-1, 0, 0, 0, 1, -1}, {}};
    for (const core::Bill::Cutting& c : bill.cutting) {
        // Bars cut alike are one row.
        std::vector<std::pair<const core::BarStock*, int>> kinds;
        double bought = 0.0, rest = 0.0;
        for (const core::BarStock& bar : c.bars) {
            bought += bar.length, rest += bar.rest;
            const auto known = std::find_if(kinds.begin(), kinds.end(), [&](const auto& k) { return k.first->length == bar.length && k.first->cuts == bar.cuts; });
            if (known == kinds.end()) kinds.push_back({&bar, 1});
            else ++known->second;
        }
        for (const auto& [bar, count] : kinds) {
            std::string text;
            for (std::size_t i = 0; i < bar->cuts.size();) {
                std::size_t to = i;
                while (to < bar->cuts.size() && bar->cuts[to] == bar->cuts[i]) ++to;
                text += (text.empty() ? "" : " + ") + (to - i > 1 ? std::to_string(to - i) + "\xC3\x97 " : std::string()) + std::to_string(std::lround(bar->cuts[i].second)) + " (" + bar->cuts[i].first + ")";
                i = to;
            }
            cuts.rows.push_back({c.profile, static_cast<double>(count), bar->length, std::round(bar->rest), (1.0 - bar->rest / bar->length) * 100.0, text});
        }
        cuts.bold.push_back(cuts.rows.size());
        cuts.rows.push_back({c.profile + ", " + tr(FIELD("together")), static_cast<double>(c.bars.size()), bought, std::round(rest), bought > 0.0 ? (1.0 - rest / bought) * 100.0 : 0.0, std::string()});
    }
    // --- Every piece ---------------------------------------------------------------------------------------
    XlsxSheet pieces{tr(FIELD("Pieces")), {{tr(FIELD("Bill item")), tr(FIELD("Piece")), tr(FIELD("How many")), tr(FIELD("Unit")), tr(FIELD("One")), tr(FIELD("All of them"))}}, {-1, -1, 0, -1, 2, 1}, {}};
    for (const core::BillKind& kind : core::billKinds())
        for (const core::TakeOff::Piece& p : bill.pieces) {
            if (p.what != kind.id) continue;
            const std::string row = std::to_string(pieces.rows.size() + 1);
            pieces.rows.push_back({tr(kind.label), named(p.name), static_cast<double>(p.quantity), tr(kind.unit), p.each, XlsxFormula{"C" + row + "*E" + row, p.quantity * p.each}});
        }
    for (const std::string& each : bill.left) pieces.rows.push_back({tr(FIELD("not counted")), each});
    return {cost, prices, cuts, pieces};
}

}  // namespace ctrl3d::io
