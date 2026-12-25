#include "ctrl3d/core/Bill.h"

#include <algorithm>
#include <cmath>

// The window and the report put these through the translation of the steel studies.
#define QT_TRANSLATE_NOOP(context, text) text
#define FIELD(text) QT_TRANSLATE_NOOP("Steel", text)

namespace ctrl3d::core {

const std::vector<BillKind>& billKinds() {
    static const std::vector<BillKind> kinds = {
        {"profiles", FIELD("Rolled profiles"), "kg", FIELD("Steel")},
        {"hollow", FIELD("Hollow sections"), "kg", FIELD("Steel")},
        {"cold", FIELD("Cold-formed purlins and rails, galvanized"), "kg", FIELD("Steel")},
        {"plates", FIELD("Plates"), "kg", FIELD("Steel")},
        {"gratings", FIELD("Gratings"), "m²", FIELD("Steel")},
        {"fasteners", FIELD("Bolts, nuts, washers"), "kg", FIELD("Steel")},
        {"anchors", FIELD("Anchor bolts"), "kg", FIELD("Steel")},
        {"workshop", FIELD("Making it in the workshop"), "kg", FIELD("Work")},
        {"assembly", FIELD("Putting it up on site"), "kg", FIELD("Work")},
        {"transport", FIELD("Transport to the site"), "kg", FIELD("Work")},
        {"paint", FIELD("Painting"), "m²", FIELD("Surface")},
        {"galvanizing", FIELD("Hot-dip galvanizing"), "kg", FIELD("Surface")},
        {"fire", FIELD("Fire protection"), "m²", FIELD("Surface")},
        {"sheets", FIELD("Trapezoidal sheets"), "m²", FIELD("Roof and walls")},
        {"panels", FIELD("Sandwich panels"), "m²", FIELD("Roof and walls")},
        {"roof_lights", FIELD("Clear sheets in the roof"), "m²", FIELD("Roof and walls")},
        {"flashings", FIELD("Flashings and trims"), "m", FIELD("Roof and walls")},
        {"gutters", FIELD("Gutters"), "m", FIELD("Roof and walls")},
        {"downpipes", FIELD("Downpipes"), "m", FIELD("Roof and walls")},
        {"gutter_parts", FIELD("Gutter brackets, ends, outlets, clips"), FIELD("pcs"), FIELD("Roof and walls")},
        {"gates", FIELD("Gates"), "m²", FIELD("Openings")},
        {"doors", FIELD("Doors"), "m²", FIELD("Openings")},
        {"windows", FIELD("Windows"), "m²", FIELD("Openings")},
        {"roof_windows", FIELD("Roof windows"), "m²", FIELD("Openings")},
        {"excavation", FIELD("Digging, with what is carted away"), "m³", FIELD("Foundations and floor")},
        {"backfill", FIELD("Filling back and compacting"), "m³", FIELD("Foundations and floor")},
        {"gravel", FIELD("Gravel bed"), "m³", FIELD("Foundations and floor")},
        {"membrane", FIELD("Membrane under the floor"), "m²", FIELD("Foundations and floor")},
        {"formwork", FIELD("Formwork"), "m²", FIELD("Foundations and floor")},
        {"concrete", FIELD("Concrete"), "m³", FIELD("Foundations and floor")},
        {"grout", FIELD("Grout under the plates"), "m³", FIELD("Foundations and floor")},
        {"rebar", FIELD("Reinforcing bars B500B"), "kg", FIELD("Foundations and floor")},
        {"mesh", FIELD("Floor's mesh"), "kg", FIELD("Foundations and floor")},
    };
    return kinds;
}

const BillKind* findBillKind(const std::string& id) {
    for (const BillKind& each : billKinds())
        if (id == each.id) return &each;
    return nullptr;
}

std::vector<BarStock> cutBars(const std::vector<BarNeed>& needs, double stock, double saw) {
    std::vector<std::pair<std::string, double>> all;
    for (const BarNeed& each : needs)
        for (int i = 0; i < each.quantity; ++i)
            if (each.length > 0.0) all.push_back({each.name, each.length});
    std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    std::vector<BarStock> out;
    for (const auto& piece : all) {
        BarStock* best = nullptr;
        for (BarStock& bar : out)
            if (bar.rest >= piece.second - 1e-6 && (best == nullptr || bar.rest < best->rest)) best = &bar;
        if (best == nullptr) {
            // One longer than the stock is ordered at its own length, to the next 100 mm.
            const double length = piece.second <= stock ? stock : std::ceil(piece.second / 100.0 - 1e-9) * 100.0;
            out.push_back({length, {}, length});
            best = &out.back();
        }
        best->cuts.push_back(piece);
        best->rest = std::max(0.0, best->rest - piece.second - saw);
    }
    return out;
}

std::vector<BarStock> cutBars(const std::vector<BarNeed>& needs, const std::vector<double>& stocks, double saw) {
    std::vector<double> sold;
    for (const double each : stocks)
        if (each >= 500.0) sold.push_back(each);
    std::sort(sold.begin(), sold.end());
    if (sold.empty()) return cutBars(needs, 0.0, saw);   // every piece as ordered
    const auto bought = [](const std::vector<BarStock>& bars) {
        double length = 0.0;
        for (const BarStock& bar : bars) length += bar.length;
        return length;
    };
    double longest = 0.0;
    for (const BarNeed& each : needs)
        if (each.quantity > 0 && each.length <= sold.back()) longest = std::max(longest, each.length);
    // All of one length, of those the longest piece goes into.
    std::vector<BarStock> best;
    for (const double stock : sold) {
        if (stock < longest) continue;
        std::vector<BarStock> bars = cutBars(needs, stock, saw);
        if (best.empty() || bought(bars) < bought(best) - 0.5) best = std::move(bars);
    }
    // Or mixed: each next bar of the length that is filled best by what is still to be cut.
    std::vector<BarStock> mixed;
    std::vector<std::pair<std::string, double>> left;
    for (const BarNeed& each : needs)
        for (int i = 0; i < each.quantity; ++i)
            if (each.length > 0.0) left.push_back({each.name, each.length});
    std::stable_sort(left.begin(), left.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    while (!left.empty()) {
        std::vector<std::size_t> taken;
        BarStock next;
        double share = -1.0;
        for (const double stock : sold) {
            if (stock < left.front().second) continue;
            BarStock bar{stock, {}, stock};
            std::vector<std::size_t> of;
            for (std::size_t i = 0; i < left.size(); ++i)
                if (left[i].second <= bar.rest + 1e-6) bar.cuts.push_back(left[i]), bar.rest = std::max(0.0, bar.rest - left[i].second - saw), of.push_back(i);
            if (const double full = 1.0 - bar.rest / stock; full > share + 1e-9) share = full, next = std::move(bar), taken = std::move(of);
        }
        if (taken.empty()) next = cutBars({{left.front().first, left.front().second, 1}}, 0.0, saw).front(), taken = {0};
        for (std::size_t i = taken.size(); i-- > 0;) left.erase(left.begin() + static_cast<std::ptrdiff_t>(taken[i]));
        mixed.push_back(std::move(next));
    }
    if (bought(mixed) < bought(best) - 0.5) {
        std::stable_sort(mixed.begin(), mixed.end(), [](const BarStock& a, const BarStock& b) { return a.length > b.length; });
        return mixed;
    }
    return best;
}

Bill billOf(const TakeOff& t, const std::vector<BillLine>& more, const BillSettings& s) {
    Bill bill;
    bill.name = t.name, bill.pieces = t.pieces, bill.left = t.left;
    std::vector<BillLine> all;
    const auto add = [&](const std::string& kind, const std::string& name, double quantity, double net) { all.push_back({kind, name, std::round(quantity * 1000.0) / 1000.0, std::round(net * 1000.0) / 1000.0}); };
    for (const TakeOff::Profile& p : t.profiles) {
        Bill::Cutting best{p.name, p.mass, p.cold ? std::vector<BarStock>{} : cutBars(p.needs, s.stock)};
        if (p.cold)   // each as long as it is
            for (const BarNeed& need : p.needs)
                for (int i = 0; i < need.quantity; ++i) best.bars.push_back({need.length, {{need.name, need.length}}, 0.0});
        double least = 0.0;
        for (const BarStock& bar : best.bars) least += bar.length;
        add(p.cold ? "cold" : p.hollow ? "hollow" : "profiles", p.name, least / 1000.0 * p.mass, p.net);
        bill.cutting.push_back(std::move(best));
    }
    for (const BillLine& each : t.plates) add("plates", each.name, each.quantity * (1.0 + s.plates / 100.0), each.net > 0.0 ? each.net : each.quantity);
    for (const BillLine& each : t.others) add(each.kind, each.name, each.quantity, each.quantity);
    if (t.steel > 0.0) {
        add("workshop", "", t.steel - t.cold, t.steel - t.cold), add("assembly", "", t.steel, t.steel), add("transport", "", t.steel, t.steel);
        if (s.coating == 1) add("paint", "", t.surface, t.surface);
        if (s.coating == 2) add("galvanizing", "", t.steel - t.cold, t.steel - t.cold);
    }
    for (const BillLine& each : more) add(each.kind, each.name, each.quantity, each.net > 0.0 ? each.net : each.quantity);
    for (const BillKind& kind : billKinds())
        for (const BillLine& each : all)
            if (each.kind == kind.id) bill.lines.push_back(each);
    return bill;
}

BillSum billSum(const Bill& bill, const BillSettings& s) {
    BillSum sum;
    for (const BillLine& line : bill.lines) {
        const BillKind* kind = findBillKind(line.kind);
        if (kind == nullptr) continue;
        const auto price = s.prices.find(line.kind);
        if (price == s.prices.end() || price->second <= 0.0) {
            if (line.quantity > 0.0) ++sum.unpriced;
            continue;
        }
        // As a sheet shows it: each line to the cent.
        const double value = std::round(line.quantity * price->second * 100.0) / 100.0;
        sum.groups[kind->group] += value, sum.net += value;
    }
    sum.tax = std::round(sum.net * s.vat) / 100.0;
    sum.gross = sum.net + sum.tax;
    return sum;
}

}  // namespace ctrl3d::core
