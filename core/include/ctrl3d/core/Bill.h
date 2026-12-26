#pragma once

// What a steel structure takes and what that costs at the user's own prices: the kinds of things it
// is made of, bars cut out of the lengths they are sold in, the sums.

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace ctrl3d::core {

// A kind of thing with a price of its own.
struct BillKind {
    const char* id;             // "profiles"
    const char* label;          // English
    const char* unit;           // "kg"
    const char* group;          // English: "Steel"
};
const std::vector<BillKind>& billKinds();
const BillKind* findBillKind(const std::string& id);

struct BillLine {
    std::string kind, name;     // a BillKind's id; which one of it ("IPE 360 S235"), empty: all of it
    double quantity = 0.0;      // in the kind's unit, as it is bought
    double net = 0.0;           // of that in the structure (0: the same)
};

// Bars cut out of the lengths they are sold in.
struct BarNeed {
    std::string name;           // of the piece
    double length = 0.0;        // mm
    int quantity = 1;
};
struct BarStock {
    double length = 0.0;        // mm of the bar bought: the stock's, or a piece's own that is longer
    std::vector<std::pair<std::string, double>> cuts;
    double rest = 0.0;          // mm left
};
// The longest first, each where it leaves least: 'saw' mm go with every cut.
std::vector<BarStock> cutBars(const std::vector<BarNeed>& needs, double stock, double saw = 5.0);
// Out of several lengths they are sold in: all of the one that wastes least, or mixed when that is less still.
std::vector<BarStock> cutBars(const std::vector<BarNeed>& needs, const std::vector<double>& stocks, double saw = 5.0);

// What was counted in a model, before it is known how it is bought.
struct TakeOff {
    std::string name;
    struct Profile {
        std::string name;       // "IPE 360 S235"
        double mass = 0.0;      // kg/m
        bool hollow = false;
        bool cold = false;      // rolled to length and galvanized by its maker
        std::vector<BarNeed> needs;
        double net = 0.0;       // kg
    };
    std::vector<Profile> profiles;
    std::vector<BillLine> plates, others;   // a plate: as thick as it is sold, net as it is drawn
    double steel = 0.0, surface = 0.0;      // kg of bars and plates, m² to paint
    double cold = 0.0;                      // kg of it that comes from its maker as it is put up
    struct Piece {
        std::string name, what;    // "IPE 360 rafter 1", a kind's id
        int quantity = 0;
        double each = 0.0;         // in the kind's unit
    };
    std::vector<Piece> pieces;
    std::vector<std::string> left;  // what is not counted, and why (English)
};

struct Bill {
    std::string name;
    std::vector<BillLine> lines;
    // Every profile's bars as they are cut, and every piece of the structure.
    struct Cutting {
        std::string profile;    // "IPE 360 S235"
        double mass = 0.0;      // kg/m
        std::vector<BarStock> bars;
    };
    std::vector<Cutting> cutting;
    std::vector<TakeOff::Piece> pieces;
    std::vector<std::string> left;
};

struct BillSettings {
    std::map<std::string, double> prices;   // of a unit, by the kind's id; none: 0
    std::string currency = "EUR";
    double vat = 23.0;                       // %
    std::vector<double> stock = {6000.0, 12000.0, 15000.0, 18000.0};   // mm, the bars as they are sold: each profile in the one that wastes least
    double plates = 15.0;                    // % more plate than the pieces weigh
    int coating = 1;                         // 0 none, 1 painted, 2 hot-dip galvanized
};
// 'more' is what the study adds to what its model holds.
Bill billOf(const TakeOff& counted, const std::vector<BillLine>& more, const BillSettings& settings);
struct BillSum {
    std::map<std::string, double> groups;   // English group: without tax
    double net = 0.0, tax = 0.0, gross = 0.0;
    int unpriced = 0;                        // lines whose kind has no price yet
};
BillSum billSum(const Bill& bill, const BillSettings& settings);

}  // namespace ctrl3d::core
