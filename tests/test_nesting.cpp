#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>

#include "ctrl3d/core/Nesting.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

Loop rectangle(double x0, double y0, double x1, double y1) {
    Loop loop;
    loop.points = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
    return loop;
}

Loop circle(double x, double y, double r) {
    Loop loop;
    loop.isCircle = true;
    loop.center = {x, y};
    loop.radius = r;
    return loop;
}

NestPart plate(const std::string& name, double w, double h, int quantity) {
    NestPart part;
    part.name = name;
    part.drawing.outlines = {rectangle(0.0, 0.0, w, h)};
    part.quantity = quantity;
    return part;
}

// No two placed parts' boxes come closer than the gap, and all lie in the margin.
void checkApart(const std::vector<NestPart>& parts, const NestResult& result, const NestStock& stock, const NestSettings& settings) {
    for (const NestedSheet& sheet : result.sheets) {
        std::vector<std::array<double, 4>> boxes;
        for (const NestPlacement& placement : sheet.placements) {
            const FlatDrawing drawing = placedDrawing(parts[placement.part], placement);
            double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
            for (const Point2& p : outline(drawing.outlines.front(), 0.05)) {
                x0 = std::min(x0, p.x);
                y0 = std::min(y0, p.y);
                x1 = std::max(x1, p.x);
                y1 = std::max(y1, p.y);
            }
            CHECK(x0 >= settings.margin - 1e-6);
            CHECK(y0 >= settings.margin - 1e-6);
            CHECK(x1 <= stock.width - settings.margin + 1e-6);
            CHECK(y1 <= stock.height - settings.margin + 1e-6);
            boxes.push_back({x0, y0, x1, y1});
        }
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            for (std::size_t j = 0; j < i; ++j) {
                const double dx = std::max(boxes[j][0] - boxes[i][2], boxes[i][0] - boxes[j][2]);
                const double dy = std::max(boxes[j][1] - boxes[i][3], boxes[i][1] - boxes[j][3]);
                CHECK(std::max(dx, dy) >= settings.gap - 1e-6);
            }
        }
    }
}

}  // namespace

TEST_CASE("Plates are nested on as few sheets as they need, apart by the gap") {
    std::vector<NestPart> parts{plate("A", 400.0, 200.0, 20), plate("B", 150.0, 100.0, 30)};
    const NestStock stock{"3000x1500", 3000.0, 1500.0, 0};
    NestSettings settings;
    settings.gap = 5.0;
    settings.margin = 10.0;
    settings.seconds = 0.3;
    const NestResult result = nest(parts, {stock}, settings);
    CHECK(result.unplaced.empty());
    REQUIRE(result.sheets.size() == 1);
    CHECK(result.sheets[0].placements.size() == 50);
    // 20 * 0.08 + 30 * 0.015 m2 = 2.05 m2 of 4.5.
    CHECK(result.sheets[0].partArea == Approx(2.05e6));
    CHECK(result.utilisation == Approx(2.05 / 4.5).epsilon(1e-6));
    // Packed from the left: the rest of the sheet is one piece at its right.
    CHECK(result.sheets[0].usedLength < 2000.0);
    CHECK(result.pierces == 50);
    CHECK(result.cutLength == Approx(20 * 1200.0 + 30 * 500.0));
    checkApart(parts, result, stock, settings);
}

TEST_CASE("A part too big for every sheet is left over; a short stock opens the next kind") {
    std::vector<NestPart> parts{plate("big", 4000.0, 100.0, 1), plate("C", 900.0, 900.0, 3)};
    NestSettings settings;
    settings.seconds = 0.1;
    const NestResult result = nest(parts, {{"small", 1000.0, 1000.0, 1}, {"large", 2000.0, 1000.0, 0}}, settings);
    REQUIRE(result.unplaced.size() == 1);
    CHECK(result.unplaced[0] == 0);
    REQUIRE(result.sheets.size() == 2);
    CHECK(result.sheets[0].stock == 0);
    CHECK(result.sheets[1].stock == 1);
    CHECK(result.sheets[0].placements.size() == 1);
    CHECK(result.sheets[1].placements.size() == 2);
}

TEST_CASE("Small parts go into the holes of big ones, and parts turn to fit") {
    NestPart frame;
    frame.name = "frame";
    frame.drawing.outlines = {rectangle(0.0, 0.0, 300.0, 300.0), rectangle(20.0, 20.0, 280.0, 280.0)};
    frame.quantity = 1;
    NestPart washer;
    washer.name = "washer";
    washer.drawing.outlines = {circle(0.0, 0.0, 30.0), circle(0.0, 0.0, 10.0)};
    washer.quantity = 9;
    std::vector<NestPart> parts{frame, washer};
    // A sheet just big enough for the frame: the washers can only be inside it.
    const NestStock stock{"plate", 330.0, 330.0, 1};
    NestSettings settings;
    settings.gap = 4.0;
    settings.margin = 10.0;
    settings.seconds = 0.2;
    const NestResult result = nest(parts, {stock}, settings);
    CHECK(result.unplaced.empty());
    REQUIRE(result.sheets.size() == 1);
    CHECK(result.sheets[0].placements.size() == 10);

    // A long strip fits a narrow sheet only turned.
    std::vector<NestPart> strip{plate("strip", 100.0, 900.0, 1)};
    const NestResult turned = nest(strip, {{"narrow", 1000.0, 200.0, 0}}, settings);
    REQUIRE(turned.sheets.size() == 1);
    CHECK(std::fmod(std::abs(turned.sheets[0].placements[0].angle), 180.0) == Approx(90.0));
    const FlatDrawing placed = placedDrawing(strip[0], turned.sheets[0].placements[0]);
    double low = 1e300;
    for (const Point2& p : placed.outlines.front().points) {
        low = std::min(low, p.y);
    }
    CHECK(low >= 10.0 - 1e-6);
}

TEST_CASE("Nesting a hundred parts is quick") {
    NestPart bracket;
    bracket.name = "L";
    Loop l;
    l.points = {{0, 0}, {120, 0}, {120, 30}, {30, 30}, {30, 80}, {0, 80}};
    bracket.drawing.outlines = {l, circle(15, 15, 5)};
    bracket.quantity = 100;
    NestSettings settings;
    settings.seconds = 0.0;
    const auto start = std::chrono::steady_clock::now();
    const NestResult result = nest({bracket}, {{"2500x1250", 2500.0, 1250.0, 0}}, settings);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    CHECK(result.unplaced.empty());
    CHECK(result.sheets.size() == 1);
    CHECK(took < 5.0);
    WARN("100 L brackets nested in " << took << " s, " << result.utilisation * 100.0 << " % of the sheet");
}
