#include "ctrl3d/core/SteelActions.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "ctrl3d/core/SteelFrame.h"

namespace ctrl3d::core {

double SnowDrift::at(double x) const { return x >= length ? least : most + (least - most) * std::max(x, 0.0) / length; }

double SnowDrift::mean(double from, double to) const {
    if (to <= from) return at(from);
    const auto under = [&](double x) {   // the sum of μ from the building to x
        const double in = std::clamp(x, 0.0, length);
        return in * (most + at(in)) / 2.0 + std::max(x - length, 0.0) * least;
    };
    return (under(to) - under(from)) / (to - from);
}

SnowDrift snowDrift(const HigherBuilding& b, double own, double slope, double sk) {
    SnowDrift out;
    out.least = out.most = snowShape(slope);
    if (b.where <= 0 || b.rise <= 0.0 || sk <= 0.0) return out;
    const double h = b.rise / 1000.0;
    out.length = std::clamp(2.0 * h, 5.0, 15.0) * 1000.0;
    // Over 15° the snow of the higher roof slides down: half of what lies on its near slope, as a triangle.
    if (b.slope > 15.0) out.slid = snowShape(b.slope) * b.width / 2.0 / out.length;
    out.blown = std::clamp(std::min((b.width + own) / (2.0 * b.rise), 2.0 * h / sk), 0.8, 4.0);
    out.most = std::max(out.least, out.slid + out.blown);
    return out;
}

double QuakeSpectrum::design(double T) const {
    const double low = 0.2 * ag, top = ag * S * 2.5 / q;
    if (T < TB) return ag * S * (2.0 / 3.0 + T / TB * (2.5 / q - 2.0 / 3.0));
    if (T <= TC) return top;
    if (T <= TD) return std::max(low, top * TC / T);
    return std::max(low, top * TC * TD / (T * T));
}
double QuakeSpectrum::plateau() const { return ag * S * 2.5 / q; }

QuakeSpectrum quakeSpectrum(const Earthquake& e) {
    static const std::array<std::array<std::array<double, 4>, 5>, 2> table = {{{{{1.0, 0.15, 0.4, 2.0}, {1.2, 0.15, 0.5, 2.0}, {1.15, 0.20, 0.6, 2.0}, {1.35, 0.20, 0.8, 2.0}, {1.4, 0.15, 0.5, 2.0}}},
                                                                              {{{1.0, 0.05, 0.25, 1.2}, {1.35, 0.05, 0.25, 1.2}, {1.5, 0.10, 0.25, 1.2}, {1.8, 0.10, 0.30, 1.2}, {1.6, 0.05, 0.25, 1.2}}}}};
    static const std::array<double, 4> importance = {0.8, 1.0, 1.2, 1.4};
    const auto& row = table[static_cast<std::size_t>(std::clamp(e.spectrum, 0, 1))][static_cast<std::size_t>(std::clamp(e.soil, 0, 4))];
    QuakeSpectrum out{row[0], row[1], row[2], row[3], 0.0, importance[static_cast<std::size_t>(std::clamp(e.importance, 0, 3))], std::max(e.q, 1.0)};
    out.ag = out.importance * std::max(e.ground, 0.0);
    return out;
}

VehicleForce vehicleForce(int vehicle) {
    // A forklift: five times what it weighs with its load (EN 1991-1-7 4.4, EN 1991-1-1 Table 6.5); the others Table 4.1.
    static const std::array<double, 6> weighs = {21.0 + 10.0, 31.0 + 15.0, 44.0 + 25.0, 60.0 + 40.0, 90.0 + 60.0, 110.0 + 80.0};
    if (vehicle >= 1 && vehicle <= 6) return {5.0 * weighs[static_cast<std::size_t>(vehicle - 1)], 750.0};
    if (vehicle == 7) return {50.0, 500.0};
    if (vehicle == 8) return {150.0, 1250.0};
    if (vehicle == 9) return {500.0, 1250.0};
    return {};
}

}  // namespace ctrl3d::core
