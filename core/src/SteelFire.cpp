#include "ctrl3d/core/SteelFire.h"

#include "ctrl3d/core/SteelCold.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "ctrl3d/core/TubeJoint.h"

namespace ctrl3d::core {

namespace {

constexpr double kDensity = 7850.0;

double between(const std::vector<std::array<double, 2>>& table, double x) {
    if (x <= table.front()[0]) return table.front()[1];
    for (std::size_t i = 1; i < table.size(); ++i)
        if (x <= table[i][0]) return table[i - 1][1] + (table[i][1] - table[i - 1][1]) * (x - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
    return table.back()[1];
}

bool isI(ToolboxKind kind) {
    return kind == ToolboxKind::IBeam || kind == ToolboxKind::IBeamN || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB || kind == ToolboxKind::WideBeamM;
}
bool isChannel(ToolboxKind kind) { return kind == ToolboxKind::Channel || kind == ToolboxKind::ChannelN; }
bool isAngle(ToolboxKind kind) { return kind == ToolboxKind::EqualAngle || kind == ToolboxKind::UnequalAngle; }

// 4.2.2: the classes with ε for what the stiffness loses more than the strength; 4 or not is what counts.
int fireClass(const FireMember& m, double fy, double area, double axial) {
    const double eps = 0.85 * std::sqrt(235.0 / fy);
    if (isI(m.kind) || isChannel(m.kind)) {
        const auto d = rolledDimensions(m.kind, m.size);
        if (!d) return 1;
        const double outstand = isI(m.kind) ? (d->b - d->tw - 2.0 * d->r) / 2.0 : d->b - d->tw - d->r;
        if (outstand / d->tf > 14.0 * eps) return 4;
        // Between pure bending and pure compression by the stress at its far edge.
        const double psi = std::min(-1.0 + 2.0 * std::max(axial, 0.0) * 1000.0 / (area * fy), 1.0);
        const double most = psi > -1.0 ? 42.0 * eps / (0.67 + 0.33 * psi) : 124.0 * eps;
        return (d->h - 2.0 * d->tf - 2.0 * d->r) / d->tw > most ? 4 : 1;
    }
    if (isColdFormed(m.kind)) return 4;
    if (const auto t = tubeSize(m.kind, m.size)) {
        if (t->round) return t->h / t->t > 90.0 * eps * eps ? 4 : 1;
        return (std::max(t->h, t->b) - 3.0 * t->t) / t->t > 42.0 * eps && axial > 0.0 ? 4 : 1;
    }
    return 1;
}

}  // namespace

const FireMaterial* fireMaterial(FireProtection protection) {
    // ECCS No. 89: dry values of the generic kinds; a product's own are better.
    static const FireMaterial gypsum{0.20, 1700.0, 800.0, true, {12.5, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0}};
    static const FireMaterial silicate{0.15, 1200.0, 600.0, true, {10.0, 12.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0}};
    static const FireMaterial spray{0.12, 1200.0, 300.0, false, {10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0, 70.0}};
    switch (protection) {
        case FireProtection::Gypsum: return &gypsum;
        case FireProtection::Silicate: return &silicate;
        case FireProtection::Spray: return &spray;
        default: return nullptr;
    }
}

double fireGas(double minutes) { return 20.0 + 345.0 * std::log10(8.0 * std::max(minutes, 0.0) + 1.0); }

FireReduction fireReduction(double steel) {
    static const std::vector<std::array<double, 2>> ky = {{400, 1.0}, {500, 0.78}, {600, 0.47}, {700, 0.23}, {800, 0.11}, {900, 0.06}, {1000, 0.04}, {1100, 0.02}, {1200, 0.0}};
    static const std::vector<std::array<double, 2>> kE = {{100, 1.0}, {200, 0.9}, {300, 0.8}, {400, 0.7}, {500, 0.6}, {600, 0.31}, {700, 0.13}, {800, 0.09}, {900, 0.0675}, {1000, 0.045}, {1100, 0.0225}, {1200, 0.0}};
    static const std::vector<std::array<double, 2>> kb = {{20, 1.0}, {100, 0.968}, {150, 0.952}, {200, 0.935}, {300, 0.903}, {400, 0.775}, {500, 0.550}, {600, 0.220}, {700, 0.100}, {800, 0.067}, {900, 0.033}, {1000, 0.0}};
    return {between(ky, steel), between(kE, steel), between(kb, steel)};
}

double steelHeat(double t) {
    if (t < 600.0) return 425.0 + 0.773 * t - 1.69e-3 * t * t + 2.22e-6 * t * t * t;
    if (t < 735.0) return 666.0 + 13002.0 / (738.0 - t);
    if (t < 900.0) return 545.0 + 17820.0 / (t - 731.0);
    return 650.0;
}

std::optional<FireShape> fireShape(ToolboxKind kind, const std::string& size) {
    const auto v = toolboxSection(kind, size);
    if (!v || v->area <= 0.0) return std::nullopt;
    FireShape s;
    s.factor = v->surface / (v->area * 1e-6);
    if (const auto d = rolledDimensions(kind, size)) s.box = 2.0 * (d->h + d->b) / v->area * 1000.0;
    else s.box = s.factor;
    s.box = std::min(s.box, s.factor);
    // Under the standard fire a box's surface sees it, an I section 0.9 of that.
    s.shadow = isI(kind) ? 0.9 * s.box / s.factor : isChannel(kind) || isAngle(kind) || isColdFormed(kind) ? s.box / s.factor : 1.0;
    return s;
}

namespace {
// How hot it is after 'minutes', and in 'when' the minutes until it is as hot as 'stop'.
double heated(const FireShape& shape, double minutes, double stop = 1e9, double* when = nullptr) {
    const double step = 2.0;
    double steel = 20.0;
    for (double t = step; t <= minutes * 60.0 + 1e-6; t += step) {
        if (steel > stop) {
            if (when != nullptr) *when = std::max(t - 2.0 * step, 0.0) / 60.0;
            return steel;
        }
        const double gas = fireGas((t - step / 2.0) / 60.0);
        const double flow = 25.0 * (gas - steel) + 0.7 * 5.67e-8 * (std::pow(gas + 273.0, 4.0) - std::pow(steel + 273.0, 4.0));
        steel += shape.shadow * shape.factor / (steelHeat(steel) * kDensity) * flow * step;
    }
    if (when != nullptr) *when = minutes;
    return steel;
}
}  // namespace

double bareSteel(const FireShape& shape, double minutes) { return heated(shape, minutes); }

double protectedSteel(const FireShape& shape, const FireMaterial& m, double thickness, double minutes) {
    const double step = 10.0, dp = thickness / 1000.0, factor = m.box ? shape.box : shape.factor;
    double steel = 20.0;
    for (double t = step; t <= minutes * 60.0 + 1e-6; t += step) {
        const double gas = fireGas(t / 60.0), rise = gas - fireGas((t - step) / 60.0), ca = steelHeat(steel);
        const double store = m.heat * m.density / (ca * kDensity) * dp * factor;
        const double more = m.conductivity * factor / dp / (ca * kDensity) * (gas - steel) / (1.0 + store / 3.0) * step - (std::exp(store / 10.0) - 1.0) * rise;
        steel += std::max(more, 0.0);
    }
    return steel;
}

double criticalSteel(const FireMember& m, double reduction, int* sectionClass) {
    const SteelGrade* grade = findSteelGrade(m.grade);
    const auto v = toolboxSection(m.kind, m.size);
    if (grade == nullptr || !v || m.use <= 0.0) return 1200.0;
    const double fy = grade->fy40, eta = reduction;
    const int cls = fireClass(m, fy, v->area, reduction * m.axial);
    if (sectionClass != nullptr) *sectionClass = cls;
    const double imperfect = 0.65 * std::sqrt(235.0 / fy);
    // The use it has at this temperature: what it takes then against what it took cold.
    const auto useAt = [&](double steel) {
        const FireReduction k = fireReduction(steel);
        if (k.ky <= 0.0 || k.kE <= 0.0) return 99.0;
        double left = k.ky;
        for (const FireMember::Way& way : m.ways) {
            const double slender = way.slenderness * std::sqrt(k.ky / k.kE), phi = 0.5 * (1.0 + imperfect * slender + slender * slender);
            const double chi = std::min(1.0, 1.0 / (phi + std::sqrt(std::max(phi * phi - slender * slender, 0.0))));
            left = std::min(left, chi * k.ky / std::max(way.chi, 0.01));
        }
        double use = eta * m.use / left;
        if (m.alphaCr > 1.0) {
            // The frame sways further as it softens, less with fewer loads.
            const double hot = m.alphaCr * k.kE / eta;
            if (hot <= 1.01) return 99.0;
            use *= std::max(1.0, (1.0 - 1.0 / m.alphaCr) / (1.0 - 1.0 / hot));
        }
        if (m.joint > 0.0) use = std::max(use, eta * m.joint / std::max(k.kb, 0.001));
        return use;
    };
    if (useAt(20.0) > 1.0) return 20.0;
    double low = 20.0, high = 1200.0;
    for (int i = 0; i < 40; ++i) {
        const double middle = (low + high) / 2.0;
        (useAt(middle) <= 1.0 ? low : high) = middle;
    }
    return cls == 4 ? std::min(low, 350.0) : low;   // 4.2.3.6
}

std::optional<FireCheck> checkFire(const FireDesign& f, const FireMember& m) {
    const auto shape = fireShape(m.kind, m.size);
    if (!shape || f.minutes <= 0 || f.reduction <= 0.0 || f.reduction > 1.0) return std::nullopt;
    FireCheck c;
    c.name = m.name, c.shape = *shape, c.load = f.reduction * m.use;
    c.critical = criticalSteel(m, f.reduction, &c.sectionClass);
    c.bare = bareSteel(*shape, f.minutes);
    heated(*shape, 240.0, c.critical, &c.lasts);
    c.reached = c.bare;
    if (c.bare > c.critical && c.critical > 20.0) {
        if (f.protection == FireProtection::Paint) {
            c.painted = true, c.reached = c.critical;
        } else if (const FireMaterial* material = fireMaterial(f.protection)) {
            for (const double thickness : material->thickness) {
                c.thickness = thickness, c.reached = protectedSteel(*shape, *material, thickness, f.minutes);
                if (c.reached <= c.critical) break;
            }
        }
    }
    // The paints are approved from 350 °C on (EN 13381-8).
    c.use = c.critical <= 20.0 ? 99.0 : c.painted ? 350.0 / c.critical : c.reached / c.critical;
    return c;
}

}  // namespace ctrl3d::core
