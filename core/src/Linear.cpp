// Linear motion: profile rail guides and ball screws - their sizes and load ratings, the checks of
// their life (ISO 14728-1, ISO 3408-5), critical speed and buckling, and a whole linear axis laid out.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string num(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.6g", v);
    return buffer;
}

}  // namespace

const std::vector<LinearGuideSize>& linearGuideSizes() {
    // size, rail W, H, pitch, hole, counterbore, its depth, bolt; carriage H narrow, H flange, H1;
    // W narrow, W flange, L; B, C narrow; B, C flanged; threads; C, C0 kN; MR, MP kNm; kg, kg/m.
    static const std::vector<LinearGuideSize> sizes = {
        {15, 15, 15, 60, 4.5, 7.5, 5.3, "M4x16", 28, 24, 4.3, 34, 47, 61.4, 26, 26, 38, 30, "M4", "M5", 11.38, 16.97, 0.12, 0.10, 0.18, 1.45},
        {20, 20, 17.5, 60, 6, 9.5, 8.5, "M5x16", 30, 30, 4.6, 44, 63, 77.5, 32, 36, 53, 40, "M5", "M6", 17.75, 27.76, 0.27, 0.20, 0.30, 2.21},
        {25, 23, 22, 60, 7, 11, 9, "M6x20", 40, 36, 5.5, 48, 70, 84, 35, 35, 57, 45, "M6", "M8", 26.48, 36.49, 0.42, 0.33, 0.51, 3.21},
        {30, 28, 26, 80, 9, 14, 12, "M8x25", 45, 42, 6, 60, 90, 97.4, 40, 40, 72, 52, "M8", "M10", 38.74, 52.19, 0.66, 0.53, 0.88, 4.47},
        {35, 34, 29, 80, 9, 14, 12, "M8x25", 55, 48, 7.5, 70, 100, 112.4, 50, 50, 82, 62, "M8", "M10", 49.52, 69.16, 1.16, 0.81, 1.45, 6.30},
        {45, 45, 38, 105, 14, 20, 17, "M12x35", 70, 60, 9.5, 86, 120, 139.4, 60, 60, 100, 80, "M10", "M12", 77.57, 105.24, 2.17, 1.40, 2.73, 10.41},
    };
    return sizes;
}

const LinearGuideSize* linearGuideSize(int size) {
    for (const LinearGuideSize& s : linearGuideSizes()) {
        if (s.size == size) return &s;
    }
    return nullptr;
}

const std::vector<BallScrewSize>& ballScrewSizes() {
    // d0, leads; nut D, flange D1, flange T, bolt circle, nut L (5 mm lead), bolt hole; Ca, C0a kN; support.
    static const std::vector<BallScrewSize> sizes = {
        {12, {4, 5, 10}, 24, 40, 10, 32, 40, 4.5, 4.5, 6.6, 10},
        {16, {5, 10, 16}, 28, 48, 10, 38, 42, 5.5, 9.3, 13.1, 12},
        {20, {5, 10, 20}, 36, 58, 10, 47, 42, 6.6, 10.4, 16.9, 15},
        {25, {5, 10, 25}, 40, 62, 10, 51, 42, 6.6, 11.4, 21.7, 20},
        {32, {5, 10, 32}, 50, 80, 12, 65, 55, 9, 20.1, 42.5, 25},
        {40, {5, 10, 40}, 63, 93, 14, 78, 55, 11, 22.0, 55.0, 30},
    };
    return sizes;
}

const BallScrewSize* ballScrewSize(double diameter) {
    for (const BallScrewSize& s : ballScrewSizes()) {
        if (std::fabs(s.diameter - diameter) < 0.01) return &s;
    }
    return nullptr;
}

std::pair<double, double> ballScrewRatings(const BallScrewSize& size, double lead) {
    if (lead >= 15.0) return {size.dynamic * 1.15, size.staticLoad * 1.2};
    if (lead >= 8.0) return {size.dynamic * 1.3, size.staticLoad * 1.4};
    return {size.dynamic, size.staticLoad};
}

const std::vector<ScrewSupportSize>& screwSupportSizes() {
    // journal, fixed (BK) length, floating (BF) length, width, height, centre height, bolt spacing, bolt hole, drive journal.
    static const std::vector<ScrewSupportSize> sizes = {
        {10, 25, 20, 60, 39, 22, 46, 5.5, 8},  {12, 25, 20, 60, 43, 25, 46, 5.5, 10}, {15, 27, 20, 70, 48, 28, 54, 5.5, 12},
        {20, 35, 20, 88, 60, 34, 70, 6.6, 15}, {25, 42, 30, 106, 80, 48, 85, 9, 20},  {30, 45, 32, 128, 89, 51, 102, 11, 25},
    };
    return sizes;
}

const ScrewSupportSize* screwSupportSize(int size) {
    for (const ScrewSupportSize& s : screwSupportSizes()) {
        if (s.size == size) return &s;
    }
    return nullptr;
}

LinearGuideResult linearGuideCheck(const LinearGuideInput& in) {
    LinearGuideResult out;
    const LinearGuideSize* g = linearGuideSize(in.size);
    if (g == nullptr) {
        out.warnings.push_back("no guide of size " + std::to_string(in.size));
        return out;
    }
    const int rails = std::max(1, in.rails), cars = std::max(1, in.carriages);
    const double c = g->dynamic * 1000.0 * (in.longCarriage ? 1.21 : 1.0);
    const double c0 = g->staticLoad * 1000.0 * (in.longCarriage ? 1.3 : 1.0);
    // A stiff table on its carriages: the load shared out as on a plate on points, by their
    // distance from the middle along and across.
    std::vector<std::pair<double, double>> at;  // along, across
    for (int r = 0; r < rails; ++r) {
        const double across = rails == 1 ? 0.0 : (r - (rails - 1) / 2.0) * in.railSpacing / std::max(1, rails - 1) * (rails - 1);
        for (int k = 0; k < cars; ++k) at.push_back({(k - (cars - 1) / 2.0) * in.carriageSpacing, rails == 1 ? 0.0 : across});
    }
    double sxx = 0.0, szz = 0.0;
    for (const auto& [x, z] : at) sxx += x * x, szz += z * z;
    for (const auto& [x, z] : at) {
        double p = in.load / static_cast<double>(at.size());
        if (sxx > 1e-9) p += in.load * in.atAlong * x / sxx;
        if (szz > 1e-9) p += in.load * in.atAcross * z / szz;
        out.loads.push_back(p);
        out.maxLoad = std::max(out.maxLoad, std::fabs(p));
    }
    // On one rail the offset across is a moment its carriages carry.
    if (rails == 1) {
        out.rollMoment = in.load * std::fabs(in.atAcross) / 1000.0;
        const double mr = g->rollMoment * 1000.0 * (in.longCarriage ? 1.3 : 1.0) * cars;
        if (out.rollMoment > 0.0 && mr / out.rollMoment < 2.0) {
            out.warnings.push_back("the roll moment " + num(std::round(out.rollMoment)) + " Nm is near the carriages' " + num(std::round(mr)) +
                                   " Nm: a second rail, or the load over the rail");
        }
        // An equivalent load for the life: the moment as a load at the carriage's width.
        out.maxLoad += out.rollMoment * 1000.0 / (g->widthNarrow / 2.0) / cars;
    }
    if (out.maxLoad <= 0.0) {
        out.life = 1e9;
        out.hours = 1e9;
        out.staticSafety = 1e9;
        return out;
    }
    out.life = std::pow(c / (in.loadFactor * out.maxLoad), 3.0) * 50.0;
    const double perHour = 2.0 * in.stroke * in.cyclesPerMinute * 60.0 / 1.0e6;  // km
    out.hours = perHour > 0.0 ? out.life / perHour : 1e9;
    out.staticSafety = c0 / out.maxLoad;
    if (out.staticSafety < 2.0) {
        out.warnings.push_back("static safety " + num(std::round(out.staticSafety * 10.0) / 10.0) +
                               " under 2 (3 with shocks): a bigger size or more carriages");
    }
    if (in.loadFactor > 0.0 && out.hours < 20000.0) {
        out.warnings.push_back("life " + num(std::round(out.hours)) + " h under 20000 h");
    }
    return out;
}

BallScrewResult ballScrewCheck(const BallScrewInput& in) {
    BallScrewResult out;
    const BallScrewSize* s = ballScrewSize(in.diameter);
    if (s == nullptr || in.lead <= 0.0) {
        out.warnings.push_back("no ball screw of diameter " + num(in.diameter));
        return out;
    }
    const auto [ca, c0a] = ballScrewRatings(*s, in.lead);
    out.rpm = in.speed * 60000.0 / in.lead;
    out.torque = in.axialLoad * in.lead / 1000.0 / (2.0 * kPi * std::max(0.1, in.efficiency));
    out.power = out.torque * out.rpm * 2.0 * kPi / 60.0;
    if (in.axialLoad > 0.0) {
        out.life = std::pow(ca * 1000.0 / (in.loadFactor * in.axialLoad), 3.0) * 1.0e6;
        const double turnsPerHour = 2.0 * in.stroke / in.lead * in.cyclesPerMinute * 60.0;
        out.hours = turnsPerHour > 0.0 ? out.life / turnsPerHour : 1e9;
    } else {
        out.life = out.hours = 1e9;
    }
    // The root diameter: the shaft under the ball track.
    const double ball = std::min(0.6 * in.lead, 0.2 * in.diameter + 1.0);
    out.rootDiameter = in.diameter - 1.05 * ball;
    // Critical speed and buckling by the span and how it is held (factors of the usual tables).
    double f = 15.1, m = 10.2;
    if (in.mounting == "fixed-fixed") f = 21.9, m = 20.3;
    else if (in.mounting == "supported-supported") f = 9.7, m = 5.1;
    else if (in.mounting == "fixed-free") f = 3.4, m = 1.3;
    const double span = std::max(1.0, in.span);
    out.criticalSpeed = f * out.rootDiameter / (span * span) * 1.0e7;
    out.allowedSpeed = 0.8 * out.criticalSpeed;
    out.bucklingLoad = m * std::pow(out.rootDiameter, 4.0) / (span * span) * 1.0e4;
    out.allowedLoad = 0.5 * out.bucklingLoad;
    if (out.rpm > out.allowedSpeed) {
        out.warnings.push_back("screw speed " + num(std::round(out.rpm)) + " min-1 over the allowed " + num(std::round(out.allowedSpeed)) +
                               " (80 % of critical): a longer lead, a thicker screw or both ends fixed");
    }
    if (s->diameter * out.rpm > 70000.0) {
        out.warnings.push_back("d0 x n = " + num(std::round(s->diameter * out.rpm)) + " over 70000: a longer lead");
    }
    if (in.axialLoad > out.allowedLoad) {
        out.warnings.push_back("axial load " + num(std::round(in.axialLoad)) + " N over the allowed " + num(std::round(out.allowedLoad)) + " N (buckling)");
    }
    if (in.axialLoad > 0.0 && c0a * 1000.0 / in.axialLoad < 2.0) out.warnings.push_back("static safety of the nut under 2");
    return out;
}

LinearAxisPlan planLinearAxis(const LinearAxisSpec& spec) {
    LinearAxisPlan out;
    RoutePlan& plan = out.plan;
    const LinearGuideSize* g = linearGuideSize(spec.size);
    if (g == nullptr) {
        plan.problems.push_back("no guide of size " + std::to_string(spec.size));
        return out;
    }
    const double screwD = spec.screw > 0.0 ? spec.screw
                          : spec.size <= 15 ? 12.0
                          : spec.size <= 20 ? 16.0
                          : spec.size <= 25 ? 20.0
                          : spec.size <= 30 ? 25.0
                          : spec.size <= 35 ? 32.0
                                            : 40.0;
    const BallScrewSize* bs = ballScrewSize(screwD);
    if (bs == nullptr) {
        plan.problems.push_back("no ball screw of diameter " + num(screwD));
        return out;
    }
    double lead = spec.lead;
    if (std::find(bs->leads.begin(), bs->leads.end(), lead) == bs->leads.end()) lead = bs->leads.front();
    const ScrewSupportSize* sup = screwSupportSize(bs->support);
    if (sup == nullptr) return out;
    const bool flange = spec.carriage != "narrow";
    const double blockW = flange ? g->widthFlange : g->widthNarrow;
    const double blockH = flange ? g->heightFlange : g->heightNarrow;
    const double blockL = g->length * (spec.longCarriage ? 1.3 : 1.0);
    const int rails = std::clamp(spec.rails, 1, 2), cars = std::clamp(spec.carriages, 1, 4);
    const double railSpacing = spec.railSpacing > 0.0 ? spec.railSpacing : std::max(3.0 * blockW, sup->width + blockW + 20.0);
    const double carriageSpacing = cars == 1 ? 0.0 : spec.carriageSpacing > 0.0 ? spec.carriageSpacing : std::round(1.5 * blockL);
    const double nutL = bs->nutLength + 1.6 * (lead - 5.0) * (lead > 5.0 ? 1.0 : 0.0);
    // Heights: the screw's axis at its supports' centre; the rails raised on spacers until the nut's
    // flange clears the table.
    const double hs = sup->centre;
    out.raise = std::max(0.0, std::ceil(hs + bs->flangeDiameter / 2.0 + 5.0 - blockH));
    const double tableT = std::max(12.0, std::round(spec.size * 0.75));
    const double tableBottom = out.raise + blockH;
    out.height = tableBottom + tableT;
    // Along: the fixed support from x = 0, the thread past it, the floating support at its end.
    const double driveL = 2.0 * sup->drive + 5.0, journal = sup->fixedLength + 15.0, floatJournal = sup->floatingLength + 10.0;
    const double thread = std::ceil(spec.stroke + nutL + 20.0 + 40.0);
    const double screw0 = -5.0 - driveL;
    out.screwLength = driveL + journal + thread + floatJournal;
    const double threadStart = screw0 + driveL + journal;
    const double floatAt = threadStart + thread + 5.0;
    out.span = floatAt + sup->floatingLength / 2.0 - sup->fixedLength / 2.0;
    const double nut0 = threadStart + 20.0;  // the nut's back at the start of its stroke
    const double bracketT = 20.0;
    const double centre0 = nut0 + nutL + bracketT / 2.0;  // the table's middle over the bracket
    const double carSpan = carriageSpacing * (cars - 1) + blockL;
    const double rail0 = centre0 - carSpan / 2.0 - 20.0;
    out.railLength = std::ceil((spec.stroke + carSpan + 40.0) / 10.0) * 10.0;
    out.tableLength = std::max(carSpan + 20.0, bracketT + 40.0);
    // Across: two rails either side of the screw; one rail beside it.
    std::vector<double> railZ;
    double screwZ = 0.0, tableZ = 0.0;
    if (rails == 2) {
        railZ = {-railSpacing / 2.0, railSpacing / 2.0};
        out.tableWidth = railSpacing + blockW + 20.0;
    } else {
        railZ = {sup->width / 2.0 + blockW / 2.0 + 15.0};
        tableZ = railZ[0] / 2.0;
        out.tableWidth = railZ[0] + blockW / 2.0 + bs->flangeDiameter / 2.0 + 20.0;
    }
    const std::array<double, 3> a{};  // laid at the origin along X, then turned and moved
    const auto move = [&](double x, double y, double z) { return Transform::translation(a[0] + x, a[1] + y, a[2] + z); };
    // Shafts' parts have their axis along their own Y: turned to lie along X.
    const auto turned = [&](double x, double y, double z) {
        Transform t;
        t.m = {0, 1, 0, a[0] + x, 1, 0, 0, a[1] + y, 0, 0, -1, a[2] + z};
        return t;
    };
    const auto put = [&](PipingKind kind, const PipingChoice& choice, const Transform& placement, bool moving) {
        RoutePiece piece;
        piece.kind = kind;
        piece.choice = choice;
        piece.name = pipingDesignation(kind, choice);
        piece.placement = placement;
        if (moving) out.moving.push_back(plan.pieces.size());
        plan.pieces.push_back(piece);
    };
    const std::string size = std::to_string(spec.size);
    for (const double z : railZ) {
        if (out.raise > 0.5) {
            put(PipingKind::LinearPlate,
                {{"length", num(out.railLength)}, {"width", num(g->railWidth + 10.0)}, {"thickness", num(out.raise)}, {"use", "spacer"}},
                move(rail0 + out.railLength / 2.0, 0.0, z), false);
        }
        put(PipingKind::LinearRail, {{"size", size}, {"length", num(out.railLength)}}, move(rail0, out.raise, z), false);
        for (int k = 0; k < cars; ++k) {
            put(PipingKind::LinearCarriage,
                {{"size", size}, {"type", flange ? "flange" : "narrow"}, {"length", spec.longCarriage ? "long" : "standard"}},
                move(centre0 + (k - (cars - 1) / 2.0) * carriageSpacing, out.raise, z), true);
        }
    }
    put(PipingKind::LinearPlate,
        {{"length", num(out.tableLength)}, {"width", num(out.tableWidth)}, {"thickness", num(tableT)}, {"use", "table"}},
        move(centre0, tableBottom, tableZ), true);
    // The screw, its supports, the nut and its bracket.
    const std::string d = num(screwD);
    put(PipingKind::BallScrew, {{"diameter", d}, {"lead", num(lead)}, {"length", num(out.screwLength)}}, turned(screw0, hs, screwZ), false);
    put(PipingKind::ScrewSupport, {{"type", "fixed"}, {"size", std::to_string(sup->size)}}, turned(0.0, hs, screwZ), false);
    put(PipingKind::ScrewSupport, {{"type", "floating"}, {"size", std::to_string(sup->size)}}, turned(floatAt, hs, screwZ), false);
    put(PipingKind::BallNut, {{"diameter", d}, {"lead", num(lead)}}, turned(nut0, hs, screwZ), true);
    const double bracketBottom = hs - bs->flangeDiameter / 2.0;
    put(PipingKind::LinearPlate,
        {{"length", num(bracketT)},
         {"width", num(bs->flangeDiameter + 10.0)},
         {"thickness", num(tableBottom - bracketBottom)},
         {"bore", num(bs->nutDiameter + 1.0)},
         {"boreHeight", num(hs - bracketBottom)},
         {"use", "bracket"}},
        move(nut0 + nutL + bracketT / 2.0, bracketBottom, screwZ), true);
    // Its sensors: a steel flag under the table's edge (on the side away from the screw with one
    // rail), inductive M12 sensors looking at it from brackets beside it - the minus limit switch,
    // the home sensor, the plus limit switch.
    if (spec.sensors) {
        const double side = rails == 2 ? 1.0 : -1.0;
        const double edge = side > 0.0 ? tableZ + out.tableWidth / 2.0 : tableZ - out.tableWidth / 2.0;
        const double cam = 40.0, flagH = std::max(8.0, std::min(0.6 * blockH, tableBottom - 4.0)), gap = 1.0;
        const double ys = tableBottom - flagH / 2.0;
        put(PipingKind::LinearPlate, {{"length", num(cam)}, {"width", "3"}, {"thickness", num(flagH)}, {"use", "flag"}},
            move(centre0, tableBottom - flagH, edge - side * 1.5), true);
        sensor::AxisSetup& setup = out.sensorSetup;
        setup.axis = spec.name;
        setup.cam = cam;
        setup.camMaterial = "steel";
        setup.softMin = 0.0;
        setup.softMax = spec.stroke;
        setup.hardMin = -20.0;  // the nut's room on its thread
        setup.hardMax = spec.stroke + 40.0;
        setup.speed = spec.speed;
        setup.decel = spec.decel;
        setup.lead = lead;
        const double half = (cam + 12.0) / 2.0;
        const PipingChoice m12{{"size", "M12"}, {"mounting", "flush"}, {"output", "PNP NC"}, {"connection", "connector"}};
        const struct {
            const char* role;
            double at;
            const char* output;
        } places[] = {{"limit-", -8.0 - half, "PNP NC"}, {"home", 16.0 - half, "PNP NO"}, {"limit+", spec.stroke + 8.0 + half, "PNP NC"}};
        int n = 0;
        for (const auto& p : places) {
            PipingChoice choice = m12;
            choice["output"] = p.output;
            const double x = centre0 + p.at, zFace = edge + side * gap;
            // Its +X (its face's way) toward the flag.
            put(PipingKind::InductiveSensor, choice, Transform::translation(x, ys, zFace) * Transform::rotation(0, 1, 0, side * kPi / 2.0), false);
            const double behind = 0.25 * 45.0 + 4.0 + 2.5;  // the bracket between its two nuts
            put(PipingKind::LinearPlate,
                {{"length", "5"}, {"width", "20"}, {"thickness", num(std::ceil(ys + 15.0))}, {"bore", "12.5"}, {"boreHeight", num(ys)}, {"use", "sensor bracket"}},
                Transform::translation(x, 0.0, zFace + side * behind) * Transform::rotation(0, 1, 0, kPi / 2.0), false);
            sensor::Sensor s;
            s.type = sensor::SensorType::Inductive;
            s.kind = "flush";
            s.output = p.output;
            s.params = {{"Sn", 2.0}, {"H", 0.1}, {"d", 12.0}, {"f", 1000.0}, {"ton", 0.5}, {"toff", 0.5}};
            s.tag = "-B" + std::to_string(++n);
            s.name = pipingDesignation(PipingKind::InductiveSensor, choice);
            setup.sensors.push_back({s, p.role, p.at, gap});
        }
        out.sensorCheck = sensor::checkAxis(setup);
    }
    Transform frame = Transform::translation(spec.at[0], spec.at[1], spec.at[2]);
    if (spec.direction == "y") frame = frame * Transform::rotation(0, 0, 1, kPi / 2.0);
    else if (spec.direction == "z") frame = frame * Transform::rotation(0, 1, 0, -kPi / 2.0);
    for (RoutePiece& piece : plan.pieces) piece.placement = frame * piece.placement;
    // The checks: the guide under the load, the screw driving the table with it.
    LinearGuideInput guide;
    guide.size = spec.size;
    guide.longCarriage = spec.longCarriage;
    guide.rails = rails;
    guide.carriages = cars;
    guide.railSpacing = rails == 2 ? railSpacing : 0.0;
    guide.carriageSpacing = carriageSpacing;
    guide.load = spec.load;
    guide.atAlong = spec.atAlong;
    guide.atAcross = spec.atAcross + (rails == 1 ? tableZ - railZ[0] : 0.0);
    guide.stroke = spec.stroke;
    guide.cyclesPerMinute = spec.cyclesPerMinute;
    out.guide = linearGuideCheck(guide);
    BallScrewInput screwIn;
    screwIn.diameter = screwD;
    screwIn.lead = lead;
    screwIn.span = out.span;
    screwIn.mounting = "fixed-supported";
    // Its push: the friction of the moving mass and load on the guide (0.01), or 50 N at least.
    screwIn.axialLoad = std::max(50.0, 0.01 * spec.load);
    screwIn.speed = spec.speed;
    screwIn.stroke = spec.stroke;
    screwIn.cyclesPerMinute = spec.cyclesPerMinute;
    out.screw = ballScrewCheck(screwIn);
    return out;
}

std::string linearAxisText(const LinearAxisSpec& spec) {
    std::ostringstream out;
    out << "axis|" << spec.name << "\nsize|" << spec.size << "|" << spec.carriage << "|" << (spec.longCarriage ? 1 : 0) << "\nrails|" << spec.rails
        << "|" << spec.carriages << "|" << num(spec.railSpacing) << "|" << num(spec.carriageSpacing) << "\nstroke|" << num(spec.stroke) << "\nscrew|"
        << num(spec.screw) << "|" << num(spec.lead) << "\nload|" << num(spec.load) << "|" << num(spec.atAlong) << "|" << num(spec.atAcross) << "|"
        << num(spec.speed) << "|" << num(spec.cyclesPerMinute) << "\nat|" << num(spec.at[0]) << "|" << num(spec.at[1]) << "|" << num(spec.at[2])
        << "\ndir|" << spec.direction << "\nsensors|" << (spec.sensors ? 1 : 0) << "|" << num(spec.decel) << "\n";
    return out.str();
}

std::optional<LinearAxisSpec> linearAxisFromText(const std::string& text) {
    LinearAxisSpec spec;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        std::vector<std::string> f;
        std::istringstream parts(line);
        for (std::string part; std::getline(parts, part, '|');) f.push_back(part);
        if (f.empty()) continue;
        const auto d = [&](std::size_t i) { return i < f.size() ? std::atof(f[i].c_str()) : 0.0; };
        if (f[0] == "axis" && f.size() >= 2) spec.name = f[1], named = true;
        else if (f[0] == "size" && f.size() >= 4) spec.size = std::atoi(f[1].c_str()), spec.carriage = f[2], spec.longCarriage = f[3] == "1";
        else if (f[0] == "rails" && f.size() >= 5) spec.rails = std::atoi(f[1].c_str()), spec.carriages = std::atoi(f[2].c_str()), spec.railSpacing = d(3), spec.carriageSpacing = d(4);
        else if (f[0] == "stroke") spec.stroke = d(1);
        else if (f[0] == "screw") spec.screw = d(1), spec.lead = d(2);
        else if (f[0] == "load" && f.size() >= 6) spec.load = d(1), spec.atAlong = d(2), spec.atAcross = d(3), spec.speed = d(4), spec.cyclesPerMinute = d(5);
        else if (f[0] == "at" && f.size() >= 4) spec.at = {d(1), d(2), d(3)};
        else if (f[0] == "dir" && f.size() >= 2 && (f[1] == "x" || f[1] == "y" || f[1] == "z")) spec.direction = f[1];
        else if (f[0] == "sensors" && f.size() >= 3) spec.sensors = f[1] == "1", spec.decel = d(2);
    }
    if (!named) return std::nullopt;
    return spec;
}

}  // namespace ctrl3d::core::piping
