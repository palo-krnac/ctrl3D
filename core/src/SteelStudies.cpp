#include "ctrl3d/core/SteelStudy.h"

#include <algorithm>
#include <cmath>

#include "StudyForm.h"
#include "StudyParts.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/SteelHall.h"

namespace ctrl3d::core {

using namespace writing;

namespace {

constexpr double kPi = 3.14159265358979323846;

const char* const kNotes[] = {
    QT_TRANSLATE_NOOP("Joint", "the frame itself with a tenth more for its plates and bolts, the roof and the walls"),
    QT_TRANSLATE_NOOP("Joint", "what hangs under the roof"),
    QT_TRANSLATE_NOOP("Joint", "people on the roof, category H"),
    QT_TRANSLATE_NOOP("Joint", "snow over the whole roof"),
    QT_TRANSLATE_NOOP("Joint", "snow drifted off the left side"),
    QT_TRANSLATE_NOOP("Joint", "snow drifted off the right side"),
    QT_TRANSLATE_NOOP("Joint", "wind from the left: the roof's near side %1, its far side %2, %3 inside"),
    QT_TRANSLATE_NOOP("Joint", "wind from the right: the roof's near side %1, its far side %2, %3 inside"),
    QT_TRANSLATE_NOOP("Joint", "wind along the ridge, %1 inside"),
    QT_TRANSLATE_NOOP("Joint", "wind along the ridge, %1 inside, the bracing lifting the columns"),
    QT_TRANSLATE_NOOP("Joint", "wind along the ridge, %1 inside, the bracing pressing the columns"),
    QT_TRANSLATE_NOOP("Joint", "pressed"),
    QT_TRANSLATE_NOOP("Joint", "sucked"),
    QT_TRANSLATE_NOOP("Joint", "pressure"),
    QT_TRANSLATE_NOOP("Joint", "suction"),
    QT_TRANSLATE_NOOP("Joint", "crane, its crab at the left column, pushing to the %1"),
    QT_TRANSLATE_NOOP("Joint", "crane, its crab at the right column, pushing to the %1"),
    QT_TRANSLATE_NOOP("Joint", "right"),
    QT_TRANSLATE_NOOP("Joint", "left"),
    QT_TRANSLATE_NOOP("Joint", "the frame buckles under %1"),
    QT_TRANSLATE_NOOP("Joint", "the frame sways (αcr under 10): second order counts, and it is in the forces"),
    QT_TRANSLATE_NOOP("Joint", "αcr is near 1: a stiffer frame is wanted"),
    QT_TRANSLATE_NOOP("Joint", "the haunches are cut from the rafter's own section: its flange and web thickness"),
    QT_TRANSLATE_NOOP("Joint", "the frame is the first one behind the gable: it has the most of the wind's edge zones"),
    QT_TRANSLATE_NOOP("Joint", "the corner zones F do not reach this frame"),
    QT_TRANSLATE_NOOP("Joint", "no fly braces between the haunch and the ridge: the bottom flange is free all that way"),
    QT_TRANSLATE_NOOP("Joint", "the haunch's underside at the column and its thin end have to be held sideways"),
    QT_TRANSLATE_NOOP("Joint", "the bases are taken as pinned; what they really hold makes the sway smaller"),
    QT_TRANSLATE_NOOP("Joint", "the bases are taken as fixed: the foundations have to take their moments"),
    QT_TRANSLATE_NOOP("Joint", "snow drifted against the higher building"),
    QT_TRANSLATE_NOOP("Joint", "the frame warmer than when it was put up"),
    QT_TRANSLATE_NOOP("Joint", "the frame colder than when it was put up"),
    QT_TRANSLATE_NOOP("Joint", "an earthquake across the hall, to the %1"),
    QT_TRANSLATE_NOOP("Joint", "an earthquake across the hall, to the %1, with 0.3 of the one along it, lifting the columns"),
    QT_TRANSLATE_NOOP("Joint", "an earthquake across the hall, to the %1, with 0.3 of the one along it, pressing the columns"),
    QT_TRANSLATE_NOOP("Joint", "an earthquake along the hall with 0.3 of the one across it, lifting the columns"),
    QT_TRANSLATE_NOOP("Joint", "an earthquake along the hall with 0.3 of the one across it, pressing the columns"),
    QT_TRANSLATE_NOOP("Joint", "a vehicle into the left column, from outside"),
    QT_TRANSLATE_NOOP("Joint", "a vehicle into the left column, from inside"),
    QT_TRANSLATE_NOOP("Joint", "a vehicle into the right column, from outside"),
    QT_TRANSLATE_NOOP("Joint", "a vehicle into the right column, from inside"),
    QT_TRANSLATE_NOOP("Joint", "a vehicle into a column along the hall"),
    QT_TRANSLATE_NOOP("Joint", "the earthquake is taken by a structure that hardly yields (DCL, q up to 1.5): no rules for its joints' toughness follow"),
    QT_TRANSLATE_NOOP("Joint", "a crane's own mass is not in the earthquake"),
    QT_TRANSLATE_NOOP("Joint", "not in it: an earthquake"),
    QT_TRANSLATE_NOOP("Joint", "not in it: snow drifting against a higher building"),
    QT_TRANSLATE_NOOP("Joint", "the higher building shelters the hall or speeds the wind up: the wind is taken as if it stood alone"),
    QT_TRANSLATE_NOOP("Joint", "not in it: temperature"),
    QT_TRANSLATE_NOOP("Joint", "not in it: a vehicle running into a column"),
    QT_TRANSLATE_NOOP("Joint", "the gable's posts and the jambs of the gates are to be kept from vehicles by barriers"),
    QT_TRANSLATE_NOOP("Joint", "not in it: a fire"),
    QT_TRANSLATE_NOOP("Joint", "none of the bolts and plates tried carries the corner: a deeper haunch"),
    QT_TRANSLATE_NOOP("Joint", "none of the bolts and plates tried carries the ridge: a haunch there"),
    QT_TRANSLATE_NOOP("Joint", "none of the anchors and plates tried carries the base"),
};
// What the checks are called; the lookup is by their English text.
[[maybe_unused]] const char* const kUses[] = {
    QT_TRANSLATE_NOOP("Joint", "Column"),
    QT_TRANSLATE_NOOP("Joint", "Rafter"),
    QT_TRANSLATE_NOOP("Joint", "Bending with the axial force"),
    QT_TRANSLATE_NOOP("Joint", "Haunch: bending with the axial force"),
    QT_TRANSLATE_NOOP("Joint", "Shear"),
    QT_TRANSLATE_NOOP("Joint", "Buckling sideways with bending, (6.62)"),
    QT_TRANSLATE_NOOP("Joint", "Buckling in the frame's plane: second order forces with Mb,Rd"),
    QT_TRANSLATE_NOOP("Joint", "Lateral-torsional buckling"),
    QT_TRANSLATE_NOOP("Joint", "Buckling sideways"),
    QT_TRANSLATE_NOOP("Joint", "Haunch: its pressed flange buckling sideways"),
    QT_TRANSLATE_NOOP("Joint", "A vehicle along the hall: bent both ways and buckling"),
    QT_TRANSLATE_NOOP("Joint", "yes"),
    QT_TRANSLATE_NOOP("Joint", "no"),
    QT_TRANSLATE_NOOP("Joint", "Steel"),
    QT_TRANSLATE_NOOP("Joint", "Bolts"),
    QT_TRANSLATE_NOOP("Joint", "Bolts' class"),
};

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)
constexpr const char* kEurocode3 = QT_TRANSLATE_NOOP("Joint", "Clauses without a standard are those of EN 1993-1-1.");

std::string metres(double mm, int decimals = 2) { return num(mm / 1000.0, decimals); }

// --- The portal frame ------------------------------------------------------------------------

std::string plateText(const EndPlateJoint& j) {
    const int rows = j.innerRows + j.shearRows + (j.extended ? 1 : 0);
    return std::to_string(2 * rows) + "\xC3\x97 " + j.size + " " + j.boltClass + ", " + given(j.bp) + " x " + given(j.tp);
}

// Bending moments off the frame's line, on the side they pull; the largest and the least of all.
ReportFigure momentFigure(const PortalFrame& f, const PortalCheck& c, const Writer& tr) {
    ReportFigure out;
    out.caption = tr("Bending moments of all combinations, drawn on the side they pull, kN·m");
    const FrameCombination* first = nullptr;
    std::vector<std::array<double, 2>> range;
    double most = 1.0;
    for (const FrameCombination& each : c.combinations) {
        if (each.service) continue;
        if (first == nullptr) {
            first = &each;
            range.assign(each.stations.size(), {1e300, -1e300});
        }
        for (std::size_t i = 0; i < range.size(); ++i) {
            range[i] = {std::min(range[i][0], each.stations[i].M), std::max(range[i][1], each.stations[i].M)};
            most = std::max(most, std::fabs(each.stations[i].M));
        }
    }
    if (first == nullptr) return out;
    // The stations from the left base to the right one; those of the columns between two aisles follow.
    std::size_t chain = 0;
    while (chain < range.size() && c.members[static_cast<std::size_t>(first->stations[chain].member)].kind != FrameMember::Kind::Inner) ++chain;
    if (!c.lopsided) {  // the wind came from one side only: the other is its mirror
        for (std::size_t i = 0, k = chain - 1; i < k; ++i, --k) {
            const std::array<double, 2> both = {std::min(range[i][0], range[k][0]), std::max(range[i][1], range[k][1])};
            range[i] = range[k] = both;
        }
        // The columns between the aisles, the first with the last: seen from behind their sides change places.
        const std::size_t rows = static_cast<std::size_t>(f.aisles - 1), each = rows > 0 ? (range.size() - chain) / rows : 0;
        for (std::size_t row = 0; row < (rows + 1) / 2; ++row)
            for (std::size_t i = 0; i < each; ++i) {
                auto &a = range[chain + row * each + i], &b = range[chain + (rows - 1 - row) * each + i];
                const std::array<double, 2> both = {std::min(a[0], -b[1]), std::max(a[1], -b[0])};
                a = both, b = {-both[1], -both[0]};
            }
    }
    const double scale = 0.16 * f.span / most;
    const auto off = [&](std::size_t i, double M) {
        // The inside is to the right of the way from the left base over the ridge to the right one.
        const FrameStation &a = first->stations[i - i % 2], &b = first->stations[i - i % 2 + 1], &at = first->stations[i];
        const double dx = b.x - a.x, dy = b.y - a.y, L = std::hypot(dx, dy);
        return Point2{at.x + dy / L * M * scale, at.y - dx / L * M * scale};
    };
    // Each stretch that hangs together on its own.
    std::vector<ReportFigure::Line> areas, curves, bars;
    for (std::size_t from = 0; from < range.size();) {
        std::size_t to = from < chain ? chain : from;
        while (from >= chain && to < range.size() && first->stations[to].member == first->stations[from].member) ++to;
        ReportFigure::Line steel;
        std::array<ReportFigure::Line, 2> curve;
        for (std::size_t i = from; i < to; ++i) {
            steel.points.push_back({first->stations[i].x, first->stations[i].y});
            for (std::size_t k = 0; k < 2; ++k) curve[k].points.push_back(off(i, range[i][k]));
        }
        for (std::size_t k = 0; k < 2; ++k) {
            ReportFigure::Line area = curve[k];
            for (std::size_t i = steel.points.size(); i-- > 0;) area.points.push_back(steel.points[i]);
            area.pen = ReportFigure::Pen::Fill;
            areas.push_back(area);
            curve[k].pen = k == 0 ? ReportFigure::Pen::Bad : ReportFigure::Pen::Good;
            curves.push_back(curve[k]);
        }
        bars.push_back(steel);
        from = to;
    }
    for (const auto* all : {&areas, &curves, &bars}) out.lines.insert(out.lines.end(), all->begin(), all->end());
    // The values at the haunch, at the ridge and the largest between.
    const auto label = [&](std::size_t i, double M) {
        if (std::fabs(M) < 0.02 * most) return;
        const Point2 at = off(i, M + (M > 0.0 ? 0.13 : -0.13) * most);
        out.labels.push_back({at, num(std::fabs(M), 0), 1, M < 0.0 ? ReportFigure::Pen::Bad : ReportFigure::Pen::Good});
    };
    std::size_t corner = 0, field = 0, up = 0;
    for (std::size_t i = 0; i < (c.lopsided ? chain : chain / 2); ++i) {
        if (range[i][0] < range[corner][0]) corner = i;
        if (range[i][1] > range[field][1] && first->stations[i].x > 0.2 * f.span) field = i;
        if (range[i][0] < range[up][0] && first->stations[i].x > 0.35 * f.span) up = i;
    }
    label(corner, range[corner][0]);
    label(corner, range[corner][1]);
    label(field, range[field][1]);
    if (up > 0) label(up, range[up][0]);
    if (f.fixedBase) label(0, range[0][0]), label(0, range[0][1]);
    return out;
}

ReportFigure swayFigure(const PortalFrame& f, const PortalCheck& c, const Writer& tr) {
    ReportFigure out;
    const int id = c.useSway > c.useSag ? c.swayCombination : c.sagCombination;
    if (id < 0) return out;
    const FrameCombination& each = c.combinations[static_cast<std::size_t>(id)];
    out.caption = tr("The frame moved, enlarged") + ": " + each.name;
    double most = 1e-9;
    for (const auto& m : each.moved) most = std::max(most, std::hypot(m[0], m[1]));
    ReportFigure::Line steel, moved;
    steel.pen = ReportFigure::Pen::Light;
    steel.dashed = true;
    for (std::size_t i = 0; i < each.stations.size(); ++i) {
        const FrameStation& s = each.stations[i];
        if (i > 0 && std::hypot(s.x - each.stations[i - 1].x, s.y - each.stations[i - 1].y) > 600.0) {   // a column between two aisles: from its base again
            out.lines.push_back(steel), out.lines.push_back(moved);
            steel.points.clear(), moved.points.clear();
        }
        steel.points.push_back({s.x, s.y});
        moved.points.push_back({s.x + each.moved[i][0] / most * 0.07 * f.span, s.y + each.moved[i][1] / most * 0.07 * f.span});
    }
    out.lines.push_back(steel), out.lines.push_back(moved);
    out.labels.push_back({{0.0, f.eaves + 0.06 * f.span}, num(each.sway, 0) + " mm", 1, ReportFigure::Pen::Light});
    out.labels.push_back({{f.span / 2.0, c.height + 0.05 * f.span}, num(std::fabs(each.sag), 0) + " mm", 1, ReportFigure::Pen::Light});
    return out;
}

}  // namespace

std::vector<SteelField> portalFields(PortalFrame& f, bool alone) {
    const auto crane = [&f] { return f.crane.height > 0.0; };
    Form form;
    form.group(FIELD("Geometry"))
        .number("span", FIELD("Span between the columns' axes"), f.span, "mm", 3000, 60000, 0)
        .number("eaves", FIELD("Height to where the axes meet at the eaves"), f.eaves, "mm", 1500, 20000, 0)
        .number("slope", FIELD("Roof's slope"), f.slope, "°", 0, 45)
        .flag("mono", FIELD("One slope, up from the left eaves to the right ones"), f.mono).when([&f] { return f.aisles == 1; })
        .whole("aisles", FIELD("Aisles beside each other"), f.aisles, 1, 6).when([&f] { return !f.mono; })
        .number("spacing", FIELD("Between the frames"), f.spacing, "mm", 1000, 15000, 0)
        .whole("bays", FIELD("Bays along the hall"), f.bays, 1, 60)
        .numbers("bay_lengths", FIELD("Bays not alike, from the front: 4500 5x6000"), f.lengths, "mm", 1000, 15000)
        .group(FIELD("Sections"))
        .profile("column", FIELD("Columns"), f.columnKind, f.columnSize, beamKinds())
        .profile("rafter", FIELD("Rafters"), f.rafterKind, f.rafterSize, beamKinds())
        .profile("inner_column", FIELD("Columns between two aisles"), f.innerKind, f.innerSize, beamKinds()).when([&f] { return f.aisles > 1; })
        .grade("grade", f.grade)
        .number("haunch_depth", FIELD("Haunch at the eaves: depth"), f.haunchDepth, "mm", 0, 2000, 0)
        .number("haunch_length", FIELD("Haunch at the eaves: length"), f.haunchLength, "mm", 0, 10000, 0).when([&f] { return f.haunchDepth > 0.0; })
        .number("ridge_depth", FIELD("Haunch at the ridge: depth"), f.ridgeDepth, "mm", 0, 2000, 0)
        .number("ridge_length", FIELD("Haunch at the ridge: length"), f.ridgeLength, "mm", 0, 10000, 0).when([&f] { return f.ridgeDepth > 0.0; })
        .flag("fixed_base", FIELD("Bases fixed in the foundations"), f.fixedBase)
        .group(FIELD("What holds the members sideways"))
        .number("purlins", FIELD("Purlins at most so far apart"), f.purlins, "mm", 300, 6000, 0)
        .whole("fly_every", FIELD("Fly braces at every purlin number (0: none)"), f.flyEvery, 0, 20)
        .whole("column_holds", FIELD("Holds of both flanges along a column"), f.columnHolds, 0, 10)
        .group(FIELD("Actions"))
        .number("roof", FIELD("Roof with its purlins"), f.roof, "kN/m²", 0, 5, 2)
        .number("services", FIELD("Hung under the roof"), f.services, "kN/m²", 0, 5, 2)
        .number("wall", FIELD("Walls with their rails"), f.wall, "kN/m²", 0, 5, 2)
        .number("imposed", FIELD("People on the roof, category H"), f.imposed, "kN/m²", 0, 5, 2)
        .number("snow", FIELD("Snow on the ground, sk"), f.snow, "kN/m²", 0, 10, 2)
        .number("exposure", FIELD("Snow: exposure and thermal factor, Ce Ct"), f.exposure, "", 0.5, 1.5, 2)
        .flag("high", FIELD("The site lies over 1000 m above the sea"), f.high)
        .number("wind", FIELD("Wind's basic speed, vb"), f.wind, "m/s", 0, 60)
        .choice("terrain", FIELD("Terrain"), f.terrain, {{"0", FIELD("0: the sea and its coast")}, {"1", FIELD("I: lakes, flat land without obstacles")}, {"2", FIELD("II: low plants, single obstacles")}, {"3", FIELD("III: villages, suburbs, forest")}, {"4", FIELD("IV: towns")}})
        .number("inside_pressure", FIELD("Wind's pressure inside, cpi"), f.insidePressure, "", 0, 0.9, 2)
        .number("inside_suction", FIELD("Wind's suction inside, cpi"), f.insideSuction, "", -0.9, 0, 2)
        .group(FIELD("Crane"))
        .number("crane_height", FIELD("Runway's bracket over the base (0: no crane)"), f.crane.height, "mm", 0, 20000, 0).when([&f] { return f.aisles == 1; })
        .number("crane_off", FIELD("Runway off the column's axis"), f.crane.off, "mm", 0, 3000, 0).when(crane)
        .number("crane_most", FIELD("Runway's reaction at the crab"), f.crane.most, "kN", 0, 5000).when(crane)
        .number("crane_least", FIELD("Runway's reaction at the far column"), f.crane.least, "kN", 0, 5000).when(crane)
        .number("crane_across", FIELD("Level force on each column"), f.crane.across, "kN", 0, 1000).when(crane);
    form.group(FIELD("Higher building beside it"))
        .choice("higher", FIELD("A higher building stands"), f.building.where, {{"0", FIELD("nowhere")}, {"1", FIELD("by the left wall")}, {"2", FIELD("by the right wall")}, {"3", FIELD("at the front gable")}, {"4", FIELD("at the back gable")}})
        .number("higher_rise", FIELD("Its edge over the hall's roof there"), f.building.rise, "mm", 100, 50000, 0).when([&f] { return f.building.where > 0; })
        .number("higher_width", FIELD("Its own depth, away from the hall"), f.building.width, "mm", 1000, 200000, 0).when([&f] { return f.building.where > 0; })
        .number("higher_slope", FIELD("Its roof falls towards the hall by (0: it does not)"), f.building.slope, "°", 0, 60).when([&f] { return f.building.where > 0; });
    const auto shakes = [&f] { return f.quake.ground > 0.0; };
    form.group(FIELD("Earthquake"))
        .number("quake", FIELD("Ground acceleration agR (0: none)"), f.quake.ground, "g", 0, 0.6, 3)
        .choice("quake_ground", FIELD("Ground type"), f.quake.soil, {{"A", FIELD("A: rock")}, {"B", FIELD("B: very dense sand, gravel, stiff clay")}, {"C", FIELD("C: dense sand, gravel, stiff clay, deep")}, {"D", FIELD("D: loose sand, soft clay")}, {"E", FIELD("E: a soft layer 5 to 20 m on rock")}}).when(shakes)
        .choice("quake_spectrum", FIELD("Spectrum"), f.quake.spectrum, {{"1", FIELD("type 1")}, {"2", FIELD("type 2, weak near earthquakes")}}).when(shakes)
        .choice("quake_importance", FIELD("Importance class"), f.quake.importance, {{"1", FIELD("I: farm buildings")}, {"2", FIELD("II: ordinary buildings")}, {"3", FIELD("III: schools, halls for many people")}, {"4", FIELD("IV: hospitals, fire stations")}}).when(shakes)
        .number("quake_q", FIELD("Behaviour factor q"), f.quake.q, "", 1, 1.5, 2).when(shakes);
    form.group(FIELD("Temperature and vehicles"))
        .number("heat", FIELD("Warmer and colder than when it was put up (0: not counted)"), f.heat, "K", 0, 80, 0)
        .choice("vehicle", FIELD("May run into a column"), f.vehicle, {{"0", FIELD("nothing")}, {"1", "FL1"}, {"2", "FL2"}, {"3", "FL3"}, {"4", "FL4"}, {"5", "FL5"}, {"6", "FL6"}, {"7", FIELD("a car")}, {"8", FIELD("a lorry in a yard")}, {"9", FIELD("a lorry in a town's street")}});
    // In a hall the bracing says it itself.
    if (alone)
        form.group(FIELD("From the hall's bracing"))
            .number("braced_column", FIELD("In a column of the braced bay, up or down, characteristic"), f.bracedColumn, "kN", 0, 5000)
            .number("braced_foot", FIELD("At its foot along the hall, characteristic"), f.bracedFoot, "kN", 0, 5000)
            .number("braced_rafter", FIELD("In its rafters as chords of the roof's girder, characteristic"), f.bracedRafter, "kN", 0, 5000);
    return form.group(FIELD("Limits"))
        .number("sway_limit", FIELD("Sway at the eaves: height divided by"), f.swayLimit, "", 50, 1000, 0)
        .number("sag_limit", FIELD("Sag at the ridge: span divided by"), f.sagLimit, "", 50, 1000, 0)
        .take();
}

namespace {

class PortalStudy : public SteelStudy {
public:
    PortalFrame frame;

    const char* id() const override { return "portal_frame"; }
    const char* title() const override { return FIELD("Portal frame"); }
    const char* about() const override {
        return "A hall's portal frame: actions by EN 1991-1-1, -1-3 and -1-4, combinations by EN 1990 (6.10), second order forces on the imperfect frame, "
               "its columns and rafters in section and stability by EN 1993-1-1, sway and sag, and its corner, ridge and base joints found and checked by EN 1993-1-8.";
    }
    std::vector<SteelField> fields() override {
        return portalFields(frame);
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return portalModel(frame, error); }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designPortal(frame);
        if (found) frame = *found;
        return found.has_value();
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkPortal(frame);
        if (!c) return std::nullopt;
        const PortalFrame& f = frame;
        const Writer tr(translate);
        JointReport out = start(tr, tr("Portal frame") + " " + metres(f.span, 1) + " m, " + nameOf(f.columnKind, f.columnSize) + " / " + nameOf(f.rafterKind, f.rafterSize));
        out.title = tr("Calculation of a structure");
        out.standard = "EN 1993-1-1";
        giveFields(out, tr, fields());
        ReportSection actions{tr("Actions worked out"), {}};
        actions.lines.push_back({tr("Height of the ridge"), "", num(c->height, 0), "mm", ""});
        if (f.wind > 0.0) {
            actions.lines.push_back({tr("Mean wind at the ridge / turbulence"), "vm / Iv", num(c->pressure.vm) + " m/s / " + num(c->pressure.Iv, 3), "", "EN 1991-1-4 4.3, 4.4"});
            actions.lines.push_back({tr("Peak pressure"), "qp", num(c->pressure.qp, 3), "kN/m²", "EN 1991-1-4 4.5"});
        }
        actions.lines.push_back({tr("Snow on the roof"), "s", num(c->snowOnRoof, 2), "kN/m²", "EN 1991-1-3 5.2"});
        actions.lines.push_back({tr("The frame's own weight"), "", num(c->ownWeight), "kN", ""});
        for (const FrameCase& each : c->cases) actions.lines.push_back({jointNote(each.text, translate), each.symbol, "", "", ""});
        out.sections.push_back(std::move(actions));
        if (c->drift) {
            const SnowDrift& d = *c->drift;
            out.sections.push_back({tr("Snow against the higher building"), {{tr("Slid down from its roof / blown there"), "μs / μw", num(d.slid, 2) + " / " + num(d.blown, 2), "", "EN 1991-1-3 5.3.6"}, {tr("Shape factor by the building / past the drift"), "μ2 / μ1", num(d.most, 2) + " / " + num(d.least, 2), "", "(5.7)"},
                                                                                {tr("The drift's length"), "ls", num(d.length / 1000.0, 1), "m", "(5.9)"}, {tr("Snow by the building"), "s", num(d.most * f.exposure * f.snow, 2), "kN/m²", ""}}});
        }
        if (f.quake.ground > 0.0) {
            const QuakeSpectrum& q = c->spectrum;
            out.sections.push_back({tr("Earthquake"), {{tr("Importance / design ground acceleration"), "γI / ag", num(q.importance, 1) + " / " + num(q.ag, 3) + " g", "", "EN 1998-1 4.2.5"}, {tr("Soil factor / corners of the spectrum"), "S / TB, TC, TD", num(q.S, 2) + " / " + num(q.TB, 2) + ", " + num(q.TC, 2) + ", " + num(q.TD, 1) + " s", "", "EN 1998-1 3.2.2"},
                                                         {tr("The frame's period / its share of the spectrum"), "T1 / Sd", num(c->period, 2) + " s / " + num(q.design(c->period), 3) + " g", "", "EN 1998-1 3.2.2.5"}, {tr("Weight that shakes, one frame / what the hall's twist adds"), "G / δ", num(c->quakeWeight) + " kN / " + num(c->quakeShare, 2), "", "EN 1998-1 4.3.3.2.4"},
                                                         {tr("Level force on the frame"), "Fb", num(c->quakeForce), "kN", "EN 1998-1 4.3.3.2.2"}}});
        }
        if (f.vehicle > 0) {
            const VehicleForce v = vehicleForce(f.vehicle);
            out.sections.push_back({tr("Vehicle into a column"), {{tr("Force / height over the floor"), "Fd", num(v.force, 0) + " kN / " + num(v.height, 0) + " mm", "", f.vehicle < 7 ? "EN 1991-1-7 4.4" : "EN 1991-1-7 Tab. 4.1"}, {tr("Along the hall: moment / on its foot"), "Mz / V", num(c->hitMoment) + " kN·m / " + num(c->hitFoot) + " kN", "", ""}}});
        }
        ReportSection stability{tr("Stability of the frame"), {}};
        const auto named = [&](int id) { return id >= 0 ? c->combinations[static_cast<std::size_t>(id)].name : std::string(); };
        if (c->alphaCr > 0.0) stability.lines.push_back({tr("Load factor to buckling") + ": " + named(c->alphaCombination), "αcr", c->alphaCr >= 199.0 ? "> 200" : num(c->alphaCr), "", "5.2.1"});
        stability.lines.push_back({tr("Initial sway"), "φ", "1/" + num(1.0 / c->sway0, 0), "", "5.3.2(3)"});
        stability.lines.push_back({tr("Initial bow, column / rafter"), "e0", num(c->bowColumn) + " / " + num(c->bowRafter), "mm", "Tab. 5.1"});
        stability.lines.push_back({tr("Combinations, second order"), "", std::to_string(c->combinations.size()), "", "EN 1990 6.4.3, 6.5.3"});
        out.sections.push_back(std::move(stability));
        if (c->refuses.empty()) {
            std::vector<const FrameMemberCheck*> members = {&c->column, &c->rafter};
            if (f.aisles > 1 && !f.mono) members.push_back(&c->inner);
            for (const FrameMemberCheck* m : members) {
                ReportSection s{tr(m->name.c_str()), {}};
                s.lines.push_back({tr("Largest forces: axial / shear / moment"), "NEd / VEd / MEd", num(m->N) + " kN / " + num(m->V) + " kN / " + num(m->M) + " kN·m", "", ""});
                s.lines.push_back({tr("Section class"), "", std::to_string(m->sectionClass), "", "5.5"});
                s.lines.push_back({tr("Decisive length between holds"), "L", num(m->length, 0), "mm", ""});
                s.lines.push_back({tr("Slenderness and reduction, sideways"), "λz / χz", num(m->lambdaZ, 2) + " / " + num(m->chiZ, 3), "", "6.3.1"});
                s.lines.push_back({tr("Elastic critical moment / the moments' shape"), "Mcr / C1", num(m->Mcr, 0) + " kN·m / " + num(m->C1, 2), "", ""});
                s.lines.push_back({tr("Lateral-torsional buckling: reduction / moment"), "χLT / Mb,Rd", num(m->chiLT, 3) + " / " + num(m->MbRd), "kN·m", "6.3.2.3"});
                out.sections.push_back(std::move(s));
            }
            const PortalJoints joints = portalJoints(f, *c);
            ReportSection found{tr("Joints found"), {}};
            const auto forces = [](double M, double V, double N) { return num(M) + " kN·m / " + num(V) + " kN / " + num(N) + " kN"; };
            const auto joint = [&](const std::string& name, const EndPlateJoint& j) {
                found.lines.push_back({name, "", plateText(j) + (j.webPlate ? ", " + tr("web plate") : std::string()), "", "EN 1993-1-8"});
                if (j.moment > 0.0) found.lines.push_back({tr("its moment / shear / axial force"), "", forces(j.moment, j.shear, j.axial), "", ""});
                if (j.momentUp > 0.0) found.lines.push_back({tr("turned by the wind"), "", forces(j.momentUp, j.shearUp, j.axialUp), "", ""});
            };
            joint(tr("Corner"), joints.corner);
            if (joints.high) joint(tr("Corner at the high eaves"), *joints.high);
            else joint(tr("Ridge"), joints.ridge);
            if (joints.inner) joint(tr("Corners between two aisles"), *joints.inner);
            const auto base = [&](const char* name, const ColumnBase& b) {
            found.lines.push_back({tr(name), "", "4\xC3\x97 " + b.anchor + " " + b.anchorClass + ", " + given(b.lp) + " x " + given(b.bp) + " x " + given(b.tp), "", "EN 1993-1-8"});
            found.lines.push_back({tr("its axial force / shear / moment"), "", num(b.axial) + " kN / " + num(b.shear) + " kN / " + num(b.moment) + " kN·m", "", ""});
            };
            base("Base", joints.base);
            if (joints.innerBase) base("Base between two aisles", *joints.innerBase);
            out.sections.push_back(std::move(found));
            for (const FrameMemberCheck* m : members)
                for (const FrameUse& u : m->uses)
                    out.checks.push_back({tr(m->name.c_str()) + ": " + tr(u.name.c_str()) + " (" + named(u.combination) + "; " + metres(u.at) + " m)", u.resistance > 0.0 ? num(u.acting) : "", u.resistance > 0.0 ? num(u.resistance) : "", u.resistance > 0.0 ? u.unit : "", std::min(u.use, 99.0), u.clause});
            out.checks.push_back({tr("Sway at the eaves") + " (" + named(c->swayCombination) + ")", num(c->sway), num(f.eaves / f.swayLimit), "mm", c->useSway, "EN 1990 A1.4.3"});
            out.checks.push_back({(f.mono ? tr("Sag of the rafter") : tr("Sag of the ridge")) + " (" + named(c->sagCombination) + ")", num(std::fabs(c->sag)), num(f.span / f.sagLimit), "mm", c->useSag, "EN 1990 A1.4.3"});
            if (f.quake.ground > 0.0) out.checks.push_back({tr("Sway in an earthquake"), num(c->quakeDrift), num(0.0075 * f.eaves), "mm", c->useQuakeDrift, "EN 1998-1 4.4.3.2"});
            out.checks.push_back({tr("Corner"), "", "", "", joints.useCorner, "EN 1993-1-8"});
            if (joints.high) out.checks.push_back({tr("Corner at the high eaves"), "", "", "", joints.useHigh, "EN 1993-1-8"});
            else out.checks.push_back({tr("Ridge"), "", "", "", joints.useRidge, "EN 1993-1-8"});
            if (joints.inner) out.checks.push_back({tr("Corners between two aisles"), "", "", "", joints.useInner, "EN 1993-1-8"});
            if (joints.innerBase) out.checks.push_back({tr("Base between two aisles"), "", "", "", joints.useInnerBase, "EN 1993-1-8"});
            out.checks.push_back({tr("Base"), "", "", "", joints.useBase, "EN 1993-1-8"});
            std::vector<std::string> notes = c->notes;
            if (std::max({joints.useCorner, joints.useInner, joints.useHigh}) > 1.0) notes.insert(notes.begin(), "none of the bolts and plates tried carries the corner: a deeper haunch");
            if (joints.useRidge > 1.0) notes.insert(notes.begin(), "none of the bolts and plates tried carries the ridge: a haunch there");
            if (std::max(joints.useBase, joints.useInnerBase) > 1.0) notes.insert(notes.begin(), "none of the anchors and plates tried carries the base");
            finish(out, tr, translate, std::max(c->worst, joints.worst()), notes, kEurocode3);
            out.figures = {momentFigure(f, *c, tr), swayFigure(f, *c, tr)};
        } else {
            finish(out, tr, translate, 99.0, {c->refuses}, kEurocode3);
        }
        return out;
    }
};

}  // namespace

std::optional<JointReport> portalReport(const PortalFrame& frame, const Translate& translate) {
    PortalStudy study;
    study.frame = frame;
    return study.report(translate);
}

std::string fieldText(const SteelField& f) {
    switch (f.kind) {
        case SteelField::Kind::Number: {
            char text[48];
            std::snprintf(text, sizeof text, "%.6g", *f.number);
            return text;
        }
        case SteelField::Kind::Whole:   return std::to_string(*f.whole);
        case SteelField::Kind::Flag:    return *f.flag ? "true" : "false";
        case SteelField::Kind::Choice:  return f.choices[static_cast<std::size_t>(*f.whole)].first;
        case SteelField::Kind::Profile: return nameOf(*f.profile, *f.text);
        case SteelField::Kind::Text:    return *f.text;
        case SteelField::Kind::Numbers: {
            // Those alike beside each other once, how many before it.
            std::string out;
            for (std::size_t i = 0; i < f.numbers->size();) {
                std::size_t same = 1;
                while (i + same < f.numbers->size() && (*f.numbers)[i + same] == (*f.numbers)[i]) ++same;
                char text[48];
                std::snprintf(text, sizeof text, "%.6g", (*f.numbers)[i]);
                out += (out.empty() ? "" : " ") + (same > 1 ? std::to_string(same) + "x" : std::string()) + text;
                i += same;
            }
            return out;
        }
    }
    return {};
}

namespace {
std::string bare(const std::string& name) {
    std::string out;
    for (const char c : name)
        if (c != ' ') out += c == ',' ? '.' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (const auto dash = out.find('-'); dash != std::string::npos && out.rfind("en10", 0) == 0) out.erase(0, dash + 1);
    for (const std::string kind : {"shs", "rhs", "chs", "tr"})
        if (out.rfind(kind, 0) == 0) return out.substr(kind.size());
    return out;
}
}  // namespace

bool setField(const SteelField& f, const std::string& text) {
    switch (f.kind) {
        case SteelField::Kind::Number:
        case SteelField::Kind::Whole: {
            char* end = nullptr;
            const double value = std::strtod(text.c_str(), &end);
            if (end == text.c_str() || *end != '\0' || !(value >= f.low && value <= f.high)) return false;
            if (f.kind == SteelField::Kind::Number) {
                *f.number = value;
            } else {
                if (value != std::floor(value)) return false;
                *f.whole = static_cast<int>(value);
            }
            return true;
        }
        case SteelField::Kind::Numbers: {
            std::vector<double> found;
            const char* at = text.c_str();
            const auto between = [](char c) { return c == ' ' || c == ';' || c == '+' || c == ',' || c == '\t'; };
            while (true) {
                while (between(*at)) ++at;
                if (*at == '\0') break;
                char* end = nullptr;
                double value = std::strtod(at, &end);
                if (end == at) return false;
                int times = 1;
                if (*end == 'x' || *end == 'X' || *end == '*') {
                    if (value < 1.0 || value > 60.0 || value != std::floor(value)) return false;
                    times = static_cast<int>(value);
                    at = end + 1;
                    value = std::strtod(at, &end);
                    if (end == at) return false;
                }
                if (!(value >= f.low && value <= f.high) || (*end != '\0' && !between(*end))) return false;
                for (int i = 0; i < times; ++i) found.push_back(value);
                at = end;
            }
            if (found.size() > 60) return false;
            *f.numbers = std::move(found);
            return true;
        }
        case SteelField::Kind::Flag:
            if (text != "true" && text != "false") return false;
            *f.flag = text == "true";
            return true;
        case SteelField::Kind::Choice:
            for (std::size_t i = 0; i < f.choices.size(); ++i) {
                if (f.choices[i].first != text) continue;
                *f.whole = static_cast<int>(i);
                return true;
            }
            return false;
        case SteelField::Kind::Text:
            for (const bool loose : {false, true}) {
                for (const std::string& option : f.options) {
                    if (loose ? bare(option) != bare(text) : option != text) continue;
                    *f.text = option;
                    return true;
                }
            }
            return false;
        case SteelField::Kind::Profile:
            // As it is written, then as people write it: "shs 100x100x5", "ipe300", without the standard.
            for (const bool loose : {false, true}) {
                for (const ToolboxKind kind : f.kinds) {
                    for (const std::string& size : toolboxSizes(kind)) {
                        const std::string name = nameOf(kind, size);
                        if (loose ? bare(name) != bare(text) : name != text) continue;
                        *f.profile = kind;
                        *f.text = size;
                        return true;
                    }
                }
            }
            return false;
    }
    return false;
}

std::optional<JointModel> SteelStudy::model(std::string* error) {
    if (error != nullptr) *error = "there is no model of it";
    return std::nullopt;
}

std::vector<std::unique_ptr<SteelStudy>> steelStudies() {
    std::vector<std::unique_ptr<SteelStudy>> all;
    addHallStudy(all);
    all.push_back(std::make_unique<PortalStudy>());
    addPartStudies(all);
    return all;
}

namespace {
struct Texts {
    std::vector<const char*> names, notes;
};
const Texts& texts() {
    static const Texts all = [] {
        Texts out;
        out.notes.assign(std::begin(kNotes), std::end(kNotes));
        addPartNotes(out.notes);
        addHallNames(out.names, out.notes);
        addModelNames(out.names, out.notes);
        return out;
    }();
    return all;
}
}  // namespace

const std::vector<const char*>& hallNoteTexts() { return texts().notes; }
const std::vector<const char*>& hallNameTexts() { return texts().names; }

}  // namespace ctrl3d::core
