// The studies of a hall's parts: purlins and rails, its bracing, hollow section joints and trusses,
// crane runways, beams on walls, stairs, platforms.

#include <algorithm>
#include <cmath>

#include "StudyForm.h"
#include "StudyParts.h"
#include "ctrl3d/core/SteelAccess.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelCrane.h"
#include "ctrl3d/core/SteelPurlin.h"
#include "ctrl3d/core/TubeJoint.h"

namespace ctrl3d::core {

using namespace writing;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)
constexpr const char* kEurocode3 = FIELD("Clauses without a standard are those of EN 1993-1-1.");
constexpr const char* kEurocodeJoints = FIELD("Clauses without a standard are those of EN 1993-1-8.");

const char* const kNotes[] = {
    FIELD("the gable's posts are guided at the head in upright slots: the rafter does not rest on them"),
    FIELD("the posts' head forces go through the rafter's stiffeners there into the roof's bracing"),
    FIELD("the cladding has to be of a kind that holds: a trapezoidal sheet screwed in every trough; standing seams and glass do not"),
    FIELD("under suction the free flange is held by the sag rods and the cleats alone; the cladding's help against twisting is not counted"),
    FIELD("the sag rods have to end in the ridge or a strut there: their pull goes over it to the other side"),
    FIELD("running on over three spans or more, all loaded; the splices off the supports take the moment there"),
    FIELD("as a post of the bracing it is taken pinned at the frames, buckling between them and between the sag rods"),
    FIELD("a channel's load beside its shear centre twists it: the cladding and the cleats have to hold it"),
    FIELD("the wall's diagonal is slender: it rattles and sags unless drawn tight"),
    FIELD("the wall's diagonals stand steeper than 60°: more tiers"),
    FIELD("the diagonals work in tension alone; of each cross the pressed one is left out"),
    FIELD("the full wind stands beside the rafters' and columns' largest forces: on the safe side"),
    FIELD("one braced bay: the purlins and rails take the wind of the far gable to it"),
    FIELD("the columns of the braced bay and their anchors have this much more to carry, up and down"),
    FIELD("the eccentricity is out of -0.55 h0 to 0.25 h0 (7.1.5(5))"),
    FIELD("a brace stands flatter than 30° (7.1.2(3))"),
    FIELD("the gap is smaller than the two braces' walls together (7.1.2(6))"),
    FIELD("the overlap is under 25 % (7.1.2(5))"),
    FIELD("a wall is thinner than 2.5 mm (7.1.1(5))"),
    FIELD("a brace narrower than 0.2 of the chord"),
    FIELD("the chord's wall is out of the range of the tables"),
    FIELD("a brace's wall is out of the range of the tables"),
    FIELD("a brace too narrow (or, round, too wide) for the chord (Tab. 7.8)"),
    FIELD("a brace's wall is too slender (Tab. 7.8)"),
    FIELD("the chord's wall is too slender (Tab. 7.8)"),
    FIELD("the chord is too flat or too tall (Tab. 7.8)"),
    FIELD("the gap is out of 0.5 to 1.5 of b0 (1 - β) (Tab. 7.8)"),
    FIELD("out of the range the tables hold for: the resistances are not to be relied on"),
    FIELD("steel over S355: the resistances are to be taken times 0.9 (EN 1993-1-12)"),
    FIELD("the weld goes all round each brace; at its toe a cut edge of 45° and more is a butt weld"),
    FIELD("the brace run over has its hidden toe welded first when the braces' upright forces differ by over 20 %"),
    FIELD("the loads between the top chord's nodes bend it; the eccentricity of the joints is in them, not in the chords' moments"),
    FIELD("the bottom chord has to be held sideways at the distance given: it is pressed when the wind lifts the roof"),
    FIELD("the top chord is broken at the ridge: a splice or a mitre there is not in this check"),
    FIELD("where a post meets two diagonals only the two diagonals are in the joint's check"),
    FIELD("a bridge crane with four wheels, one crane on the runway; the maker's own wheel loads are to be put in place of these when known"),
    FIELD("the girder is single on its brackets: over two spans the wheels lift its far end and tire its supports"),
    FIELD("the rail is welded or clamped tight to the flange and worn by a quarter of its height"),
    FIELD("where the wheels stand so far apart that each makes its own cycle, take the damage class one higher"),
    FIELD("the column needs stiffeners level with the bracket's flanges; its buffers and their force (EN 1991-3 2.11) are another check"),
    FIELD("the push along the runway goes to the wall's bracing"),
    FIELD("the wall is too thin for the anchors: hef, the head and the cover"),
    FIELD("a push along the beam goes straight into the wall: only its shear is in the anchors"),
    FIELD("anchors cast in with heads; drilled ones go by their maker's approval (ETA)"),
    FIELD("the plate is taken stiff, flat on the wall without grout; with grout the anchors bend as well"),
    FIELD("the stringers are held sideways by the treads bolted to both; the first and the last tread are bolted to brackets"),
    FIELD("the landing hangs on the same stringers, bent at the knee: a full strength weld there"),
    FIELD("a stair to machinery (EN ISO 14122-3); a building's way out goes by the building rules of the country"),
    FIELD("the steps' limits are common ones of building rules: the country's own decide"),
    FIELD("headroom of 2300 mm over the steps, a knee rail and a toe plate of 100 mm on the landing are to be kept"),
    FIELD("the stringers do not cover the treads' ends: they stand out %1 mm under them"),
    FIELD("the floor swings under 4 Hz: steps are felt on it"),
    FIELD("the bracing's diagonals work in tension alone; it takes a leaning of 1/200 and a tenth of the load sideways"),
    FIELD("the girder's top flange is held at each bracket by a plate from the column, its holes long along the girder: the girder may shorten and turn on its bearing"),
    FIELD("the platform is braced both ways, or held by the building: its columns do not sway; the sideways force is given for that"),
    FIELD("the joists' top flanges are free between the main beams; a grating clipped on does not hold them"),
    FIELD("the beams hang on the columns with 100 mm of eccentricity"),
};

// Names the engines give in English, looked up as they are.
[[maybe_unused]] const char* const kWords[] = {
    FIELD("Roof diagonal"), FIELD("Roof post"), FIELD("Wall diagonal"), FIELD("Eaves strut"),
    FIELD("the chord's face"), FIELD("the chord's side walls"), FIELD("the chord in shear"), FIELD("the brace itself"), FIELD("punching through the chord"),
    FIELD("riser"), FIELD("clear width"), FIELD("steps in one flight"), FIELD("railing's height"), FIELD("angle"), FIELD("height of one flight"), FIELD("160: the rolled section alone"), FIELD("90: holes with bolts that are not preloaded"),
    FIELD("80: a stiffener welded on, up to 50 mm thick"), FIELD("71: a stiffener or a cleat welded on, 50 to 80 mm"), FIELD("56: a longitudinal attachment over 100 mm"), FIELD("36: a cover plate's end"), FIELD("between the posts"),
};

JointReport begin(const Writer& tr, const std::string& subtitle, const char* standard) {
    JointReport out = start(tr, subtitle);
    out.title = tr("Calculation of a structure");
    out.standard = standard;
    return out;
}
void check(JointReport& out, const std::string& name, double acting, double resistance, const char* unit, double use, const char* clause, int decimals = 1) {
    out.checks.push_back({name, num(acting, decimals), num(resistance, decimals), unit, std::min(use, 99.0), clause});
}
void only(JointReport& out, const std::string& name, double use, const char* clause) { out.checks.push_back({name, "", "", "", std::min(use, 99.0), clause}); }

using Pen = ReportFigure::Pen;
void frame(ReportFigure& f, std::vector<Point2> points, Pen pen = Pen::Heavy, bool dashed = false) { f.lines.push_back({std::move(points), pen, dashed}); }
void box(ReportFigure& f, double x0, double y0, double x1, double y1, Pen pen = Pen::Heavy) { frame(f, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}, {x0, y0}}, pen); }
// A bar with its force: blue pulled, red pushed.
void bar(ReportFigure& f, Point2 a, Point2 b, double force, double most, bool label = true) {
    const bool idle = std::fabs(force) < 0.005 * most;
    frame(f, {a, b}, idle ? Pen::Light : force > 0.0 ? Pen::Good : Pen::Bad);
    if (label && !idle) f.labels.push_back({{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0}, num(force, 0), 1, force > 0.0 ? Pen::Good : Pen::Bad});
}

const std::vector<ToolboxKind>& purlinKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::IBeam, ToolboxKind::ZPurlin, ToolboxKind::CPurlin, ToolboxKind::WideBeamA, ToolboxKind::WideBeamB, ToolboxKind::Channel, ToolboxKind::ChannelN, ToolboxKind::SquareTube, ToolboxKind::RectTube, ToolboxKind::HotSquareTube, ToolboxKind::HotRectTube};
    return all;
}
const std::vector<ToolboxKind>& braceKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::EqualAngle, ToolboxKind::UnequalAngle, ToolboxKind::SquareTube, ToolboxKind::HotSquareTube, ToolboxKind::RoundTube};
    return all;
}
const std::vector<std::pair<std::string, const char*>>& terrains() {
    static const std::vector<std::pair<std::string, const char*>> all = {{"0", FIELD("0: the sea and its coast")}, {"1", FIELD("I: lakes, flat land without obstacles")}, {"2", FIELD("II: low plants, single obstacles")}, {"3", FIELD("III: villages, suburbs, forest")}, {"4", FIELD("IV: towns")}};
    return all;
}
std::vector<std::string> anchorSizes() {
    std::vector<std::string> out;
    for (const BoltSize& b : boltSizes()) out.push_back(b.name);
    return out;
}

// --- Purlins and rails ---------------------------------------------------------------------------

class PurlinStudy : public SteelStudy {
public:
    Purlin p;
    int zone = 1, spans = 0;
    explicit PurlinStudy(bool rail) {
        p.rail = rail;
        if (rail) p.size = "180", p.sagRods = 1;
        else p.size = "180";
    }
    const char* id() const override { return p.rail ? "wall_rail" : "purlin"; }
    const char* title() const override { return p.rail ? FIELD("Wall rail") : FIELD("Purlin"); }
    const char* about() const override {
        return p.rail ? "A rail of a hall's wall: the wind both ways and the cladding's weight, bending about both axes with buckling, deflection and its cleat, by EN 1991-1-4, EN 1993-1-1 and -1-8."
                      : "A purlin of a hall's roof: its own weight, snow, wind both ways and a man on it, bending about both axes with lateral-torsional buckling under suction, deflection and its cleat, by EN 1991-1-1, -1-3, -1-4, EN 1993-1-1 and -1-8.";
    }
    std::vector<SteelField> fields() override {
        Form f;
        f.group(FIELD("Section")).profile("profile", FIELD("Profile"), p.kind, p.size, purlinKinds()).grade("grade", p.grade);
        f.group(FIELD("Geometry")).number("span", FIELD("Between the frames"), p.span, "mm", 500, 15000, 0);
        f.choice("spans", FIELD("Runs over"), spans, {{"1", FIELD("one span, simply supported")}, {"2", FIELD("two spans")}, {"3", FIELD("three spans or more")}}).when([this] { return !isColdFormed(p.kind); });
        f.number("pitch", p.rail ? FIELD("Between the rails") : FIELD("Between the purlins"), p.pitch, "mm", 100, 6000, 0);
        if (!p.rail) f.number("slope", FIELD("Roof's slope"), p.slope, "°", 0, 60);
        f.whole("sag_rods", FIELD("Sag rods in each span"), p.sagRods, 0, 3).flag("held", FIELD("The cladding holds its flange"), p.held);
        f.group(FIELD("Actions")).number("cladding", FIELD("Cladding"), p.cladding, "kN/m²", 0, 5, 2);
        if (!p.rail) f.number("snow", FIELD("Snow on the ground, sk"), p.snow, "kN/m²", 0, 10, 2).number("exposure", FIELD("Snow: exposure and thermal factor, Ce Ct"), p.exposure, "", 0.5, 1.5, 2).number("imposed", FIELD("People on the roof, category H"), p.imposed, "kN/m²", 0, 5, 2);
        f.number("wind", FIELD("Wind's basic speed, vb"), p.wind, "m/s", 0, 60).choice("terrain", FIELD("Terrain"), p.terrain, terrains()).number("height", FIELD("Height of the hall"), p.height, "mm", 1000, 60000, 0);
        if (p.rail) f.number("hall_span", FIELD("Hall's width along the wind"), p.hallSpan, "mm", 2000, 100000, 0);
        if (p.rail) f.choice("zone", FIELD("Place on the wall"), zone, {{"middle", FIELD("the middle, zone B")}, {"edge", FIELD("by the corner, zone A")}});
        else f.choice("zone", FIELD("Place on the roof"), zone, {{"middle", FIELD("the middle, zone H")}, {"edge", FIELD("by the eaves or the gable, zone G")}, {"corner", FIELD("at the corner, zone F")}});
        f.number("inside_pressure", FIELD("Wind's pressure inside, cpi"), p.insidePressure, "", 0, 0.9, 2).number("inside_suction", FIELD("Wind's suction inside, cpi"), p.insideSuction, "", -0.9, 0, 2);
        f.number("axial", FIELD("Compression as a post of the bracing"), p.axial, "kN", 0, 1000);
        f.number("limit", FIELD("Deflection: span divided by"), p.limit, "", 50, 1000, 0);
        f.group(FIELD("Cleat")).bolt(p.bolt, p.boltClass).number("cleat", FIELD("Cleat's thickness"), p.cleat, "mm", 3, 40).number("cleat_width", FIELD("Cleat's width"), p.cleatWidth, "mm", 40, 400, 0).number("weld", FIELD("Its welds' throat"), p.weld, "mm", 2, 20);
        return f.take();
    }
    void take(const Purlin& q) { p = q, spans = q.spans - 1, zone = static_cast<int>(q.zone); }
    Purlin given() const {
        Purlin q = p;
        q.spans = spans + 1;
        q.zone = static_cast<PurlinZone>(zone);
        return q;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designPurlin(given());
        if (found) p = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return purlinModel(given(), error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkPurlin(given());
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr(title()) + " " + nameOf(p.kind, p.size) + ", " + num(p.span / 1000.0, 1) + " m", "EN 1993-1-1");
        giveFields(out, tr, fields());
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("Peak pressure"), "qp", num(c->pressure.qp, 3), "kN/m²", "EN 1991-1-4 4.5"});
        work.lines.push_back({tr("Wind's coefficients onto it / off it, with the inside"), "cpe - cpi", num(c->cpDown, 2) + " / " + num(c->cpUp, 2), "", "EN 1991-1-4 7.2"});
        if (!p.rail) work.lines.push_back({tr("Snow on the roof"), "s", num(c->snowOnRoof, 2), "kN/m²", "EN 1991-1-3 5.2"});
        work.lines.push_back({tr("Its own weight"), "g", num(c->own, 3), "kN/m", ""});
        for (const PurlinCase& each : c->cases)
            work.lines.push_back({each.name + ": " + tr("load along the web / across it, moment"), "", num(each.qz, 2) + " / " + num(each.qy, 2) + " kN/m, " + num(std::max(std::fabs(each.field), std::fabs(each.support))) + " kN·m", "", ""});
        const PurlinCase& worst = c->cases[static_cast<std::size_t>(c->worstCase)];
        work.lines.push_back({tr("Decisive") + ": " + worst.name, "My / Mz", num(std::max(std::fabs(worst.field), std::fabs(worst.support))) + " / " + num(worst.across, 2), "kN·m", ""});
        if (!c->cold) {
            work.lines.push_back({tr("Section class"), "", std::to_string(worst.member.sectionClass), "", "5.5"});
            work.lines.push_back({tr("Resistance in bending, strong / weak axis"), "Mc,y / Mc,z", num(worst.member.McRdY) + " / " + num(worst.member.McRdZ), "kN·m", "6.2.5"});
            work.lines.push_back({tr("Lateral-torsional buckling: reduction / moment"), "χLT / Mb,Rd", num(worst.member.chiLT, 3) + " / " + num(worst.member.MbRd), "kN·m", "6.3.2"});
        }
        out.sections.push_back(std::move(work));
        if (c->cold) {
            const ColdSection& e = *c->cold;
            const ColdUse& u = worst.cold;
            ReportSection thin{tr("Cold-formed section, S350GD+Z"), {}};
            thin.lines.push_back({tr("Steel without its zinc"), "t", num(e.t, 2), "mm", "EN 1993-1-3 3.2.4"});
            thin.lines.push_back({tr("Effective parts: pressed flange / lip / web"), "ρ", num(e.flange, 2) + " / " + num(e.lip, 2) + " / " + num(e.web, 2), "", "EN 1993-1-5 4.4"});
            thin.lines.push_back({tr("Edge of the flange buckling with its lip"), "χd", num(e.stiffener, 2), "", "EN 1993-1-3 5.5.3.2"});
            thin.lines.push_back({tr("Section modulus: effective / whole"), "Weff,y / Wy", num(e.Weff / 1000.0) + " / " + num(e.Wgross / 1000.0), "cm³", ""});
            thin.lines.push_back({tr("Second moment of area: effective / whole"), "Ieff,y / Iy", num(e.Ieff / 1e4, 0) + " / " + num(e.Igross / 1e4, 0), "cm⁴", ""});
            thin.lines.push_back({tr("Resistance in bending"), "Mc,Rd", num(worst.member.McRdY), "kN·m", "EN 1993-1-3 6.1.4"});
            thin.lines.push_back({tr("Free flange: its share of the load sideways / the sheet's spring"), "kh / K", num(u.kh, 3) + " / " + num(u.K, 4) + " N/mm²", "", "EN 1993-1-3 10.1.4.1, 10.1.5"});
            thin.lines.push_back({tr("Free flange: buckling length / reduction"), "lfz / χLT", num(u.length, 0) + " mm / " + num(u.chi, 2), "", "EN 1993-1-3 10.1.4.2"});
            out.sections.push_back(std::move(thin));
            const auto most = [&](double ColdUse::* what) {
                const PurlinCase* found = &c->cases.front();
                for (const PurlinCase& each : c->cases)
                    if (each.cold.*what > found->cold.*what) found = &each;
                return found;
            };
            const PurlinCase *held = most(&ColdUse::held), *loose = most(&ColdUse::free), *buckles = most(&ColdUse::buckling);
            only(out, tr("Bending of the effective section") + " (" + held->name + ")", held->cold.held, "EN 1993-1-3 6.1.4");
            if (loose->cold.free > 0.0) only(out, tr("Free flange bent sideways as well") + " (" + loose->name + ")", loose->cold.free, "EN 1993-1-3 10.1.4.1");
            if (buckles->cold.buckling > 0.0) only(out, tr("Free flange buckling") + " (" + buckles->name + ")", buckles->cold.buckling, "EN 1993-1-3 10.1.4.2");
        } else {
            only(out, tr("Bending about both axes with buckling") + " (" + worst.name + ")", worst.use, "6.2.9, 6.3.3");
        }
        double shear = 0.0;
        for (const PurlinCase& each : c->cases) shear = std::max(shear, each.shear);
        check(out, tr("Shear"), shear, worst.member.VplRd, "kN", shear / worst.member.VplRd, c->cold ? "EN 1993-1-3 6.1.5" : "6.2.6");
        check(out, tr("Deflection") + " (" + c->deflectionCase + ")", c->deflection, p.span / p.limit, "mm", c->useDeflection, "EN 1990 A1.4.3");
        check(out, tr("Cleat's bolts in shear"), c->boltForce, c->bolts, "kN", c->useBolts, "EN 1993-1-8 Tab. 3.4");
        check(out, tr("Bearing on the web or the cleat"), c->boltForce, c->bearing, "kN", c->useBearing, "EN 1993-1-8 Tab. 3.4");
        check(out, tr("Cleat bent across"), c->cleatMoment, c->cleatBending, "kN·m", c->useCleat, "6.2.5", 2);
        only(out, tr("Cleat's welds"), c->useWelds, "EN 1993-1-8 4.5.3.3");
        finish(out, tr, translate, c->worst, c->notes, kEurocode3);
        return out;
    }
};

// --- Bracing ---------------------------------------------------------------------------------------

class BracingStudy : public SteelStudy {
public:
    HallBracing b;
    const char* id() const override { return "hall_bracing"; }
    const char* title() const override { return FIELD("Hall's bracing"); }
    const char* about() const override {
        return "A hall's wind bracing: the girder in the roof taking the wind on the gables and holding the rafters straight (EN 1991-1-4, EN 1993-1-1 5.3.3), the crossed diagonals of the walls, their posts and the bolts of their ends, the sway.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Geometry"))
            .number("span", FIELD("Span between the columns' axes"), b.span, "mm", 2000, 60000, 0)
            .number("eaves", FIELD("Height of the eaves"), b.eaves, "mm", 1000, 20000, 0)
            .number("slope", FIELD("Roof's slope"), b.slope, "°", 0, 45)
            .number("spacing", FIELD("Between the frames"), b.spacing, "mm", 1000, 15000, 0)
            .whole("bays", FIELD("Bays along the hall"), b.bays, 1, 60)
            .whole("braced", FIELD("Bays that are braced"), b.braced, 1, 10)
            .whole("panels", FIELD("Panels of the roof's girder, even"), b.panels, 2, 40)
            .whole("tiers", FIELD("Crosses one over the other in the wall"), b.tiers, 1, 6)
            .group(FIELD("Sections"))
            .profile("roof", FIELD("Roof's diagonals"), b.roofKind, b.roofSize, braceKinds())
            .profile("wall", FIELD("Walls' diagonals"), b.wallKind, b.wallSize, braceKinds())
            .profile("post", FIELD("Posts and eaves struts"), b.postKind, b.postSize, tubeKinds())
            .grade("grade", b.grade)
            .bolt(b.bolt, b.boltClass)
            .group(FIELD("Actions"))
            .number("wind", FIELD("Wind's basic speed, vb"), b.wind, "m/s", 0, 60)
            .choice("terrain", FIELD("Terrain"), b.terrain, terrains())
            .flag("friction", FIELD("The wind's friction along the roof and walls"), b.friction)
            .number("rafter_moment", FIELD("Rafter's design moment"), b.rafterMoment, "kN·m", 0, 20000)
            .number("rafter_axial", FIELD("Rafter's design axial force"), b.rafterAxial, "kN", 0, 5000)
            .number("rafter_height", FIELD("Rafter's height"), b.rafterHeight, "mm", 80, 2000, 0)
            .number("column_axial", FIELD("Column's design axial force"), b.columnAxial, "kN", 0, 20000)
            .number("crane", FIELD("Crane's push along the hall"), b.crane, "kN", 0, 1000)
            .number("quake", FIELD("An earthquake along the whole hall, design (0: none)"), b.quake, "kN", 0, 50000)
            .number("heat", FIELD("Warmer and colder than when it was put up (0: not counted)"), b.heat, "K", 0, 80, 0)
            .number("sway_limit", FIELD("Sway of the wall: height divided by"), b.swayLimit, "", 50, 2000, 0)
            .take();
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designBracing(b);
        if (found) b = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return bracingModel(b, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkBracing(b);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Hall's bracing") + " " + num(b.span / 1000.0, 1) + " x " + num(b.bays * b.spacing / 1000.0, 1) + " m", "EN 1993-1-1");
        giveFields(out, tr, fields());
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("Peak pressure"), "qp", num(c->pressure.qp, 3), "kN/m²", "EN 1991-1-4 4.5"});
        work.lines.push_back({tr("Wind on both gables together"), "", num(c->gable, 2), "kN/m²", "EN 1991-1-4 Tab. 7.1"});
        work.lines.push_back({tr("Friction on the whole hall"), "Ffr", num(c->rubbing), "kN", "EN 1991-1-4 7.5"});
        work.lines.push_back({tr("Wind on one girder, design"), "", num(c->windLoad, 2), "kN/m", ""});
        work.lines.push_back({tr("Rafters' initial bow / the girder's deflection"), "e0 / δq", num(c->bow) + " / " + num(c->sag), "mm", "5.3.3"});
        work.lines.push_back({tr("Load that holds the rafters straight"), "qd", num(c->steady, 2), "kN/m", "(5.13)"});
        work.lines.push_back({tr("On each eaves"), "R", num(c->reaction), "kN", ""});
        work.lines.push_back({tr("From the leaning of the columns"), "φ ΣN", num(c->sway), "kN", "5.3.2"});
        work.lines.push_back({tr("On top of one braced bay of the wall"), "", num(c->wallForce), "kN", ""});
        work.lines.push_back({tr("More in the columns of that bay, up and down"), "", num(c->columnMore), "kN", ""});
        if (b.quake > 0.0) work.lines.push_back({tr("An earthquake along the whole hall / on one braced bay of the wall, design"), "", num(b.quake) + " / " + num(c->quakeWall), "kN", "EN 1998-1 4.3.3.2"});
        if (b.heat > 0.0) work.lines.push_back({tr("A bay longer or shorter by its temperature / what the bolts' holes give"), "", num(c->stretch) + " / " + num(b.slack), "mm", "EN 1991-1-5 6.1"});
        if (c->heatForce > 0.0) work.lines.push_back({tr("What the temperature puts on a braced bay of the wall, characteristic"), "", num(c->heatForce), "kN", ""});
        out.sections.push_back(std::move(work));
        for (const BracingBar& each : c->bars) {
            const std::string name = tr(each.name.c_str()) + " (" + num(each.length / 1000.0, 2) + " m)";
            check(out, name, std::fabs(each.force), each.resistance, "kN", each.use, each.clause.c_str());
            if (each.bolts > 0) check(out, name + ": " + std::to_string(each.bolts) + "\xC3\x97 " + b.bolt + ", " + tr("net section and bolts"), std::fabs(each.force), each.jointResistance, "kN", each.useJoint, "EN 1993-1-8 3.4 - 3.10");
        }
        check(out, tr("Sway of the wall"), c->drift, b.eaves / b.swayLimit, "mm", c->useDrift, "EN 1990 A1.4.3");
        if (b.quake > 0.0) check(out, tr("Sway of the wall in an earthquake"), c->quakeDrift, 0.0075 * b.eaves, "mm", c->useQuakeDrift, "EN 1998-1 4.4.3.2");
        finish(out, tr, translate, c->worst, c->notes, kEurocode3);
        ReportFigure plan;
        plan.caption = tr("The roof's girder seen from above with its forces, kN (+ pulls)");
        double most = 1.0;
        for (const auto& d : c->plan) most = std::max(most, std::fabs(d.force));
        for (const auto& d : c->plan) bar(plan, {d.x0, d.y0}, {d.x1, d.y1}, d.force, most);
        out.figures.push_back(std::move(plan));
        return out;
    }
};

// --- Hollow section joints ---------------------------------------------------------------------------

ReportSection tubeWork(const TubeCheck& c, const Writer& tr, bool pair) {
    ReportSection work{tr("Worked out"), {}};
    work.lines.push_back({tr("Widths of the braces to the chord's / the chord's slenderness"), "β / γ", num(c.beta, 2) + " / " + num(c.gamma, 1), "", "1.5"});
    work.lines.push_back({tr("Chord's stress to its strength / what it takes off"), "n / k", num(c.n, 2) + " / " + num(c.k, 2), "", "Tab. 7.2, 7.10"});
    if (pair) work.lines.push_back({tr("Eccentricity / its moment"), "e", num(c.eccentricity) + " mm / " + num(c.moment, 2) + " kN·m", "", "7.1.5"});
    if (c.overlap > 0.0) work.lines.push_back({tr("Overlap"), "λov", num(c.overlap, 0), "%", ""});
    for (const TubeMode& m : c.modes)
        work.lines.push_back({tr(m.name.c_str()), pair ? "N1,Rd / N2,Rd" : "N1,Rd", (m.resistance1 > 9e8 ? std::string("-") : num(m.resistance1)) + (pair ? " / " + (m.resistance2 > 9e8 ? std::string("-") : num(m.resistance2)) : std::string()), "kN", m.clause});
    work.lines.push_back({tr("Weld as strong as the brace"), "a", num(c.throat), "mm", "4.5.3.2, 7.3.1"});
    return work;
}

class TubeStudy : public SteelStudy {
public:
    TubeJoint j;
    int type = 2;
    TubeStudy() { j.weld = 5.0; j.gap = 25.0; }
    const char* id() const override { return "tube_joint"; }
    const char* title() const override { return FIELD("Hollow section joint"); }
    const char* about() const override {
        return "A welded joint of hollow sections, one or two braces on a chord (T, Y, X, K, N), with a gap or an overlap: every mode of failure of EN 1993-1-8 chapter 7, the range of validity, the eccentricity and the weld.";
    }
    std::vector<SteelField> fields() override {
        const auto pair = [this] { return type == 2; };
        // Of another kind the second brace starts as the first one.
        const auto sizes = toolboxSizes(j.braceKind);
        if (std::find(sizes.begin(), sizes.end(), j.brace2) == sizes.end()) j.brace2 = j.brace1;
        return Form()
            .group(FIELD("Joint"))
            .choice("type", FIELD("Kind"), type, {{"y", FIELD("T, Y: one brace")}, {"x", FIELD("X: a brace on each side")}, {"k", FIELD("K, N: two braces on one side")}})
            .profile("chord", FIELD("Chord"), j.chordKind, j.chordSize, tubeKinds())
            .profile("brace1", FIELD("Brace 1"), j.braceKind, j.brace1, tubeKinds())
            .text("brace2", FIELD("Brace 2, of the same kind"), j.brace2, toolboxSizes(j.braceKind)).when(pair)
            .grade("grade", j.grade)
            .number("angle1", FIELD("Angle of brace 1 to the chord"), j.angle1, "°", 15, 90)
            .number("angle2", FIELD("Angle of brace 2 to the chord"), j.angle2, "°", 15, 90).when(pair)
            .number("gap", FIELD("Gap between the braces' toes (- overlap)"), j.gap, "mm", -500, 1000).when(pair)
            .number("weld", FIELD("Welds' throat"), j.weld, "mm", 1, 40)
            .group(FIELD("Forces"))
            .number("force1", FIELD("Force in brace 1 (+ pulls)"), j.force1, "kN", -20000, 20000)
            .number("force2", FIELD("Force in brace 2 (+ pulls)"), j.force2, "kN", -20000, 20000).when(pair)
            .number("chord_force", FIELD("Chord's force beside the joint (+ pulls)"), j.chordForce, "kN", -50000, 50000)
            .number("chord_moment", FIELD("Chord's moment there"), j.chordMoment, "kN·m", 0, 10000)
            .take();
    }
    TubeJoint given() const {
        TubeJoint q = j;
        q.type = static_cast<TubeJointKind>(type);
        const auto sizes = toolboxSizes(q.braceKind);
        if (std::find(sizes.begin(), sizes.end(), q.brace2) == sizes.end()) q.brace2 = q.brace1;
        return q;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return tubeJointModel(given(), error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const TubeJoint q = given();
        const auto c = checkTubeJoint(q);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        const bool pair = q.type == TubeJointKind::K;
        JointReport out = begin(tr, tr("Hollow section joint") + " " + nameOf(q.chordKind, q.chordSize) + " - " + nameOf(q.braceKind, q.brace1), "EN 1993-1-8");
        giveFields(out, tr, fields());
        out.sections.push_back(tubeWork(*c, tr, pair));
        check(out, tr("Brace 1") + ": " + tr(c->governs1.c_str()), std::fabs(q.force1), c->resistance1, "kN", c->use1, "7.4, 7.5");
        if (pair) check(out, tr("Brace 2") + ": " + tr(c->governs2.c_str()), std::fabs(q.force2), c->resistance2, "kN", c->use2, "7.4, 7.5");
        only(out, tr("Chord at the joint"), c->chordUse, "7.2.1");
        check(out, tr("Weld's throat needed / given"), c->throat, q.weld, "mm", c->useWeld, "4.5.3.2");
        if (!c->outside.empty()) only(out, tr("Range the tables hold for"), 1.01, "Tab. 7.1, 7.8");
        finish(out, tr, translate, c->worst, c->notes, kEurocodeJoints);
        return out;
    }
};

// --- The truss ------------------------------------------------------------------------------------------

class TrussStudy : public SteelStudy {
public:
    TubeTruss t;
    TrussStudy() { t.top = "100 x 100 x 5", t.bottom = "120 x 120 x 4", t.web = "60 x 60 x 3", t.gap = 35.0; }
    const char* id() const override { return "tube_truss"; }
    const char* title() const override { return FIELD("Truss of hollow sections"); }
    const char* about() const override {
        return "A truss girder welded of hollow sections, level or with a ridge: its forces under the load and the wind's lift, every bar in section and buckling (EN 1993-1-1, Annex BB.1), every joint (EN 1993-1-8 chapter 7), the deflection.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Geometry"))
            .number("span", FIELD("Span"), t.span, "mm", 2000, 80000, 0)
            .number("height", FIELD("Height between the chords' axes at the ends"), t.height, "mm", 200, 8000, 0)
            .number("rise", FIELD("Higher in the middle by"), t.rise, "mm", 0, 8000, 0)
            .whole("panels", FIELD("Panels of the top chord, even"), t.panels, 2, 40)
            .flag("posts", FIELD("Posts between the diagonals"), t.posts)
            .number("gap", FIELD("Gap between the diagonals' toes"), t.gap, "mm", -200, 500)
            .number("purlins", FIELD("Holds of the top chord sideways (0: every node)"), t.purlins, "mm", 0, 10000, 0)
            .number("bottom_holds", FIELD("Holds of the bottom chord sideways"), t.bottomHolds, "mm", 500, 80000, 0)
            .group(FIELD("Sections"))
            .profile("top", FIELD("Top chord"), t.topKind, t.top, tubeKinds())
            .profile("bottom", FIELD("Bottom chord"), t.bottomKind, t.bottom, tubeKinds())
            .profile("web", FIELD("Diagonals"), t.webKind, t.web, tubeKinds())
            .grade("grade", t.grade)
            .group(FIELD("Actions"))
            .number("load", FIELD("Design load on the top chord, down"), t.load, "kN/m", 0, 500, 2)
            .number("uplift", FIELD("Design load of the wind's lift (- up)"), t.uplift, "kN/m", -500, 0, 2)
            .number("service", FIELD("Characteristic load, for the deflection"), t.service, "kN/m", 0, 500, 2)
            .number("limit", FIELD("Deflection: span divided by"), t.limit, "", 50, 1000, 0)
            .take();
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designTruss(t);
        if (found) t = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return trussModel(t, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkTruss(t);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Truss of hollow sections") + " " + num(t.span / 1000.0, 1) + " m", "EN 1993-1-1");
        giveFields(out, tr, fields());
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("On each support, down / up"), "R", num(c->reaction) + " / " + num(c->reactionUp), "kN", ""});
        work.lines.push_back({tr("Weight of the bars"), "", num(c->mass, 0), "kg", ""});
        out.sections.push_back(std::move(work));
        ReportSection forces{tr("Largest forces: pulled / pushed, moment"), {}};
        const std::vector<std::pair<std::string, const char*>> roles = {{"top", FIELD("Top chord")}, {"bottom", FIELD("Bottom chord")}, {"diagonal", FIELD("Diagonals")}, {"post", FIELD("Posts")}};
        for (const auto& [role, name] : roles) {
            double pull = 0.0, push = 0.0, moment = 0.0, use = -1.0;
            for (const TrussBar& each : c->bars) {
                if (each.role != role) continue;
                pull = std::max({pull, each.force, each.forceUp});
                push = std::max({push, -each.force, -each.forceUp});
                moment = std::max(moment, each.moment);
                use = std::max(use, each.use);
            }
            if (use < 0.0) continue;
            forces.lines.push_back({tr(name), "", num(pull) + " / " + num(push) + " kN, " + num(moment, 2) + " kN·m", "", ""});
            only(out, tr(name), use, "6.2, 6.3, BB.1");
        }
        out.sections.push_back(std::move(forces));
        if (c->worstJoint >= 0) {
            const TrussNodeCheck& n = c->joints[static_cast<std::size_t>(c->worstJoint)];
            ReportSection s = tubeWork(n.check, tr, n.joint.type == TubeJointKind::K);
            s.heading = tr("The joint used the most, at") + " " + num(c->nodes[static_cast<std::size_t>(n.node)].x / 1000.0, 2) + " m";
            out.sections.push_back(std::move(s));
            only(out, tr("The joint used the most") + ": " + tr((n.check.use1 >= n.check.use2 ? n.check.governs1 : n.check.governs2).c_str()), c->jointUse, "EN 1993-1-8 7");
        }
        check(out, tr("Deflection"), c->deflection, t.span / t.limit, "mm", c->useDeflection, "EN 1990 A1.4.3");
        std::vector<std::string> notes = c->notes;
        if (c->worstJoint >= 0) for (const std::string& each : c->joints[static_cast<std::size_t>(c->worstJoint)].check.outside) notes.insert(notes.begin(), each);
        finish(out, tr, translate, c->worst, notes, kEurocode3);
        ReportFigure picture;
        picture.caption = tr("Forces under the load, kN (+ pulls)");
        double most = 1.0;
        for (const TrussBar& each : c->bars) most = std::max(most, std::fabs(each.force));
        for (const TrussBar& each : c->bars) {
            const FrameNode &a = c->nodes[static_cast<std::size_t>(each.a)], &b = c->nodes[static_cast<std::size_t>(each.b)];
            bar(picture, {a.x, a.y}, {b.x, b.y}, each.force, most, c->bars.size() <= 60);
        }
        out.figures.push_back(std::move(picture));
        return out;
    }
};

// --- The crane's runway ------------------------------------------------------------------------------------

class CraneStudy : public SteelStudy {
public:
    CraneRunway r;
    const char* id() const override { return "crane_runway"; }
    const char* title() const override { return FIELD("Crane runway"); }
    const char* about() const override {
        return "The runway girder of a top running bridge crane with its bracket: the wheels' forces with their dynamic factors (EN 1991-3), bending about both axes, buckling, the web under a wheel (EN 1993-6, EN 1993-1-5), deflections, fatigue by the crane's class (EN 1993-1-9), and the reactions that portal_frame takes as crane_most, crane_least and crane_across.";
    }
    std::vector<SteelField> fields() override {
        std::vector<std::pair<std::string, const char*>> details;
        for (const auto& [range, name] : craneDetails()) details.push_back({given(range), name});
        return Form()
            .group(FIELD("Crane"))
            .number("capacity", FIELD("Hoist load"), r.capacity, "kN", 1, 5000)
            .number("bridge", FIELD("Bridge's weight"), r.bridge, "kN", 1, 5000)
            .number("crab", FIELD("Crab's weight"), r.crab, "kN", 0, 1000)
            .number("crane_span", FIELD("Between the runway's two rails"), r.craneSpan, "mm", 1000, 60000, 0)
            .number("approach", FIELD("Hook's least distance from the rail"), r.approach, "mm", 0, 5000, 0)
            .number("wheels", FIELD("Between the two wheels on a rail"), r.wheels, "mm", 200, 10000, 0)
            .number("hoist_speed", FIELD("Hoisting speed"), r.hoistSpeed, "m/min", 0, 100)
            .choice("hoisting", FIELD("Hoisting class"), r.hoisting, {{"HC1", "HC1"}, {"HC2", "HC2"}, {"HC3", "HC3"}, {"HC4", "HC4"}})
            .choice("damage", FIELD("Class of fatigue"), r.damage, {{"S0", "S0"}, {"S1", "S1"}, {"S2", "S2"}, {"S3", "S3"}, {"S4", "S4"}, {"S5", "S5"}, {"S6", "S6"}, {"S7", "S7"}, {"S8", "S8"}, {"S9", "S9"}})
            .group(FIELD("Runway girder"))
            .profile("girder", FIELD("Profile"), r.kind, r.size, beamKinds())
            .grade("grade", r.grade)
            .number("span", FIELD("Between the brackets"), r.span, "mm", 1000, 20000, 0)
            .number("rail_height", FIELD("Rail's height"), r.railHeight, "mm", 10, 200)
            .number("rail_width", FIELD("Rail's width"), r.railWidth, "mm", 10, 200)
            .choice("detail", FIELD("Fatigue detail in the pulled flange"), r.detail, details)
            .number("limit", FIELD("Deflection down and sideways: span divided by"), r.limit, "", 100, 2000, 0)
            .group(FIELD("Bracket"))
            .profile("bracket", FIELD("Bracket"), r.bracketKind, r.bracketSize, beamKinds())
            .profile("column", FIELD("Column"), r.columnKind, r.columnSize, beamKinds())
            .number("off", FIELD("Rail off the column's axis"), r.off, "mm", 100, 3000, 0)
            .number("bracket_flange_weld", FIELD("Flange welds' throat"), r.bracketFlange, "mm", 2, 40)
            .number("bracket_web_weld", FIELD("Web welds' throat"), r.bracketWeb, "mm", 2, 40)
            .take();
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designRunway(r);
        if (found) r = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return runwayModel(r, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkRunway(r);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Crane runway") + " " + nameOf(r.kind, r.size) + ", " + given(r.capacity) + " kN", "EN 1993-6");
        giveFields(out, tr, fields());
        ReportSection loads{tr("Crane's forces"), {}};
        loads.lines.push_back({tr("Dynamic factors"), "φ1 / φ2 / φ5", num(c->phi1, 2) + " / " + num(c->phi2, 3) + " / " + num(c->phi5, 2), "", "EN 1991-3 2.6"});
        loads.lines.push_back({tr("One wheel, the load by its rail / far from it, static"), "Qr", num(c->wheelMost) + " / " + num(c->wheelLeast), "kN", "EN 1991-3 2.5"});
        loads.lines.push_back({tr("One wheel, dynamic"), "Qr,max", num(c->wheel), "kN", "EN 1991-3 2.6"});
        loads.lines.push_back({tr("Across by driving / by skewing"), "HT / HS", num(c->acceleration) + " / " + num(c->skew), "kN", "EN 1991-3 2.7"});
        loads.lines.push_back({tr("Along one rail"), "HL", num(c->along), "kN", "EN 1991-3 2.7.2"});
        loads.lines.push_back({tr("On the column, characteristic: by the crab / on the far one"), "", num(c->reactionMost) + " / " + num(c->reactionLeast), "kN", ""});
        loads.lines.push_back({tr("Across, on each column"), "", num(c->reactionAcross), "kN", ""});
        out.sections.push_back(std::move(loads));
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("Moments, strong / weak axis"), "My / Mz", num(c->my) + " / " + num(c->mz), "kN·m", ""});
        work.lines.push_back({tr("Lateral-torsional buckling: reduction / moment"), "χLT / Mb,Rd", num(c->member.chiLT, 3) + " / " + num(c->MbRd), "kN·m", "EN 1993-1-1 6.3.2"});
        work.lines.push_back({tr("Top flange alone, sideways"), "Mfl,Rd", num(c->topFlange), "kN·m", ""});
        work.lines.push_back({tr("A wheel's spread at the web / its stress there"), "leff / σoz", num(c->spread, 0) + " mm / " + num(c->stress), "N/mm²", "5.7.1"});
        work.lines.push_back({tr("Fatigue: a wheel / the factors for normal and shear stress"), "Qe / λ", num(c->fatigueWheel) + " kN / " + num(c->lambdaSigma, 3) + ", " + num(c->lambdaTau, 3), "", "EN 1991-3 2.12"});
        work.lines.push_back({tr("Bracket: moment / shear at the column"), "", num(c->bracketMoment) + " kN·m / " + num(c->bracketShear) + " kN", "", ""});
        out.sections.push_back(std::move(work));
        only(out, tr("Bending about both axes"), c->useBending, "EN 1993-1-1 6.2.9");
        only(out, tr("Lateral-torsional buckling with the push across"), c->useBuckling, "6.3.2");
        check(out, tr("Shear"), c->v, c->member.VplRd, "kN", c->useShear, "EN 1993-1-1 6.2.6");
        check(out, tr("Web under a wheel, equivalent stress"), std::max(c->equivalent, c->stress), c->member.fy, "N/mm²", c->useWeb, "7.5, EN 1993-1-1 (6.1)");
        only(out, tr("Web crushed by a wheel, with the bending"), c->usePatch, "EN 1993-1-5 6, 7.2");
        check(out, tr("Deflection down"), c->sag, std::min(r.span / r.limit, 25.0), "mm", c->useSag, "Tab. 7.2");
        check(out, tr("Deflection sideways, the top flange alone"), c->sway, r.span / r.limit, "mm", c->useSway, "Tab. 7.1");
        check(out, tr("Fatigue: normal stress"), c->rangeSigma, c->allowedSigma, "N/mm²", c->useSigma, "EN 1993-1-9 8");
        check(out, tr("Fatigue: shear stress"), c->rangeTau, c->allowedTau, "N/mm²", c->useTau, "EN 1993-1-9 8");
        check(out, tr("Fatigue: the web under the wheels"), c->rangeWheel, c->allowedWheel, "N/mm²", c->useWheel, "EN 1993-1-9 Tab. 8.10");
        check(out, tr("Plate that holds the top flange") + ", t " + given(c->holdPlate), c->holdForce, c->holdRd, "kN", c->holdForce / c->holdRd, "EN 1993-1-1 6.3.1");
        check(out, tr("its bolt M20 in long holes"), c->holdForce, c->holdBoltRd, "kN", c->holdForce / c->holdBoltRd, "EN 1993-1-8 Tab. 3.4");
        check(out, tr("its weld a4 to the column"), c->holdForce, c->holdWeldRd, "kN", c->holdForce / c->holdWeldRd, "EN 1993-1-8 4.5.3");
        only(out, tr("Bracket in bending and shear"), c->useBracket, "EN 1993-1-1 6.2");
        only(out, tr("Bracket's welds to the column"), c->useBracketWelds, "EN 1993-1-8 4.5.3.2");
        finish(out, tr, translate, c->worst, c->notes, FIELD("Clauses without a standard are those of EN 1993-6."));
        return out;
    }
};

// --- The beam on a wall --------------------------------------------------------------------------------------

class WallPlateStudy : public SteelStudy {
public:
    WallPlate p;
    const char* id() const override { return "beam_on_wall"; }
    const char* title() const override { return FIELD("Beam on a concrete wall"); }
    const char* about() const override {
        return "A beam's end on a concrete wall: a plate held by cast-in headed anchors with a fin plate welded on it. The anchors in tension and shear with every mode of EN 1992-4, the plate, the fin, its bolts and welds by EN 1993-1-8.";
    }
    std::vector<SteelField> fields() override {
        std::vector<std::string> classes, concretes;
        for (const BoltClass& each : boltClasses()) classes.push_back(each.name);
        for (const auto& [name, fck] : concreteClasses()) concretes.push_back(name);
        return Form()
            .group(FIELD("Beam"))
            .profile("beam", FIELD("Beam"), p.beamKind, p.beamSize, beamKinds())
            .grade("grade", p.grade)
            .number("shear", FIELD("Shear"), p.shear, "kN", 0, 5000)
            .number("pull", FIELD("Along the beam (+ off the wall)"), p.pull, "kN", -5000, 5000)
            .group(FIELD("Fin plate"))
            .bolt(p.bolt, p.boltClass)
            .whole("bolts", FIELD("Number of bolts"), p.bolts, 1, 10)
            .number("p1", FIELD("Bolts' pitch"), p.p1, "mm", 20, 300)
            .number("fin", FIELD("Fin plate's thickness"), p.fin, "mm", 4, 40)
            .number("fin_weld", FIELD("Its welds' throat"), p.finWeld, "mm", 2, 30)
            .number("line", FIELD("From the wall plate to the bolts"), p.line, "mm", 20, 400)
            .group(FIELD("Wall plate"))
            .number("tp", FIELD("Wall plate's thickness"), p.tp, "mm", 5, 100)
            .number("width", FIELD("Wall plate's width"), p.width, "mm", 60, 1000)
            .text("anchor", FIELD("Anchors"), p.anchor, anchorSizes())
            .text("anchor_class", FIELD("Anchors' class"), p.anchorClass, classes)
            .whole("rows", FIELD("Rows of two anchors"), p.rows, 2, 5)
            .number("pitch", FIELD("Between the rows"), p.pitch, "mm", 40, 1000)
            .number("gauge", FIELD("Between the two anchors of a row"), p.gauge, "mm", 40, 1000)
            .number("hef", FIELD("Embedment, hef"), p.hef, "mm", 40, 1000)
            .group(FIELD("Wall"))
            .text("concrete", FIELD("Concrete"), p.concrete, concretes)
            .flag("cracked", FIELD("Cracked concrete"), p.cracked)
            .number("wall", FIELD("Wall's thickness"), p.wall, "mm", 80, 3000)
            .number("side", FIELD("Outer anchors to the wall's side edge (0: far)"), p.side, "mm", 0, 5000)
            .number("below", FIELD("Lowest anchors to the wall's lower edge (0: far)"), p.below, "mm", 0, 5000)
            .take();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return wallPlateModel(p, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkWallPlate(p);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Beam on a concrete wall") + " " + nameOf(p.beamKind, p.beamSize), "EN 1992-4, EN 1993-1-8");
        giveFields(out, tr, fields());
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("Wall plate's height"), "", num(c->height, 0), "mm", ""});
        work.lines.push_back({tr("Moment on the anchors"), "V e", num(c->moment, 2), "kN·m", ""});
        work.lines.push_back({tr("Pressed zone at the plate's foot"), "", num(c->pressed), "mm", ""});
        for (std::size_t i = 0; i < c->pulls.size(); ++i) work.lines.push_back({tr("Pull on one anchor, row") + " " + std::to_string(i + 1), "NEd", num(c->pulls[i]), "kN", ""});
        out.sections.push_back(std::move(work));
        only(out, tr("Fin plate") + ": " + tr(c->fin->decides.c_str()), c->fin->use, "EN 1993-1-8 3.4 - 3.10");
        check(out, tr("anchor steel in tension"), c->NEd, c->NRds, "kN", c->useSteelN, "7.2.1.3");
        check(out, tr("pull-out"), c->NEd, c->NRdp, "kN", c->usePull, "7.2.1.5");
        check(out, tr("concrete cone"), c->NEdg, c->NRdc, "kN", c->useCone, "7.2.1.4");
        check(out, tr("anchor steel in shear"), c->VEd, c->VRds, "kN", c->useSteelV, "7.2.2.3");
        check(out, tr("pry-out"), p.shear, c->VRdcp, "kN", c->usePry, "7.2.2.4");
        if (c->VRdc > 0.0) check(out, tr("concrete edge"), p.shear / p.rows, c->VRdc, "kN", c->useEdge, "7.2.2.5");
        only(out, tr("steel, tension and shear"), c->useBothSteel, "7.2.3");
        only(out, tr("concrete, tension and shear"), c->useBoth, "7.2.3");
        check(out, tr("Wall plate in bending"), c->plateMoment, c->plateRd, "kN·m", c->usePlate, "EN 1993-1-8 6.2.4", 2);
        only(out, tr("Concrete pressed under the plate"), c->usePress, "EN 1992-1-1 6.7");
        finish(out, tr, translate, c->worst, c->notes, FIELD("Clauses without a standard are those of EN 1992-4."));
        return out;
    }
};

// --- Stairs -----------------------------------------------------------------------------------------------------

class StairsStudy : public SteelStudy {
public:
    SteelStairs s;
    StairsStudy() { s.size = "200", s.barHeight = 35.0, s.postSize = "42.4 x 3.2"; }
    const char* id() const override { return "steel_stairs"; }
    const char* title() const override { return FIELD("Stairs"); }
    const char* about() const override {
        return "Straight steel stairs with grating treads and a railing: the steps worked out from the height and the angle, the rules of EN ISO 14122-3 or of a building's way out, stringers, treads, posts and handrail checked by EN 1993-1-1 and EN 1991-1-1.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Geometry"))
            .number("rise", FIELD("Height from floor to floor"), s.rise, "mm", 300, 10000, 0)
            .number("width", FIELD("Clear width between the stringers"), s.width, "mm", 300, 4000, 0)
            .number("angle", FIELD("Angle asked for"), s.angle, "°", 15, 60)
            .whole("steps", FIELD("Number of risers (0: by the angle)"), s.steps, 0, 60)
            .number("going", FIELD("Going of a step (0: by 2h + g = 630)"), s.going, "mm", 0, 500, 0)
            .number("landing", FIELD("Landing at the top"), s.landing, "mm", 0, 5000, 0)
            .flag("public", FIELD("A building's way out, not a way to machinery"), s.publicUse)
            .group(FIELD("Stringers and treads"))
            .profile("stringer", FIELD("Stringers"), s.kind, s.size, {ToolboxKind::Channel, ToolboxKind::ChannelN, ToolboxKind::IBeam, ToolboxKind::RectTube})
            .grade("grade", s.grade)
            .number("bar_height", FIELD("Grating's bars: height"), s.barHeight, "mm", 10, 100)
            .number("bar_thick", FIELD("Grating's bars: thickness"), s.barThick, "mm", 1, 10)
            .number("bar_pitch", FIELD("Grating's bars: pitch"), s.barPitch, "mm", 5, 100)
            .group(FIELD("Railing"))
            .number("railing", FIELD("Railing's height"), s.railing, "mm", 500, 1500, 0)
            .number("posts", FIELD("Posts at most so far apart"), s.posts, "mm", 200, 3000, 0)
            .profile("post", FIELD("Railing's posts"), s.postKind, s.postSize, {ToolboxKind::RoundTube, ToolboxKind::SquareTube, ToolboxKind::HotSquareTube})
            .text("rail", FIELD("Handrail, a round tube"), s.railSize, toolboxSizes(ToolboxKind::RoundTube))
            .number("push", FIELD("Push on the handrail"), s.push, "kN/m", 0.1, 5, 2)
            .group(FIELD("Actions"))
            .number("load", FIELD("People on the steps"), s.load, "kN/m²", 0.5, 20, 2)
            .number("point", FIELD("One load on a tread"), s.point, "kN", 0.5, 20, 2)
            .number("limit", FIELD("Deflection: span divided by"), s.limit, "", 100, 1000, 0)
            .take();
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designStairs(s);
        if (found) s = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return stairsModel(s, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkStairs(s);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Stairs") + " " + given(s.rise) + " mm, " + std::to_string(c->steps) + " x " + num(c->riser) + " / " + given(c->going), "EN 1993-1-1");
        giveFields(out, tr, fields());
        ReportSection work{tr("Steps of the stairs"), {}};
        work.lines.push_back({tr("Risers / height of each"), "n / h", std::to_string(c->steps) + " / " + num(c->riser), "mm", ""});
        work.lines.push_back({tr("Going / stride"), "g / 2h + g", num(c->going, 0) + " / " + num(c->stride, 0), "mm", ""});
        work.lines.push_back({tr("Angle"), "α", num(c->angle), "°", ""});
        work.lines.push_back({tr("Length on the plan / along the slope"), "", num(c->run, 0) + " / " + num(c->flight, 0), "mm", ""});
        for (const auto& rule : c->rules) work.lines.push_back({tr(rule.name.c_str()) + (rule.kept ? std::string() : " - " + tr("not kept")), "", num(rule.value, 0) + " (" + rule.limit + ")", "", rule.clause});
        out.sections.push_back(std::move(work));
        ReportSection forces{tr("Worked out"), {}};
        forces.lines.push_back({tr("Dead weight on one stringer"), "g", num(c->dead, 2), "kN/m", ""});
        forces.lines.push_back({tr("Stringer: moment / shear"), "", num(c->my) + " kN·m / " + num(c->v) + " kN", "", ""});
        forces.lines.push_back({tr("Posts / between them"), "", std::to_string(c->railPosts) + " / " + num(c->postSpacing, 0) + " mm", "", ""});
        forces.lines.push_back({tr("On each end of a stringer, design"), "R", num(c->reaction), "kN", ""});
        out.sections.push_back(std::move(forces));
        check(out, tr("Stringer in bending with its axial force"), c->my, c->stringer.McRdY, "kN·m", c->stringer.useBendingY, "6.2.9");
        check(out, tr("Stringer in shear"), c->v, c->stringer.VplRd, "kN", c->stringer.useShear, "6.2.6");
        check(out, tr("Stringer's deflection"), c->sag, c->span / s.limit, "mm", c->useSag, "EN ISO 14122-3");
        only(out, tr("Tread's bars in bending"), c->treadUse, "6.2.5");
        check(out, tr("Tread's deflection"), c->treadSag, s.width / 300.0, "mm", c->treadSagUse, "EN ISO 14122-3");
        only(out, tr("Railing's post in bending"), c->usePost, "6.2.5");
        check(out, tr("Handrail's give at the post"), c->postMove, 30.0, "mm", c->usePostMove, "EN ISO 14122-3");
        only(out, tr("Post's two M12 bolts"), c->usePostBolt, "EN 1993-1-8 Tab. 3.4");
        only(out, tr("Handrail between the posts"), c->useRail, "6.2.5");
        only(out, tr("Anchors at the foot of each stringer") + ", 2\xC3\x97 " + c->fixing + " 5.8 / " + num(c->embedded, 0) + " mm", c->useFoot, "EN 1992-4 7.2");
        only(out, tr("Bolts at the top of each stringer") + ", 2\xC3\x97 " + c->fixing + " 8.8", c->useTop, "EN 1993-1-8 Tab. 3.4");
        const bool kept = std::all_of(c->rules.begin(), c->rules.end(), [](const auto& r) { return r.kept; });
        only(out, tr("Rules for safe steps"), kept ? 0.0 : 1.01, s.publicUse ? "" : "EN ISO 14122-3");
        finish(out, tr, translate, c->worst, c->notes, kEurocode3);
        return out;
    }
};

// --- The platform --------------------------------------------------------------------------------------------------

class PlatformStudy : public SteelStudy {
public:
    SteelPlatform p;
    PlatformStudy() { p.joist = "160", p.main = "240", p.column = "120"; }
    const char* id() const override { return "steel_platform"; }
    const char* title() const override { return FIELD("Platform"); }
    const char* about() const override {
        return "A steel platform: joists between two main beams on columns, under a grating. Bending with lateral-torsional buckling, deflections, the floor's frequency, the columns, and the fin plates of the joists and the main beams, by EN 1993-1-1 and -1-8.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Geometry"))
            .number("length", FIELD("Length, along the main beams"), p.length, "mm", 1000, 60000, 0)
            .number("width", FIELD("Width, along the joists"), p.width, "mm", 500, 12000, 0)
            .number("height", FIELD("Height of the floor"), p.height, "mm", 500, 12000, 0)
            .whole("bays", FIELD("Bays of the main beams"), p.bays, 1, 20)
            .number("joists", FIELD("Joists at most so far apart"), p.joists, "mm", 200, 4000, 0)
            .group(FIELD("Sections"))
            .profile("joist", FIELD("Joists"), p.joistKind, p.joist, beamKinds())
            .profile("main", FIELD("Main beams"), p.mainKind, p.main, beamKinds())
            .profile("column", FIELD("Columns"), p.columnKind, p.column, beamKinds())
            .grade("grade", p.grade)
            .bolt(p.bolt, p.boltClass)
            .flag("braced", FIELD("Braced with crossed angles in its sides and ends"), p.braced)
            .text("brace", FIELD("Bracing's angles"), p.brace, toolboxSizes(ToolboxKind::EqualAngle)).when([this] { return p.braced; })
            .group(FIELD("Actions"))
            .number("floor", FIELD("Floor's own weight"), p.floor, "kN/m²", 0, 20, 2)
            .number("load", FIELD("Load on the floor"), p.load, "kN/m²", 0.5, 50, 2)
            .number("point", FIELD("One load on a joist"), p.point, "kN", 0, 200, 2)
            .number("limit", FIELD("Deflection: span divided by"), p.limit, "", 100, 1000, 0)
            .group(FIELD("Earthquake"))
            .number("quake", FIELD("Ground acceleration agR (0: none)"), p.quake.ground, "g", 0, 0.6, 3).when([this] { return p.braced; })
            .choice("quake_ground", FIELD("Ground type"), p.quake.soil, {{"A", FIELD("A: rock")}, {"B", FIELD("B: very dense sand, gravel, stiff clay")}, {"C", FIELD("C: dense sand, gravel, stiff clay, deep")}, {"D", FIELD("D: loose sand, soft clay")}, {"E", FIELD("E: a soft layer 5 to 20 m on rock")}}).when([this] { return p.braced && p.quake.ground > 0.0; })
            .choice("quake_spectrum", FIELD("Spectrum"), p.quake.spectrum, {{"1", FIELD("type 1")}, {"2", FIELD("type 2, weak near earthquakes")}}).when([this] { return p.braced && p.quake.ground > 0.0; })
            .choice("quake_importance", FIELD("Importance class"), p.quake.importance, {{"1", FIELD("I: farm buildings")}, {"2", FIELD("II: ordinary buildings")}, {"3", FIELD("III: schools, halls for many people")}, {"4", FIELD("IV: hospitals, fire stations")}}).when([this] { return p.braced && p.quake.ground > 0.0; })
            .number("quake_load", FIELD("Share of its load that is there in an earthquake"), p.quakeLoad, "", 0, 1, 2).when([this] { return p.braced && p.quake.ground > 0.0; })
            .take();
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designPlatform(p);
        if (found) p = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return platformModel(p, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkPlatform(p);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Platform") + " " + num(p.length / 1000.0, 1) + " x " + num(p.width / 1000.0, 1) + " m", "EN 1993-1-1");
        giveFields(out, tr, fields());
        ReportSection work{tr("Worked out"), {}};
        work.lines.push_back({tr("Joists in a bay / between them"), "", std::to_string(c->joists) + " / " + num(c->pitch, 0) + " mm", "", ""});
        work.lines.push_back({tr("Joist: moment / shear"), "", num(c->joistMoment) + " kN·m / " + num(c->joistShear) + " kN", "", ""});
        work.lines.push_back({tr("Main beam: moment / shear"), "", num(c->mainMoment) + " kN·m / " + num(c->mainShear) + " kN", "", ""});
        work.lines.push_back({tr("Column's axial force"), "NEd", num(c->columnForce), "kN", ""});
        work.lines.push_back({tr("Sideways, for the bracing of each side"), "", num(c->sideForce), "kN", ""});
        if (p.braced) work.lines.push_back({tr("What the bracing adds to a column"), "", num(c->braceMore), "kN", ""});
        work.lines.push_back({tr("Floor's frequency"), "f", num(c->floorHz), "Hz", ""});
        work.lines.push_back({tr("Weight of the bars"), "", num(c->mass, 0), "kg", ""});
        const auto fin = [&](const FinPlateJoint& j) { return std::to_string(j.bolts) + "\xC3\x97 " + j.size + " " + j.boltClass + ", t " + given(j.tp); };
        work.lines.push_back({tr("Fin plates found: joist / main beam"), "", fin(c->joistFin) + " / " + fin(c->mainFin), "", "EN 1993-1-8"});
        out.sections.push_back(std::move(work));
        if (c->quakeWeight > 0.0) {
            out.sections.push_back(platformQuake(tr, *c));
            check(out, tr("Sway in an earthquake"), c->quakeDrift, 0.0075 * p.height, "mm", c->useQuakeDrift, "EN 1998-1 4.4.3.2");
        }
        check(out, tr("Joists") + ": " + tr("lateral-torsional buckling"), c->joistMoment, c->joist.MbRd, "kN·m", c->joist.useLTB, "6.3.2");
        check(out, tr("Joists") + ": " + tr("Shear"), c->joistShear, c->joist.VplRd, "kN", c->joist.useShear, "6.2.6");
        check(out, tr("Joists") + ": " + tr("Deflection"), c->joistSag, p.width / p.limit, "mm", c->useJoistSag, "EN 1990 A1.4.3");
        check(out, tr("Main beams") + ": " + tr("lateral-torsional buckling"), c->mainMoment, c->main.MbRd, "kN·m", c->main.useLTB, "6.3.2");
        check(out, tr("Main beams") + ": " + tr("Shear"), c->mainShear, c->main.VplRd, "kN", c->main.useShear, "6.2.6");
        check(out, tr("Main beams") + ": " + tr("Deflection"), c->mainSag, p.length / p.bays / p.limit, "mm", c->useMainSag, "EN 1990 A1.4.3");
        only(out, tr("Columns") + ": " + tr("buckling with both moments"), c->column.worst, "6.3.3");
        only(out, tr("Joist's fin plate"), c->useJoistFin, "EN 1993-1-8");
        only(out, tr("Main beam's fin plate"), c->useMainFin, "EN 1993-1-8");
        if (p.braced) {
            check(out, tr("Side's diagonal") + ": " + tr("tension"), c->sideBrace.force, c->sideBrace.resistance, "kN", c->sideBrace.use, "6.2.3");
            check(out, tr("Side's diagonal") + ": " + tr("its bolts and net section") + ", " + std::to_string(c->sideBrace.bolts) + "\xC3\x97 M16", c->sideBrace.force, c->sideBrace.jointResistance, "kN", c->sideBrace.useJoint, "EN 1993-1-8");
            check(out, tr("End's diagonal") + ": " + tr("tension"), c->endBrace.force, c->endBrace.resistance, "kN", c->endBrace.use, "6.2.3");
            check(out, tr("End's diagonal") + ": " + tr("its bolts and net section") + ", " + std::to_string(c->endBrace.bolts) + "\xC3\x97 M16", c->endBrace.force, c->endBrace.jointResistance, "kN", c->endBrace.useJoint, "EN 1993-1-8");
        }
        finish(out, tr, translate, c->worst, c->notes, kEurocode3);
        return out;
    }
};

}  // namespace

std::optional<JointReport> bracingReport(const HallBracing& bracing, const Translate& translate) {
    BracingStudy study;
    study.b = bracing;
    return study.report(translate);
}
ReportSection platformQuake(const Writer& tr, const PlatformCheck& c) {
    ReportSection s{tr("Floor on columns in an earthquake"), {}};
    s.lines.push_back({tr("Weight that is shaken"), "W", num(c.quakeWeight), "kN", "EN 1998-1 3.2.4"});
    s.lines.push_back({tr("Period along it / across it"), "T1", num(c.periodSide, 2) + " / " + num(c.periodEnd, 2), "s", "EN 1998-1 4.3.3.2.2"});
    s.lines.push_back({tr("Force on one side / on one end, with its twist"), "Fb", num(c.quakeSide) + " / " + num(c.quakeEnd), "kN", "EN 1998-1 4.3.3.2"});
    s.lines.push_back({tr("On a column / what the crosses add or take"), "", num(c.quakeColumn) + " / " + num(c.quakeMore), "kN", "EN 1998-1 4.3.3.5"});
    return s;
}
std::optional<JointReport> purlinReport(const Purlin& purlin, const Translate& translate) {
    PurlinStudy study(purlin.rail);
    study.take(purlin);
    return study.report(translate);
}

void addPartStudies(std::vector<std::unique_ptr<SteelStudy>>& all) {
    all.push_back(std::make_unique<PurlinStudy>(false));
    all.push_back(std::make_unique<PurlinStudy>(true));
    all.push_back(std::make_unique<BracingStudy>());
    all.push_back(std::make_unique<CraneStudy>());
    all.push_back(std::make_unique<TrussStudy>());
    all.push_back(std::make_unique<TubeStudy>());
    all.push_back(std::make_unique<WallPlateStudy>());
    all.push_back(std::make_unique<StairsStudy>());
    all.push_back(std::make_unique<PlatformStudy>());
}

void addPartNotes(std::vector<const char*>& notes) {
    notes.insert(notes.end(), std::begin(kNotes), std::end(kNotes));
}

}  // namespace ctrl3d::core
