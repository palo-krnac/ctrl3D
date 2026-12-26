// The whole hall as one study: the frame's fields and what the purlins, rails and bracing add.

#include <cmath>

#include "StudyForm.h"
#include "StudyParts.h"
#include "ctrl3d/core/SteelHall.h"

namespace ctrl3d::core {

using namespace writing;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)

const std::vector<ToolboxKind>& purlinKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::IBeam, ToolboxKind::ZPurlin, ToolboxKind::CPurlin, ToolboxKind::WideBeamA, ToolboxKind::Channel, ToolboxKind::ChannelN, ToolboxKind::SquareTube, ToolboxKind::RectTube, ToolboxKind::HotSquareTube, ToolboxKind::HotRectTube};
    return all;
}

std::vector<std::string> railSizes() {
    std::vector<std::string> all = toolboxSizes(ToolboxKind::CPurlin);
    all.insert(all.begin(), "");
    return all;
}
std::vector<std::pair<std::string, const char*>> places() {
    return {{"0", FIELD("the front gable")}, {"1", FIELD("the back gable")}, {"2", FIELD("both gables")}, {"3", FIELD("the left wall")}, {"4", FIELD("the right wall")}, {"5", FIELD("both walls")}};
}

class HallStudy : public SteelStudy {
public:
    SteelHall h;
    int fireChoice = 0, fireBy = 0;      // which of the choices
    SteelHall asked() const {
        static const int minutes[] = {0, 15, 30, 45, 60, 90, 120};
        SteelHall out = h;
        out.fire.minutes = minutes[std::clamp(fireChoice, 0, 6)];
        out.fire.protection = static_cast<FireProtection>(std::clamp(fireBy, 0, 4));
        return out;
    }
    HallStudy() {
        h.purlin.size = "180";
        h.rail.size = "180", h.rail.sagRods = 1;
        h.rail.rail = true;
        h.post.size = "270";
        h.fly.size = "60 x 6", h.fly.bolt = "M16";
    }
    const char* id() const override { return "steel_hall"; }
    const char* title() const override { return FIELD("Whole hall"); }
    const char* about() const override {
        return "A whole portal frame hall from its span, height, slope and bays: the frames with second order forces, their corner, ridge and base joints, the purlins, the wall rails, the wind bracing of roof and walls, "
               "each checked with the forces the others give it (EN 1990, EN 1991, EN 1993). 'design' finds every section. The model holds every member cut to length with its plates, cleats, holes and bolts, the parts list, the drawing and the NC files.";
    }
    std::vector<SteelField> fields() override {
        std::vector<SteelField> all = portalFields(h.frame, false);
        std::vector<SteelField> more = Form()
            .group(FIELD("Purlins"))
            .profile("purlin", FIELD("Purlins' profile"), h.purlin.kind, h.purlin.size, purlinKinds())
            .whole("purlin_sag_rods", FIELD("Sag rods in each span"), h.purlin.sagRods, 0, 3)
            .number("cladding", FIELD("Roof's cladding on the purlins"), h.purlin.cladding, "kN/m²", 0, 5, 2)
            .group(FIELD("Wall rails"))
            .profile("rail", FIELD("Rails' profile"), h.rail.kind, h.rail.size, purlinKinds())
            .number("rail_pitch", FIELD("Rails at most so far apart"), h.railPitch, "mm", 300, 6000, 0)
            .whole("rail_sag_rods", FIELD("Sag rods between two frames"), h.rail.sagRods, 0, 3)
            .number("wall_cladding", FIELD("Walls' cladding on the rails"), h.rail.cladding, "kN/m²", 0, 5, 2)
            .group(FIELD("Bracing"))
            .whole("braced", FIELD("Bays that are braced"), h.bracing.braced, 1, 10)
            .whole("panels", FIELD("Panels of the roof's girder, even"), h.bracing.panels, 2, 40)
            .whole("tiers", FIELD("Crosses one over the other in the wall"), h.bracing.tiers, 1, 6)
            .profile("roof_diagonal", FIELD("Roof's diagonals"), h.bracing.roofKind, h.bracing.roofSize, {ToolboxKind::EqualAngle, ToolboxKind::UnequalAngle})
            .profile("wall_diagonal", FIELD("Walls' diagonals"), h.bracing.wallKind, h.bracing.wallSize, {ToolboxKind::EqualAngle, ToolboxKind::UnequalAngle})
            .profile("post", FIELD("Posts and eaves struts"), h.bracing.postKind, h.bracing.postSize, tubeKinds())
            .group(FIELD("Gables"))
            .whole("gable_posts", FIELD("Posts in each gable, even (0: none)"), h.gablePosts, 0, 20)
            .profile("gable_post", FIELD("Gable posts' profile"), h.post.kind, h.post.size, beamKinds())
            .group(FIELD("Fly braces"))
            .profile("fly_brace", FIELD("Fly braces' profile"), h.fly.kind, h.fly.size, {ToolboxKind::EqualAngle})
            .text("fly_bolt", FIELD("Fly braces' bolts"), h.fly.bolt, {"M12", "M16", "M20"})
            .group(FIELD("Gates, doors, windows"))
            .number("gate_width", FIELD("Gate's width (0: none)"), h.openings.gateWidth, "mm", 0, 12000, 0)
            .number("gate_height", FIELD("Gate's height"), h.openings.gateHeight, "mm", 500, 12000, 0).when([this] { return h.openings.gateWidth > 0.0; })
            .choice("gate_where", FIELD("Gate's place"), h.openings.gateWhere, places()).when([this] { return h.openings.gateWidth > 0.0; })
            .whole("gate_bay", FIELD("Gate's bay of the wall, from the front"), h.openings.gateBay, 1, 60).when([this] { return h.openings.gateWidth > 0.0 && h.openings.gateWhere > 2; })
            .number("door_width", FIELD("Door's width (0: none)"), h.openings.doorWidth, "mm", 0, 4000, 0)
            .number("door_height", FIELD("Door's height"), h.openings.doorHeight, "mm", 500, 6000, 0).when([this] { return h.openings.doorWidth > 0.0; })
            .choice("door_where", FIELD("Door's place"), h.openings.doorWhere, places()).when([this] { return h.openings.doorWidth > 0.0; })
            .whole("door_bay", FIELD("Door's bay of the wall, from the front"), h.openings.doorBay, 1, 60).when([this] { return h.openings.doorWidth > 0.0 && h.openings.doorWhere > 2; })
            .number("window_width", FIELD("Windows' width (0: none)"), h.openings.windowWidth, "mm", 0, 12000, 0)
            .number("window_height", FIELD("Windows' height"), h.openings.windowHeight, "mm", 300, 6000, 0).when([this] { return h.openings.windowWidth > 0.0; })
            .number("window_sill", FIELD("Windows' sill over the floor"), h.openings.windowSill, "mm", 300, 12000, 0).when([this] { return h.openings.windowWidth > 0.0; })
            .choice("window_where", FIELD("Windows in every free bay of"), h.openings.windowWhere, {{"0", FIELD("the left wall")}, {"1", FIELD("the right wall")}, {"2", FIELD("both walls")}}).when([this] { return h.openings.windowWidth > 0.0; })
            .text("jamb", FIELD("Channels round the openings, UPE"), h.openings.jamb, toolboxSizes(ToolboxKind::Channel))
            .text("opening_rail", FIELD("Rails where jambs end, of thicker sheet"), h.openings.rail, railSizes()).when([this] { return isColdFormed(h.rail.kind); })
            .number("leaf", FIELD("A gate, door or window with its frame"), h.openings.leaf, "kN/m²", 0, 3, 2)
            .group(FIELD("Lean-to"))
            .choice("annex", FIELD("A lean-to or canopy"), h.annex.where, {{"0", FIELD("none")}, {"left", FIELD("along the left wall")}, {"right", FIELD("along the right wall")}})
            .flag("annex_closed", FIELD("With walls of its own (else open)"), h.annex.closed).when([this] { return h.annex.where > 0; })
            .number("annex_width", FIELD("Lean-to's width, from axis to axis"), h.annex.width, "mm", 1500, 20000, 0).when([this] { return h.annex.where > 0; })
            .number("annex_height", FIELD("Its roof at the hall's columns, about"), h.annex.height, "mm", 2000, 20000, 0).when([this] { return h.annex.where > 0; })
            .number("annex_slope", FIELD("Its roof's slope, away from the hall"), h.annex.slope, "°", 2, 30, 1).when([this] { return h.annex.where > 0; })
            .profile("annex_rafter", FIELD("Lean-to's rafters"), h.annex.rafterKind, h.annex.rafterSize, beamKinds()).when([this] { return h.annex.where > 0; })
            .profile("annex_column", FIELD("Lean-to's columns"), h.annex.columnKind, h.annex.columnSize, beamKinds()).when([this] { return h.annex.where > 0; })
            .number("annex_gate_width", FIELD("Gate in its long wall, width (0: none)"), h.annex.gateWidth, "mm", 0, 12000, 0).when([this] { return h.annex.where > 0 && h.annex.closed; })
            .number("annex_gate_height", FIELD("Gate in its long wall, height"), h.annex.gateHeight, "mm", 500, 12000, 0).when([this] { return h.annex.where > 0 && h.annex.closed && h.annex.gateWidth > 0.0; })
            .whole("annex_gate_bay", FIELD("Gate's bay of the lean-to, from the front"), h.annex.gateBay, 1, 60).when([this] { return h.annex.where > 0 && h.annex.closed && h.annex.gateWidth > 0.0; })
            .group(FIELD("Mezzanine"))
            .choice("mezzanine", FIELD("A floor in the hall, from the back gable"), h.mezzanine.where, {{"0", FIELD("none")}, {"left", FIELD("along the left wall")}, {"right", FIELD("along the right wall")}})
            .number("mezzanine_length", FIELD("Mezzanine's length, along the hall"), h.mezzanine.platform.length, "mm", 1500, 60000, 0).when([this] { return h.mezzanine.where > 0; })
            .number("mezzanine_width", FIELD("Mezzanine's width, across the hall"), h.mezzanine.platform.width, "mm", 1500, 12000, 0).when([this] { return h.mezzanine.where > 0; })
            .number("mezzanine_height", FIELD("Its floor over the hall's floor"), h.mezzanine.platform.height, "mm", 2000, 12000, 0).when([this] { return h.mezzanine.where > 0; })
            .whole("mezzanine_bays", FIELD("Bays of its main beams"), h.mezzanine.platform.bays, 1, 20).when([this] { return h.mezzanine.where > 0; })
            .number("mezzanine_load", FIELD("Load on the mezzanine"), h.mezzanine.platform.load, "kN/m²", 0.5, 30, 2).when([this] { return h.mezzanine.where > 0; })
            .profile("mezzanine_joist", FIELD("Mezzanine's joists"), h.mezzanine.platform.joistKind, h.mezzanine.platform.joist, beamKinds()).when([this] { return h.mezzanine.where > 0; })
            .profile("mezzanine_main", FIELD("Mezzanine's main beams"), h.mezzanine.platform.mainKind, h.mezzanine.platform.main, beamKinds()).when([this] { return h.mezzanine.where > 0; })
            .profile("mezzanine_column", FIELD("Mezzanine's columns"), h.mezzanine.platform.columnKind, h.mezzanine.platform.column, beamKinds()).when([this] { return h.mezzanine.where > 0; })
            .text("mezzanine_brace", FIELD("Mezzanine's bracing, angles"), h.mezzanine.platform.brace, toolboxSizes(ToolboxKind::EqualAngle)).when([this] { return h.mezzanine.where > 0; })
            .flag("mezzanine_stairs", FIELD("Stairs up to it"), h.mezzanine.stairs).when([this] { return h.mezzanine.where > 0; })
            .number("mezzanine_stairs_width", FIELD("Stairs' width between the stringers"), h.mezzanine.steps.width, "mm", 500, 3000, 0).when([this] { return h.mezzanine.where > 0 && h.mezzanine.stairs; })
            .number("mezzanine_quake_load", FIELD("Share of its load that is there in an earthquake"), h.mezzanine.platform.quakeLoad, "", 0, 1, 2).when([this] { return h.mezzanine.where > 0 && h.frame.quake.ground > 0.0; })
            .group(FIELD("Barriers"))
            .flag("barriers", FIELD("Bollards before the gables' posts and the gates"), h.barriers).when([this] { return h.frame.vehicle > 0 && h.foundations; })
            .number("barrier_speed", FIELD("How fast a vehicle comes there"), h.barrierSpeed, "km/h", 1, 30, 1).when([this] { return h.frame.vehicle > 0 && h.foundations && h.barriers; })
            .group(FIELD("Foundations"))
            .flag("foundations", FIELD("Concrete blocks under the columns and posts"), h.foundations)
            .number("soil", FIELD("What the ground takes, design"), h.soil, "kN/m²", 20, 2000, 0).when([this] { return h.foundations; })
            .number("footing_depth", FIELD("Blocks' depth, frost-free"), h.footingDepth, "mm", 400, 4000, 0).when([this] { return h.foundations; })
            .flag("tied", FIELD("Ties in the floor take the columns' thrust"), h.tied).when([this] { return h.foundations; })
            .group(FIELD("Floor"))
            .flag("floor", FIELD("A concrete slab as the floor"), h.floor.on)
            .number("floor_thickness", FIELD("Floor's thickness"), h.floor.thickness, "mm", 100, 600, 0).when([this] { return h.floor.on; })
            .choice("truck", FIELD("Forklift that drives on it"), h.floor.truck, {{"0", FIELD("none")}, {"1", "FL1 (10 kN)"}, {"2", "FL2 (15 kN)"}, {"3", "FL3 (25 kN)"}, {"4", "FL4 (40 kN)"}, {"5", "FL5 (60 kN)"}, {"6", "FL6 (80 kN)"}}).when([this] { return h.floor.on; })
            .number("bedding", FIELD("Bedding under the floor, modulus of reaction"), h.floor.ground, "MN/m³", 5, 500, 0).when([this] { return h.floor.on; })
            .number("gravel", FIELD("Gravel under the floor"), h.gravel, "mm", 0, 1000, 0).when([this] { return h.floor.on; })
            .flag("strip", FIELD("Frost strip under its edges, from block to block"), h.edge.on).when([this] { return h.floor.on && h.foundations; })
            .number("strip_width", FIELD("Frost strip's width"), h.edge.width, "mm", 200, 1000, 0).when([this] { return h.floor.on && h.foundations && h.edge.on; })
            .group(FIELD("Sheets and daylight"))
            .choice("cladding_kind", FIELD("Clad with"), h.cladding.kind, {{"sheets", FIELD("trapezoidal sheets")}, {"pir", FIELD("sandwich panels, PIR")}, {"wool", FIELD("sandwich panels, mineral wool")}})
            .number("roof_panel", FIELD("Roof panels' thickness"), h.cladding.roof, "mm", 40, 240, 0).when([this] { return h.cladding.kind > 0; })
            .number("wall_panel", FIELD("Wall panels' thickness"), h.cladding.wall, "mm", 40, 240, 0).when([this] { return h.cladding.kind > 0; })
            .choice("roof_lights", FIELD("Daylight through the roof"), h.cladding.lights, {{"0", FIELD("none")}, {"strips", FIELD("strips of clear sheets")}, {"windows", FIELD("roof windows on kerbs")}})
            .number("light_share", FIELD("Of the floor's area"), h.cladding.share, "%", 0.5, 20, 1).when([this] { return h.cladding.lights > 0; })
            .group(FIELD("Rain"))
            .flag("gutters", FIELD("Gutters along both eaves with downpipes"), h.gutters)
            .number("rain", FIELD("Rain the gutters take"), h.rain, "l/(s·m²)", 0.005, 0.2, 3).when([this] { return h.gutters; })
            .whole("downpipes", FIELD("Downpipes on each side (0: found)"), h.downpipes, 0, 60).when([this] { return h.gutters; })
            .group(FIELD("Fire"))
            .choice("fire", FIELD("Stands in a fire for"), fireChoice, {{"0", FIELD("not asked for")}, {"15", "R 15"}, {"30", "R 30"}, {"45", "R 45"}, {"60", "R 60"}, {"90", "R 90"}, {"120", "R 120"}})
            .choice("fire_protection", FIELD("Protected by"), fireBy, {{"none", FIELD("no protection")}, {"paint", FIELD("a paint that foams up")}, {"gypsum", FIELD("gypsum boards round it")}, {"silicate", FIELD("silicate boards round it")}, {"spray", FIELD("sprayed mineral wool")}}).when([this] { return fireChoice > 0; })
            .number("fire_loads", FIELD("Loads in the fire, share (0: found)"), h.fire.reduction, "", 0.0, 1.0, 2).when([this] { return fireChoice > 0; })
            .flag("fire_all", FIELD("The purlins and rails too"), h.fireAll).when([this] { return fireChoice > 0; })
            .group(FIELD("Model"))
            .flag("fasteners", FIELD("With the bolts of purlins, rails and bracing"), h.fasteners)
            .flag("sheets", FIELD("With the sheets or panels of roof and walls"), h.sheets)
            .take();
        for (SteelField& each : more) all.push_back(std::move(each));
        return all;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designHall(asked());
        if (found) h = *found, fireBy = static_cast<int>(found->fire.protection);
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return hallModel(asked(), error); }
    std::vector<BillLine> bill() override {
        std::vector<BillLine> out;
        const auto c = checkHall(asked());
        if (!c) return out;
        const SteelHall& whole = c->together;
        // The slab's mesh both ways with a sixth more for its laps.
        if (c->floor) out.push_back({"mesh", "", c->floor->given * 2.0 * 1e-6 * 7850.0 * 1.15 * whole.frame.width() * whole.frame.hallLength() / 1e6});
        // The earth: upright pits with 300 mm to work in, the ground level with the floor.
        const double plan = whole.frame.width() * whole.frame.hallLength() / 1e6, postsAll = c->posts.empty() ? 0.0 : (whole.frame.mono ? 2.0 : 4.0 * whole.frame.aisles) * static_cast<double>(c->posts.size()), bed = c->floor ? (whole.floor.thickness + whole.gravel) / 1000.0 : 0.0;
        double dug = plan * bed, back = 0.0, form = 0.0;
        const auto pit = [&](const std::optional<Footing>& f, int many) {
            if (!f) return;
            const double l = f->length / 1000.0, w = f->width / 1000.0, deep = (f->depth + f->base.grout) / 1000.0, open = std::max(0.0, deep - bed);
            dug += many * (l + 0.6) * (w + 0.6) * open, back += many * ((l + 0.6) * (w + 0.6) - l * w) * open;
            form += many * 2.0 * (l + w) * f->depth / 1000.0;
        };
        pit(c->columnFooting, 2 * (whole.frame.bays + 1));
        pit(c->innerFooting, (whole.frame.aisles - 1) * (whole.frame.bays + 1));
        pit(c->postFooting, static_cast<int>(postsAll));
        if (c->edge && c->columnFooting) {
            const double blocks = 2.0 * (whole.frame.bays + 1) * c->columnFooting->width + 4.0 * c->columnFooting->length / 2.0 + (c->postFooting ? postsAll * c->postFooting->width : 0.0) + (c->innerFooting ? 2.0 * (whole.frame.aisles - 1) * c->innerFooting->length : 0.0);
            const double run = std::max(0.0, (2.0 * (whole.frame.hallLength() + whole.frame.width()) - blocks) / 1000.0), high = c->edge->height / 1000.0, open = std::max(0.0, high - whole.gravel / 1000.0);
            dug += run * (whole.edge.width / 1000.0 + 0.6) * open, back += run * 0.6 * open, form += run * 2.0 * high;
        }
        if (c->mezzanine && c->mezzanine->refuses.empty()) pit(c->mezzanine->footing, 2 * (whole.mezzanine.platform.bays + 1));
        if (c->barrierAs) {
            Footing own;
            own.length = own.width = c->barrierAs->block, own.depth = c->barrierAs->depth;
            pit(own, static_cast<int>(c->barriers.size()));
        }
        double plans = plan;
        if (c->annex && c->annex->refuses.empty()) {
            if (whole.foundations) pit(c->annex->footing, whole.frame.bays + 1);
            if (whole.annex.closed && c->floor) {
                const double more = whole.annex.width * whole.frame.hallLength() / 1e6;
                plans += more, dug += more * bed;
                out.front().quantity *= plans / plan;
                if (c->edge && c->annex->footing) {
                    const double run = std::max(0.0, (whole.frame.hallLength() + 2.0 * whole.annex.width - (whole.frame.bays + 1) * c->annex->footing->width - c->annex->footing->length - c->columnFooting->length) / 1000.0), high = c->edge->height / 1000.0, open = std::max(0.0, high - whole.gravel / 1000.0);
                    dug += run * (whole.edge.width / 1000.0 + 0.6) * open, back += run * 0.6 * open, form += run * 2.0 * high;
                }
            }
        }
        if (dug > 0.0) out.push_back({"excavation", "", dug});
        if (back > 0.0) out.push_back({"backfill", "", back});
        if (form > 0.0) out.push_back({"formwork", "", form});
        if (c->floor && whole.gravel > 0.0) out.push_back({"gravel", "", plans * whole.gravel / 1000.0});
        if (c->floor) out.push_back({"membrane", "", plans * 1.1, plans});
        if (c->fireArea > 0.0) {
            static const char* const by[] = {"", FIELD("a paint that foams up"), FIELD("gypsum boards round it"), FIELD("silicate boards round it"), FIELD("sprayed mineral wool")};
            out.push_back({"fire", by[static_cast<int>(whole.fire.protection)], c->fireArea});
        }
        return out;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkHall(asked());
        if (!c) return std::nullopt;
        const Writer tr(translate);
        const SteelHall& whole = c->together;
        const PortalFrame& f = whole.frame;
        const double length = f.hallLength();
        JointReport out = start(tr, tr("Hall") + " " + num(f.width() / 1000.0, 1) + " x " + num(length / 1000.0, 1) + " m, " + tr("eaves") + " " + num(f.eaves / 1000.0, 1) + " m");
        out.title = tr("Calculation of a structure");
        out.standard = "EN 1993-1-1";
        giveFields(out, tr, fields());
        ReportSection found{tr("The hall"), {}};
        found.lines.push_back({tr("Frames / bays"), "", std::to_string(f.bays + 1) + " / " + std::to_string(f.bays), "", ""});
        found.lines.push_back({tr("Columns / rafters"), "", nameOf(f.columnKind, f.columnSize) + " / " + nameOf(f.rafterKind, f.rafterSize), "", ""});
        found.lines.push_back({tr("Purlins on each slope / between them"), "", std::to_string(c->frame.purlinsAt.size()) + "\xC3\x97 " + nameOf(whole.purlin.kind, whole.purlin.size) + " / " + num(whole.purlin.pitch, 0) + " mm", "", ""});
        found.lines.push_back({tr("Rails on each wall / between them"), "", std::to_string(c->railsAt.size()) + "\xC3\x97 " + nameOf(whole.rail.kind, whole.rail.size) + " / " + num(c->railsAt.size() > 1 ? c->railsAt[1] - c->railsAt[0] : 0.0, 0) + " mm", "", ""});
        if (f.aisles > 1) found.lines.push_back({tr("Aisles / columns between them"), "", std::to_string(f.aisles) + " / " + nameOf(f.innerKind, f.innerSize), "", ""});
        if (!f.lengths.empty()) {
            std::string all;
            for (const double each : f.lengths) all += (all.empty() ? "" : " + ") + num(each / 1000.0, each == std::floor(each / 100.0) * 100.0 ? 1 : 2);
            found.lines.push_back({tr("Bays from the front"), "", all, "m", ""});
        }
        found.lines.push_back({tr("Weight of the bars"), "", num(c->steel / 1000.0, 2), "t", ""});
        found.lines.push_back({tr("on the ground plan"), "", num(c->steel / (f.width() * length / 1e6)), "kg/m²", ""});
        found.lines.push_back({tr("What the bracing adds: a column / a rafter, characteristic"), "", num(f.bracedColumn) + " / " + num(f.bracedRafter), "kN", "EN 1993-1-1 5.3.3"});
        out.sections.push_back(std::move(found));
        // Each part's own calculation, without what is given above.
        const auto part = [&](const char* name, const std::optional<JointReport>& r, const std::vector<SteelField>& own, bool figures) {
            if (!r) return;
            const std::string title = tr(name);
            for (const ReportSection& s : r->sections) {
                bool given = false;
                for (const SteelField& field : own) given = given || tr(field.group) == s.heading;
                if (!given) out.sections.push_back({title + ": " + s.heading, s.lines});
            }
            for (ReportCheck each : r->checks) {
                each.text = title + ": " + each.text;
                out.checks.push_back(std::move(each));
            }
            for (const std::string& note : r->notes)
                if (std::find(out.notes.begin(), out.notes.end(), note) == out.notes.end()) out.notes.push_back(note);
            if (figures)
                for (const ReportFigure& each : r->figures) out.figures.push_back(each);
        };
        PortalFrame frame = whole.frame;
        // The fields of the two others stand under the headings theirs have.
        std::vector<std::unique_ptr<SteelStudy>> others;
        addPartStudies(others);
        const auto own = [&](const char* id) {
            for (const auto& each : others)
                if (std::string(each->id()) == id) return each->fields();
            return std::vector<SteelField>{};
        };
        part("Frame", portalReport(frame, translate), portalFields(frame), true);
        part("Purlins", purlinReport(whole.purlin, translate), own("purlin"), true);
        if (c->purlinLeast > 0.0) out.checks.push_back({tr("Purlins") + std::string(": ") + tr("high enough for the sheets to pass over the columns' ends"), num(c->purlinLeast, 0), num(c->purlinHigh, 0), "mm", c->purlinLeast / c->purlinHigh, ""});
        part("Wall rails", purlinReport(whole.rail, translate), own("wall_rail"), false);
        part("Bracing", bracingReport(whole.bracing, translate), own("hall_bracing"), true);
        if (!c->posts.empty()) {
            const GablePostCheck& g = c->post;
            const GablePost& longest = c->posts.back();
            ReportSection gable{tr("Gable posts"), {}};
            gable.lines.push_back({tr("Posts in each gable / the widest between them"), "", std::to_string((f.mono ? 1 : 2 * f.aisles) * static_cast<int>(c->posts.size())) + "\xC3\x97 " + nameOf(whole.post.kind, whole.post.size) + " / " + num(c->gableSpan, 0) + " mm", "", ""});
            gable.lines.push_back({tr("The longest one, its foot to the rafter"), "L", num(longest.length, 0), "mm", ""});
            gable.lines.push_back({tr("Wind's coefficients pressing in / pulling out, with the inside"), "cp,net", num(g.cpIn, 2) + " / " + num(g.cpOut, 2), "", "EN 1991-1-4 Tab. 7.1"});
            gable.lines.push_back({tr("On the post, design: pressing in / pulling out"), "", num(g.wIn, 2) + " / " + num(g.wOut, 2), "kN/m", ""});
            gable.lines.push_back({tr("Its axial force / moment / force at the head"), "NEd / MEd / VEd", num(g.N) + " kN / " + num(g.M) + " kN·m / " + num(g.V) + " kN", "", ""});
            gable.lines.push_back({tr("Head: bolts in upright slots, fin"), "", "2\xC3\x97 " + whole.post.bolt + " " + whole.post.boltClass + ", " + given(whole.post.finWidth) + " x " + given(whole.post.fin) + ", a" + given(whole.post.finWeld), "", ""});
            gable.lines.push_back({tr("Foot"), "", "4\xC3\x97 " + g.base.anchor + " " + g.base.anchorClass + ", " + given(g.base.lp) + " x " + given(g.base.bp) + " x " + given(g.base.tp), "", "EN 1993-1-8"});
            out.sections.push_back(std::move(gable));
            const std::string name = tr("Gable posts") + std::string(": ");
            const auto say = [&](const char* text, double acting, double resistance, const char* unit, double use, const char* clause) { out.checks.push_back({name + tr(text), resistance > 0.0 ? num(acting) : "", resistance > 0.0 ? num(resistance) : "", resistance > 0.0 ? unit : "", use, clause}); };
            say("pressed in, bending with the axial force and buckling", 0, 0, "", g.in.worst, "6.3.3");
            say("pulled out, its inside flange free", 0, 0, "", g.out.worst, "6.3.3");
            say("deflection", g.sag, longest.length / whole.post.limit, "mm", g.useSag, "EN 1990 A1.4.3");
            say("a bolt of the head, shear", g.head / 2.0, g.boltRd, "kN", g.useBolts, "EN 1993-1-8 Tab. 3.4");
            say("a bolt of the head, bearing in the slot", g.head / 2.0, g.bearingRd, "kN", g.useBearing, "EN 1993-1-8 Tab. 3.4");
            say("the fin in bending", g.finMoment, g.finRd, "kN·m", g.useFin, "6.2.5");
            say("the fin's welds", 0, 0, "", g.useWeld, "EN 1993-1-8 4.5.3");
            say("the foot", 0, 0, "", g.useBase, "EN 1993-1-8");
            for (const std::string& note : g.notes) out.notes.push_back(capital(jointNote(note, translate)));
            if (c->gableRail) out.checks.push_back({tr("The gable's rails, their wider span"), "", "", "", c->gableRail->worst, "6.3.3"});
        }
        if (c->sagRoof || c->sagWall || c->sagAnnex) {
            ReportSection s{tr("Sag rods"), {}};
            const auto one = [&](const char* what, const std::optional<SagCheck>& k, int each) {
                if (!k) return;
                const std::string own = tr(what) + std::string(": ");
                s.lines.push_back({own + tr("in each span / one bar gives / in the uppermost rod"), "", std::to_string(each) + "\xC3\x97 " + k->rod + " 4.6 / " + num(k->row, 2) + " / " + num(k->force), "kN", ""});
                if (k->ties) s.lines.push_back({own + tr("flats up to the frames / brackets / tubes over the last field's rods"), "", k->flat + " / L " + k->angle + " / " + k->tube, "mm", ""});
                const std::string name = tr("Sag rods") + std::string(", ") + tr(what) + ": ";
                out.checks.push_back({name + tr("rod in tension"), num(k->rodForce), num(k->rodRd), "kN", k->useRod, "EN 1993-1-8 Tab. 3.4"});
                if (!k->ties) return;
                out.checks.push_back({name + tr("flat with its bolt"), num(k->tie), num(k->tieRd), "kN", k->useTie, "6.2.3, EN 1993-1-8 3.10.3"});
                out.checks.push_back({name + tr("bracket on the web"), "", "", "", k->useAngle, "EN 1993-1-8 6.2.4"});
                out.checks.push_back({name + tr("tube of the last field, pressed"), num(k->row, 2), num(k->tubeRd), "kN", k->useTube, "6.3.1"});
            };
            one(FIELD("Purlins"), c->sagRoof, whole.purlin.sagRods);
            one(FIELD("Wall rails"), c->sagWall, whole.rail.sagRods);
            one(FIELD("Lean-to's purlins"), c->sagAnnex, c->annex ? c->annex->sagRods : 0);
            out.sections.push_back(std::move(s));
            std::erase(out.notes, capital(tr("the sag rods have to end in the ridge or a strut there: their pull goes over it to the other side")));
            if (c->sagWall) out.notes.push_back(capital(tr("beside a gate, door or window the jambs hold the rails: no sag rod runs through an opening")));
        }
        if (!c->frame.flyAt.empty() || !c->railHolds.empty()) {
            ReportSection fly{tr("Fly braces"), {}};
            fly.lines.push_back({tr("Profile / bolts"), "", nameOf(whole.fly.kind, whole.fly.size) + " / " + whole.fly.bolt + " " + whole.fly.boltClass, "", ""});
            const auto one = [&](const char* text, const FlyCheck& k) {
                if (k.worst <= 0.0) return;
                fly.lines.push_back({tr(text) + std::string(": ") + tr("hold on the flange / force in the brace"), "", num(k.hold) + " / " + num(k.force), "kN", "6.3.5.2"});
                const std::string name = tr(text) + std::string(": ");
                out.checks.push_back({name + tr("buckling with its eccentric bolts"), num(k.force), num(k.NbRd), "kN", k.useBuckling, "6.3.1, 6.2.9"});
                out.checks.push_back({name + tr("net section by one bolt"), num(k.force), num(k.NuRd), "kN", k.useNet, "EN 1993-1-8 3.10.3"});
                out.checks.push_back({name + tr("its bolt"), num(k.force), num(k.boltRd), "kN", k.useBolt, "EN 1993-1-8 Tab. 3.4"});
            };
            one("Fly braces of the rafters", c->flyRafter);
            one("Fly braces of the columns", c->flyColumn);
            if (!c->frame.flyAt.empty()) {
                fly.lines.push_back({tr("What a brace adds to its purlin"), "ΔMEd", num(c->flyRafter.purlinMoment, 2), "kN·m", ""});
                out.checks.push_back({tr("Purlins with what the fly braces add"), "", "", "", c->usePurlinFly, "6.3.5.2"});
            }
            out.sections.push_back(std::move(fly));
        }
        for (std::size_t i = 0; i < c->openings.size(); ++i) {
            const HallOpening& o = c->openings[i];
            const OpeningCheck& k = c->openingChecks[i];
            // One of each kind and size: the one that decides.
            bool first = true;
            for (std::size_t n = 0; n < c->openings.size(); ++n)
                if (c->openings[n].kind == o.kind && (c->openingChecks[n].worst > k.worst || (c->openingChecks[n].worst == k.worst && n < i))) first = false;
            if (!first) continue;
            const char* const what = o.kind == OpeningKind::Gate ? "Gate" : o.kind == OpeningKind::Door ? "Door" : "Windows";
            const std::string name = tr(what) + std::string(": ");
            ReportSection s{tr(what), {}};
            s.lines.push_back({tr("Clear opening / its place's width"), "", num(o.width, 0) + " x " + num(o.high - o.low, 0) + " / " + num(o.span, 0), "mm", ""});
            s.lines.push_back({tr("Jambs and beam / jamb's length"), "", nameOf(ToolboxKind::Channel, whole.openings.jamb) + " / " + num(o.to - o.from, 0) + " mm", "", ""});
            s.lines.push_back({tr("Wind on it, design / on a jamb"), "", num(k.wind, 2) + " kN/m² / " + num(k.jambLoad, 2) + " kN/m", "", "EN 1991-1-4"});
            s.lines.push_back({tr("Jamb: axial force / moment / shear"), "", num(k.N) + " kN / " + num(k.M) + " kN·m / " + num(k.V) + " kN", "", ""});
            out.sections.push_back(std::move(s));
            out.checks.push_back({name + tr("jambs, bending and buckling"), num(k.M), num(k.jamb.MbRd), "kN·m", k.jamb.worst, "6.3.3"});
            out.checks.push_back({name + tr("jambs, deflection"), num(k.sag), num((o.to - o.from) / 200.0), "mm", k.useSag, "EN 1990 A1.4.3"});
            out.checks.push_back({name + tr("beam over it, bent both ways"), "", "", "", k.header.worst, "6.3.3"});
            out.checks.push_back({name + tr("the rail that takes the jambs"), num(k.railMoment), num(k.railRd), "kN·m", k.useRail, "6.3.2"});
            out.checks.push_back({name + tr("a bolt M12 at a jamb's end"), num(k.boltForce), num(k.boltRd), "kN", k.useBolt, "EN 1993-1-8 Tab. 3.4"});
        }
        if (c->annex) {
            const AnnexCheck& k = *c->annex;
            const SteelAnnex& a = c->annexAs;
            const char* const title = a.closed ? "Lean-to" : "Canopy";
            const std::string name = tr(title) + std::string(": ");
            if (!k.refuses.empty()) {
                out.notes.insert(out.notes.begin(), capital(jointNote(k.refuses, translate)));
                out.checks.push_back({tr(title), "", "", "", 99.0, ""});
            } else {
                ReportSection s{tr(title), {}};
                s.lines.push_back({tr("Width / its roof at the hall and over its own columns"), "", num(a.width, 0) + " / " + num(a.height, 0) + " / " + num(a.own(), 0), "mm", ""});
                s.lines.push_back({tr("Rafters / columns / purlins"), "", nameOf(a.rafterKind, a.rafterSize) + " / " + nameOf(a.columnKind, a.columnSize) + " / " + std::to_string(k.purlins) + "\xC3\x97 " + num(k.pitch, 0) + " mm", "", ""});
                if (k.sagRods > whole.purlin.sagRods) s.lines.push_back({tr("Sag rods in each span"), "", std::to_string(k.sagRods), "", ""});
                s.lines.push_back({tr("Snow drifted against the hall: by its wall / its length / at its end"), "\xCE\xBC", num(k.drift.at(0.0), 2) + " / " + num(k.drift.length / 1000.0, 1) + " m / " + num(k.drift.at(a.width), 2), "", "EN 1991-1-3 5.3.6"});
                s.lines.push_back({tr("Wind on its roof, net: down / up"), "cp,net", num(k.down, 2) + " / " + num(k.up, 2), "", a.closed ? "EN 1991-1-4 7.2.4" : "EN 1991-1-4 Tab. 7.6"});
                s.lines.push_back({tr("A rafter, design: moment / shear / lifted"), "", num(k.M) + " kN\xC2\xB7m / " + num(k.V) + " kN / " + num(k.lift) + " kN", "", ""});
                s.lines.push_back({tr("A column, design: axial force / moment"), "", num(k.N) + " kN / " + num(k.bent) + " kN\xC2\xB7m", "", ""});
                s.lines.push_back({tr("On the hall's columns: permanent / snow / pushing / pulling, characteristic"), "", num(k.onHall.dead) + " / " + num(k.onHall.snow) + " / " + num(k.onHall.push) + " / " + num(k.onHall.pull), "kN", ""});
                s.lines.push_back({tr("Plate on the hall's column"), "", num(k.joint.bp, 0) + " x " + num(k.joint.tp, 0) + ", 4\xC3\x97 " + k.joint.size + " " + k.joint.boltClass, "mm", ""});
                s.lines.push_back({tr("Head of its columns / anchors"), "", "4\xC3\x97 " + k.headBolt + " 8.8 / 4\xC3\x97 " + k.base.anchor + " " + k.base.anchorClass, "", ""});
                s.lines.push_back({tr("Wind and leaning along it, on one braced bay, design"), "", num(k.along), "kN", ""});
                if (a.closed) s.lines.push_back({tr("Studs of its end walls"), "", std::to_string(k.studsAt.size()) + "\xC3\x97 " + nameOf(k.stud.kind, k.stud.size), "", ""});
                out.sections.push_back(std::move(s));
                const auto say = [&](const char* text, const std::string& acting, const std::string& most, const char* unit, double use, const char* clause) { out.checks.push_back({name + tr(text), acting, most, unit, use, clause}); };
                say("purlins with the drifted snow", "", "", "", k.purlin.worst, "6.2.9, 6.3.3");
                say("rafters under snow and wind", num(k.M), num(k.pressed.MbRd), "kN\xC2\xB7m", k.pressed.worst, "6.3.3");
                say("rafters lifted by the wind", "", "", "", k.lifted.worst, "6.3.3");
                if (c->flyAnnex) say("fly braces of its rafters", num(c->flyAnnex->force), num(c->flyAnnex->NbRd), "kN", c->flyAnnex->worst, "6.3.5.2");
                say("sag of its rafters", num(k.sag), num(k.sag / std::max(k.useSag, 1e-9)), "mm", k.useSag, "EN 1990 A1.4.3");
                say("columns", num(k.N), "", "", k.column.worst, "6.3.3");
                say("the plate on the hall's column", "", "", "", k.useJoint, "EN 1993-1-8");
                say("the bolts of its columns' heads", "", "", "", k.useHead, "EN 1993-1-8 Tab. 3.4");
                say("crosses of its roof and wall", num(std::max(k.roofBar.force, k.wallBar.force)), "", "", std::max({k.roofBar.use, k.roofBar.useJoint, k.wallBar.use, k.wallBar.useJoint}), "6.2.3, EN 1993-1-8");
                say("the bases of its columns", "", "", "", k.useBase, "EN 1993-1-8 6.2");
                say("the hall's columns across the gap in the wall's crosses", "", "", "", c->useGap, "6.2.5");
                if (a.closed) say("studs of its end walls", "", "", "", k.useStuds, "6.3.3");
                if (c->annexGateCheck) say("its gate's frame", "", "", "", c->annexGateCheck->worst, "6.3.3");
                if (c->annexDrain) say("its gutter", "", "", "", c->annexDrain->worst, "EN 12056-3");
                out.notes.push_back(capital(tr("the hall's frames carry half of the lean-to's roof and hold it upright across: their forces above have that in them")));
                if (a.closed) out.notes.push_back(capital(tr("the studs of the lean-to's end walls stand on the floor with two anchors M12 each")));
            }
        }
        if (c->mezzanine) {
            const MezzanineCheck& k = *c->mezzanine;
            const std::string name = tr("Mezzanine") + std::string(": ");
            if (!k.refuses.empty()) {
                out.notes.insert(out.notes.begin(), capital(jointNote(k.refuses, translate)));
                out.checks.push_back({tr("Mezzanine"), "", "", "", 99.0, ""});
            } else {
                const SteelPlatform& p = whole.mezzanine.platform;
                ReportSection s{tr("Mezzanine"), {}};
                s.lines.push_back({tr("Length / width / its floor over the hall's"), "", num(p.length, 0) + " / " + num(p.width, 0) + " / " + num(p.height, 0), "mm", ""});
                s.lines.push_back({tr("Its first columns from the wall's columns / from the back frame"), "", num(k.across, 0) + " / " + num(k.along, 0), "mm", ""});
                s.lines.push_back({tr("Joists / main beams / columns"), "", nameOf(p.joistKind, p.joist) + " / " + nameOf(p.mainKind, p.main) + " / " + nameOf(p.columnKind, p.column), "", ""});
                s.lines.push_back({tr("Load on the floor"), "qk", num(p.load, 2), "kN/m\xC2\xB2", "EN 1991-1-1 6.3"});
                s.lines.push_back({tr("Joist: moment / shear"), "", num(k.platform.joistMoment) + " kN\xC2\xB7m / " + num(k.platform.joistShear) + " kN", "", ""});
                s.lines.push_back({tr("Main beam: moment / shear"), "", num(k.platform.mainMoment) + " kN\xC2\xB7m / " + num(k.platform.mainShear) + " kN", "", ""});
                s.lines.push_back({tr("Column's axial force"), "NEd", num(k.platform.columnForce + k.platform.braceMore), "kN", ""});
                s.lines.push_back({tr("Anchors of its columns"), "", "4\xC3\x97 " + k.base.anchor + " " + k.base.anchorClass, "", ""});
                if (k.stairs) s.lines.push_back({tr("Stairs: steps / riser / going / width"), "", std::to_string(k.stairs->steps) + " / " + num(k.stairs->riser, 0) + " / " + num(k.stairs->going, 0) + " / " + num(k.steps.width, 0), "mm", "EN ISO 14122-3"});
                if (k.stairs) s.lines.push_back({tr("Stairs' plates: at the foot / at the top, for each stringer"), "", "2\xC3\x97 " + k.stairs->fixing + " 5.8 / 2\xC3\x97 " + k.stairs->fixing + " 8.8", "", "EN 1992-4, EN 1993-1-8"});
                if (k.platform.quakeWeight > 0.0) s.lines.push_back({tr("Free to the hall's columns / what both sway in an earthquake"), "", num(k.apart, 0) + " / " + num(k.needed, 0), "mm", "EN 1998-1 4.4.2.7"});
                out.sections.push_back(std::move(s));
                if (k.platform.quakeWeight > 0.0) {
                    ReportSection shaken = platformQuake(tr, k.platform);
                    shaken.heading = tr("Mezzanine") + std::string(": ") + shaken.heading;
                    out.sections.push_back(std::move(shaken));
                }
                const auto say = [&](const char* text, const std::string& acting, const std::string& most, const char* unit, double use, const char* clause) { out.checks.push_back({name + tr(text), acting, most, unit, use, clause}); };
                say("joists", num(k.platform.joistMoment), num(k.platform.joist.MbRd), "kN\xC2\xB7m", k.platform.joist.worst, "6.3.2");
                say("sag of the joists", num(k.platform.joistSag), num(p.width / p.limit), "mm", k.platform.useJoistSag, "EN 1990 A1.4.3");
                say("main beams", num(k.platform.mainMoment), num(k.platform.main.MbRd), "kN\xC2\xB7m", k.platform.main.worst, "6.3.2");
                say("sag of the main beams", num(k.platform.mainSag), num(p.length / p.bays / p.limit), "mm", k.platform.useMainSag, "EN 1990 A1.4.3");
                say("its columns", "", "", "", k.platform.column.worst, "6.3.3");
                say("fin plates of joists and main beams", "", "", "", std::max(k.platform.useJoistFin, k.platform.useMainFin), "EN 1993-1-8");
                say("its crosses", "", "", "", std::max({k.platform.sideBrace.use, k.platform.sideBrace.useJoint, k.platform.endBrace.use, k.platform.endBrace.useJoint}), "6.2.3, EN 1993-1-8");
                say("the bases of its columns", "", "", "", k.useBase, "EN 1993-1-8 6.2");
                say("headroom under it", num(k.under, 0), "\xE2\x89\xA5 2100", "mm", 2100.0 / std::max(k.under, 1.0), "EN ISO 14122-2");
                say("headroom on it, under the rafters", num(k.over, 0), "\xE2\x89\xA5 2100", "mm", 2100.0 / std::max(k.over, 1.0), "EN ISO 14122-2");
                if (k.stairs) say("its stairs", "", "", "", k.stairs->worst, "EN ISO 14122-3"), say("the joist with the stairs on it", "", "", "", k.useEnd, "6.3.2"), say("the anchors at the stairs' foot", num(k.stairs->footPull, 2) + " / " + num(k.stairs->footShear, 2), "", "kN", k.stairs->useFoot, "EN 1992-4 7.2"), say("the bolts at the stairs' top", "", "", "", k.stairs->useTop, "EN 1993-1-8 Tab. 3.4");
                if (k.platform.quakeWeight > 0.0) {
                    say("its sway in an earthquake", num(k.platform.quakeDrift), num(0.0075 * k.as.height), "mm", k.platform.useQuakeDrift, "EN 1998-1 4.4.3.2");
                    say("clear of the hall's columns in an earthquake", num(k.needed, 0), num(k.apart, 0), "mm", k.needed / std::max(k.apart, 1.0), "EN 1998-1 4.4.2.7");
                }
                for (const std::string& note : k.platform.notes)
                    if (note.find("grating") == std::string::npos) out.notes.push_back(capital(tr("Mezzanine")) + ": " + jointNote(note, translate));
                out.notes.push_back(capital(tr("the mezzanine stands by itself on blocks of its own, clear of the hall's: in an earthquake each sways for itself")));
                if (k.stairs) out.notes.push_back(capital(tr("the anchors at the stairs' foot are checked with common values: the approval of those bought decides")));
            }
        }
        if (whole.barriers && whole.foundations && f.vehicle > 0) {
            const std::string name = tr("Barriers") + std::string(": ");
            if (c->barrier) {
                const Barrier& b = *c->barrierAs;
                const BarrierCheck& k = *c->barrier;
                ReportSection s{tr("Barriers"), {}};
                s.lines.push_back({tr("Bollards / tube filled with concrete / its top over the floor"), "", std::to_string(c->barriers.size()) + " / " + b.tube + " S235 / " + num(k.height, 0), "mm", ""});
                s.lines.push_back({tr("Its block / the tube in it"), "", num(b.block, 0) + " x " + num(b.block, 0) + " x " + num(b.depth, 0) + " / " + num(k.embedded, 0), "mm", "C25/30"});
                s.lines.push_back({tr("Vehicle: its mass / speed / where it hits"), "", num(k.mass, 1) + " t / " + num(b.speed, 1) + " km/h / " + num(k.hit, 0) + " mm", "", "EN 1991-1-7 C.2"});
                s.lines.push_back({tr("Force that bends the tube / that leans the block over"), "", num(k.tubeForce) + " / " + num(k.groundForce), "kN", ""});
                s.lines.push_back({tr("Free behind it / how far it may give"), "", num(b.gap, 0) + " / " + num(k.way, 0), "mm", ""});
                out.sections.push_back(std::move(s));
                out.checks.push_back({name + tr("the vehicle's energy against what a bollard takes giving way"), num(k.energy, 1), num(k.takes, 1), "kJ", k.useEnergy, "EN 1991-1-7 C.2"});
                out.checks.push_back({name + tr("the concrete round the tube"), "", "", "", k.useBearing, "EN 1992-1-1 6.7"});
                std::erase(out.notes, capital(tr("the gable's posts and the jambs of the gates are to be kept from vehicles by barriers")));
                std::erase(out.notes, tr("Frame") + std::string(": ") + tr("the gable's posts and the jambs of the gates are to be kept from vehicles by barriers"));
                out.notes.push_back(capital(tr("a bollard that was hit is bent and has to be set anew: it saves the post behind it, not itself")));
            } else {
                out.checks.push_back({tr("Barriers"), "", "", "", 99.0, "EN 1991-1-7"});
                out.notes.insert(out.notes.begin(), capital(tr("no bollard stops this vehicle at that speed: a slower one")));
            }
        }
        if (!c->openingRefuses.empty()) out.notes.insert(out.notes.begin(), capital(jointNote(c->openingRefuses, translate)));
        const auto block = [&](const char* what, const std::optional<Footing>& f1, const FootingCheck& k) {
            const std::string name = tr(what);
            if (!f1) {
                out.checks.push_back({name, "", "", "", 99.0, "EN 1997-1"});
                return;
            }
            ReportSection s{name, {}};
            s.lines.push_back({tr("Block: along the frame / across it / deep"), "", num(f1->length, 0) + " x " + num(f1->width, 0) + " x " + num(f1->depth, 0), "mm", f1->concrete});
            s.lines.push_back({tr("Its weight"), "G", num(k.weight), "kN", ""});
            s.lines.push_back({tr(f1->tied ? "Pull in a tie of the floor, design" : "Level force, design"), "H", num(k.slide), "kN", ""});
            if (k.along > 0.0) s.lines.push_back({tr("Along the hall at a braced column's foot, design"), "H", num(k.along), "kN", "EN 1993-1-1 5.3.2"});
            if (f1->beside > 0.0) s.lines.push_back({tr("From a truck on the frost strip beside it, design"), "Q", num(f1->beside), "kN", ""});
            s.lines.push_back({tr("Mesh at the bottom, both ways, B500B"), "", "Ø" + std::to_string(k.bar) + " / " + std::to_string(k.pitch) + " mm", "", "EN 1992-1-1 9.8"});
            out.sections.push_back(std::move(s));
            out.checks.push_back({name + ": " + tr("the ground's pressure"), num(k.pressure, 0), num(f1->soil, 0), "kN/m²", k.usePressure, "EN 1997-1 D"});
            out.checks.push_back({name + ": " + tr("overturning, the force's eccentricity"), k.offAcross < 0.5 ? num(k.off, 0) : num(k.off, 0) + " / " + num(k.offAcross, 0), k.offAcross < 0.5 ? num(f1->length / 3.0, 0) : num(f1->length / 3.0, 0) + " / " + num(f1->width / 3.0, 0), "mm", k.useOff, "EN 1997-1 6.5.4"});
            if (k.lift > 0.0) out.checks.push_back({name + ": " + tr("lifting against 0.9 of its weight"), num(k.lift), num(0.9 * k.weight), "kN", k.useLift, "EN 1997-1 2.4.7.4"});
            if (!f1->tied || (!f1->held && k.along > 0.0)) out.checks.push_back({name + ": " + tr("sliding"), "", "", "", k.useSlide, "EN 1997-1 6.5.3"});
            out.checks.push_back({name + ": " + tr("the mesh"), num(k.steel, 0), num(k.given, 0), "mm²/m", k.useSteel, "EN 1992-1-1 6.1, 9.2"});
            out.checks.push_back({name + ": " + tr("the anchors by its edges"), "", "", "", k.useAnchors, "EN 1992-4 7.2"});
        };
        if (whole.foundations && c->joints.useBase < 99.0) {
            block("Foundation under the columns", c->columnFooting, c->columnBlock);
            if (c->innerFooting || f.aisles > 1) block("Foundation between two aisles", c->innerFooting, c->innerBlock);
            if (!c->posts.empty()) block("Foundation under the gable posts", c->postFooting, c->postBlock);
            if (c->mezzanine && c->mezzanine->refuses.empty()) block("Foundation under the mezzanine's columns", c->mezzanine->footing, c->mezzanine->block);
            if (c->annex && c->annex->refuses.empty()) block("Foundation under the lean-to's columns", c->annex->footing, c->annex->block);
            out.notes.push_back(capital(tr("the ground's resistance is as given: a survey of the site has to confirm it")));
            if (whole.tied && !whole.floor.on) out.notes.push_back(capital(tr("the columns' thrust goes into ties in the floor or into its slab: they are to be drawn with the floor")));
        }
        if (c->floor) {
            const FloorCheck& k = *c->floor;
            ReportSection s{tr("Floor"), {}};
            s.lines.push_back({tr("Slab / mesh near its top, both ways, B500B"), "", num(whole.floor.thickness, 0) + " mm, " + whole.floor.concrete + " / Ø" + std::to_string(k.bar) + " / " + std::to_string(k.pitch) + " mm", "", ""});
            s.lines.push_back({tr("Fields between the sawn joints / their depth"), "", std::to_string(k.across) + " x " + std::to_string(k.along) + " / " + num(k.jointDepth, 0) + " mm", "", ""});
            if (k.wheel > 0.0) {
                s.lines.push_back({tr("A wheel, design with its impact"), "Q", num(k.wheel), "kN", "EN 1991-1-1 6.3.2.3"});
                s.lines.push_back({tr("Radius of relative stiffness"), "l", num(k.stiffness, 0), "mm", ""});
            }
            out.sections.push_back(std::move(s));
            const std::string name = tr("Floor") + std::string(": ");
            if (k.wheel > 0.0) {
                out.checks.push_back({name + tr("a wheel in the field"), num(k.inside, 2), num(k.fctd, 2), "N/mm²", k.inside / k.fctd, "Westergaard"});
                out.checks.push_back({name + tr("a wheel at a joint"), num(k.edge, 2), num(k.fctd, 2), "N/mm²", k.edge / k.fctd, "Westergaard"});
            }
            out.checks.push_back({name + tr("its mesh against shrinking"), num(k.steel, 0), num(k.given, 0), "mm²/m", k.steel / k.given, "EN 1992-1-1 7.3"});
            if (c->tie || c->loop) {
                ReportSection ties{tr("Ties in the floor"), {}};
                const std::string own = tr("Ties in the floor") + std::string(": ");
                if (c->tie) {
                    const FloorTie& t = *c->tie;
                    ties.lines.push_back({tr("In every frame, from column to column"), "", std::to_string(t.bars) + "\xC3\x97 Ø" + std::to_string(t.d) + " B500B", "", ""});
                    ties.lines.push_back({tr("Where two bars meet, over each other"), "l0", num(t.lap, 0), "mm", "EN 1992-1-1 8.7"});
                    ties.lines.push_back({tr("Their stretch in service moves the two feet apart by"), "", num(t.stretch, 1), "mm", ""});
                    out.checks.push_back({own + tr("from column to column, stress"), num(t.stress, 0), num(500.0 / 1.15, 0), "N/mm²", t.stress / (500.0 / 1.15), "EN 1992-1-1 6.1"});
                    out.checks.push_back({own + tr("from column to column, held in the block"), num(t.anchorage, 0), num(t.room, 0), "mm", t.anchorage / t.room, "EN 1992-1-1 8.4"});
                }
                if (c->loop) {
                    const FloorLoop& l = *c->loop;
                    ties.lines.push_back({tr("Round the foot of a gable's post, legs into the slab"), "", "Ø" + std::to_string(l.d) + " / " + num(l.leg, 0) + " mm", "", ""});
                    out.checks.push_back({own + tr("at a gable's post, stress"), num(l.stress, 0), num(500.0 / 1.15, 0), "N/mm²", l.use, "EN 1992-1-1 6.1"});
                }
                out.sections.push_back(std::move(ties));
            }
            if (c->hold && c->hold->force > 0.0) {
                const FloorHold& l = *c->hold;
                const std::string own = tr("Floor holding the braced columns' feet") + std::string(": ");
                out.sections.push_back({tr("Floor holding the braced columns' feet"), {{tr("Along the hall at a braced column's foot, design"), "H", num(l.force), "kN", ""}}});
                out.checks.push_back({own + tr("the block's side on the slab"), num(l.bearing, 2), num(l.bearingRd, 2), "N/mm²", l.bearing / l.bearingRd, "EN 1992-1-1 6.7"});
                out.checks.push_back({own + tr("the mesh through a sawn joint"), num(l.mesh), num(l.meshRd), "kN/m", l.mesh / l.meshRd, "EN 1992-1-1 6.1"});
                out.checks.push_back({own + tr("all the wind on the gables against the slab's friction"), num(l.all), num(l.rubs), "kN", l.all / l.rubs, "EN 1997-1 6.5.3"});
            }
            if (c->edge) {
                const EdgeCheck& e = *c->edge;
                const std::string own = tr("Frost strip") + std::string(": ");
                ReportSection strip{tr("Frost strip"), {}};
                strip.lines.push_back({tr("Wide / high / the longest between two blocks"), "", num(whole.edge.width, 0) + " / " + num(e.height, 0) + " / " + num(e.longest, 0), "mm", whole.floor.concrete});
                strip.lines.push_back({tr("Bars at its top and at its bottom / into the blocks"), "", std::to_string(e.bars) + "\xC3\x97 Ø" + std::to_string(e.d) + " / " + num(e.anchorage, 0) + " mm", "", "EN 1992-1-1 8.4"});
                strip.lines.push_back({tr("Hoops / bars on each side between"), "", "Ø" + std::to_string(e.link) + " / " + std::to_string(e.pitch) + " mm / " + std::to_string(e.sides) + "\xC3\x97 Ø10", "", "EN 1992-1-1 9.2.2"});
                if (e.wheel > 0.0) strip.lines.push_back({tr("A truck's wheel in the gate, design"), "Q", num(e.wheel), "kN", "EN 1991-1-1 6.3.2.3"});
                out.sections.push_back(std::move(strip));
                out.checks.push_back({own + tr("its bars"), num(e.steel, 0), num(e.given, 0), "mm²", e.steel / e.given, "EN 1992-1-1 6.1, 9.2"});
                if (e.shear > 0.0) out.checks.push_back({own + tr("shear"), num(e.shear), num(e.shearRd), "kN", e.shear / e.shearRd, "EN 1992-1-1 6.2"});
                out.checks.push_back({own + tr("the ground's pressure"), num(e.pressure, 0), num(whole.soil, 0), "kN/m²", e.pressure / whole.soil, "EN 1997-1 D"});
            }
        }
        const auto bars = [&](const char* what, const std::optional<Footing>& f1, const FootingCheck& k, int blocks) {
            if (!f1 || !whole.foundations) return;
            ReportSection s{tr(what), {}};
            double all = 0.0;
            for (const Rebar& each : blockBars(*f1, k, whole.floor.on && whole.tied ? whole.floor.thickness / 2.0 - f1->base.grout : 0.0)) {
                s.lines.push_back({jointName(each.name(), translate), "", std::to_string(each.places.size()) + "\xC3\x97 " + num(each.cut(), 0) + " mm / " + num(each.mass()) + " kg", "", ""});
                all += each.mass();
            }
            s.lines.push_back({tr("One block / all of them"), "", num(all, 0) + " / " + num(all * blocks, 0), "kg", ""});
            out.sections.push_back(std::move(s));
        };
        if (c->joints.useBase < 99.0) {
            bars("Bars of a block under a column: how many, cut length, mass", c->columnFooting, c->columnBlock, 2 * (f.bays + 1));
            bars("Bars of a block under a gable's post: how many, cut length, mass", c->postFooting, c->postBlock, (f.mono ? 2 : 4 * f.aisles) * static_cast<int>(c->posts.size()));
            bars("Bars of a block between two aisles: how many, cut length, mass", c->innerFooting, c->innerBlock, (f.aisles - 1) * (f.bays + 1));
            if (c->mezzanine) bars("Bars of a block under a mezzanine's column: how many, cut length, mass", c->mezzanine->footing, c->mezzanine->block, 2 * (whole.mezzanine.platform.bays + 1));
            if (c->annex) bars("Bars of a block under a lean-to's column: how many, cut length, mass", c->annex->footing, c->annex->block, f.bays + 1);
        }
        if (whole.gutters) {
            const std::string name = tr("Gutters") + std::string(": ");
            if (c->drain) {
                const RoofDrainCheck& k = *c->drain;
                ReportSection s{tr("Gutters"), {}};
                s.lines.push_back({tr("Half round gutter, its sheet / across"), "", std::to_string(k.gutter) + " / " + num(k.across, 0), "mm", "EN 612"});
                s.lines.push_back({tr("Downpipes on each side / the outlet's top at least"), "", std::to_string(k.at.size()) + "\xC3\x97 Ø" + std::to_string(k.pipe) + " / Ø" + num(k.funnel, 0) + " mm", "", "EN 12056-3 5.3"});
                s.lines.push_back({tr("The water's longest way to an outlet"), "", num(k.run, 1), "m", ""});
                out.sections.push_back(std::move(s));
                out.checks.push_back({name + tr("what runs in the gutter"), num(k.gutterFlow, 2), num(k.gutterRd, 2), "l/s", k.gutterFlow / k.gutterRd, "EN 12056-3 5.1"});
                out.checks.push_back({name + tr("what runs in a downpipe"), num(k.pipeFlow, 2), num(k.pipeRd, 2), "l/s", k.pipeFlow / k.pipeRd, "EN 12056-3 6.1"});
            } else {
                out.checks.push_back({tr("Gutters"), "", "", "", 99.0, "EN 12056-3"});
            }
            if (f.aisles > 1 && !c->valley) out.checks.push_back({tr("Gutters between the aisles"), "", "", "", 99.0, "EN 12056-3"});
            if (c->valley) {
                const ValleyDrainCheck& k = *c->valley;
                const std::string own = tr("Gutters between the aisles") + std::string(": ");
                ReportSection s{tr("Gutters between the aisles"), {}};
                s.lines.push_back({tr("Box gutter, wide / its downpipes along each"), "", num(500.0, 0) + " mm / " + std::to_string(k.at.size()) + "\xC3\x97 \xC3\x98" + std::to_string(k.pipe) + " mm", "", "EN 12056-3 5.2"});
                s.lines.push_back({tr("The water's longest way to an outlet"), "", num(k.run, 1), "m", ""});
                out.sections.push_back(std::move(s));
                out.checks.push_back({own + tr("what runs in the gutter"), num(k.gutterFlow, 2), num(k.gutterRd, 2), "l/s", k.gutterFlow / k.gutterRd, "EN 12056-3 5.1"});
                out.checks.push_back({own + tr("what runs in a downpipe"), num(k.pipeFlow, 2), num(k.pipeRd, 2), "l/s", k.pipeFlow / k.pipeRd, "EN 12056-3 6.1"});
            }
        }
        if (c->roofPanel && c->wallPanel) {
            ReportSection s{tr("Sandwich panels"), {}};
            const auto one = [&](const char* what, const PanelCheck& k, double thick, double pitch) {
                s.lines.push_back({tr(what), "", std::string(whole.cladding.core()) + " " + num(thick, 0) + " mm / " + num(pitch, 0) + " mm / " + num(k.weight, 3) + " kN/m²", "", ""});
                const std::string name = tr("Sandwich panels") + std::string(", ") + tr(what) + ": ";
                out.checks.push_back({name + tr("the thin face wrinkles"), num(k.stress, 1), num(k.wrinkles, 1), "N/mm²", k.useStress, "EN 14509 E.4.2"});
                out.checks.push_back({name + tr("the core in shear"), num(k.shear, 3), num(k.shearRd, 3), "N/mm²", k.useShear, "EN 14509 E.4.3"});
                out.checks.push_back({name + tr("deflection"), num(k.sag, 1), num(k.sag / k.useSag, 1), "mm", k.useSag, "EN 14509 E.5.4"});
            };
            one(FIELD("Roof: panel / purlins apart / weight"), *c->roofPanel, whole.cladding.roof, whole.purlin.pitch);
            one(FIELD("Walls: panel / rails apart / weight"), *c->wallPanel, whole.cladding.wall, whole.railPitch);
            out.checks.push_back({tr("Sandwich panels") + std::string(": ") + tr("their weight against the cladding as given"), "", "", "", c->usePanelWeight, "EN 1991-1-1"});
            out.sections.push_back(std::move(s));
            out.notes.push_back(capital(tr("the panels are checked with values common for their kind, as spans of one: the maker's tables for the panel bought decide, for heat and suction by its screws too")));
        }
        if (c->lights.each > 0) {
            ReportSection s{tr("Daylight through the roof"), {}};
            s.lines.push_back({tr("On each slope / one of them"), "", std::to_string(c->lights.each) + "\xC3\x97 / " + num(c->lights.width, 0) + " x " + num(c->lights.length, 0) + " mm", "", ""});
            s.lines.push_back({tr("All of them / of the floor's area"), "", num(c->lights.area) + " m² / " + num(c->lights.share) + " %", "", ""});
            out.sections.push_back(std::move(s));
            out.notes.push_back(capital(tr("the roof lights are to be safe to fall on (EN 1873, EN 1013) or fenced, and do not hold the purlins")));
        }
        if (!c->fire.empty()) {
            const std::string name = tr("Fire resistance") + std::string(" R ") + std::to_string(whole.fire.minutes);
            static const char* const by[] = {FIELD("no protection"), FIELD("a paint that foams up"), FIELD("gypsum boards round it"), FIELD("silicate boards round it"), FIELD("sprayed mineral wool")};
            ReportSection s{name, {}};
            s.lines.push_back({tr("Gas after that time, ISO 834"), "θg", num(fireGas(whole.fire.minutes), 0), "°C", "EN 1991-1-2 3.2.1"});
            s.lines.push_back({tr("Protected by"), "", tr(by[static_cast<int>(whole.fire.protection)]), "", ""});
            s.lines.push_back({tr("Loads in the fire against the cold design loads"), "ηfi", num(c->fireLoads, 2), "", "2.4.2"});
            for (const FireCheck& k : c->fire) {
                const bool box = fireMaterial(whole.fire.protection) != nullptr && fireMaterial(whole.fire.protection)->box;
                s.lines.push_back({tr(k.name.c_str()) + std::string(": ") + tr("section factor / bare it stands"), "Am/V", num(box && k.thickness > 0.0 ? k.shape.box : k.shape.factor, 0) + " 1/m / " + num(k.lasts, 0) + " min", "", "4.2.5"});
                if (k.thickness > 0.0) s.lines.push_back({tr(k.name.c_str()) + std::string(": ") + tr("protection thick"), "dp", num(k.thickness, k.thickness == std::floor(k.thickness) ? 0 : 1), "mm", "4.2.5.2"});
                if (k.painted) s.lines.push_back({tr(k.name.c_str()) + std::string(": ") + tr("the paint's thickness by its maker's table for"), "θa,cr", num(std::floor(k.critical / 10.0) * 10.0, 0), "°C", "EN 13381-8"});
                out.checks.push_back({name + ": " + tr(k.name.c_str()) + (k.painted ? std::string(", ") + tr("a paint can hold it from 350 °C on") : std::string()), num(k.painted ? 350.0 : k.reached, 0), num(k.critical, 0), "°C", k.use, k.painted ? "EN 13381-8" : "EN 1993-1-2 4.2.4"});
            }
            if (c->fireArea > 0.0) s.lines.push_back({tr("Steel to protect"), "", num(c->fireArea, 0), "m²", ""});
            out.sections.push_back(std::move(s));
            std::erase(out.notes, capital(tr("not in it: a fire")));
            out.notes.push_back(capital(tr("in a fire snow counts with its ψ1 (EN 1990 Table A1.1); plates, cleats and fly braces are protected as the bars they belong to")));
            if (whole.fire.protection == FireProtection::Paint) out.notes.push_back(capital(tr("the paint and its thickness are chosen by its approval for the section factors and critical temperatures above")));
            if (!whole.fireAll) out.notes.push_back(capital(tr("the purlins and rails are left out of the fire: something else has to hold the frames sideways then")));
        }
        out.worst = c->worst;
        out.verdict = c->worst <= 1.0 ? tr("It carries it.") : tr("It does not carry it.");
        for (ReportSection& s : out.sections)
            for (ReportLine& line : s.lines) line.text = capital(line.text);
        return out;
    }
};

[[maybe_unused]] const char* const kParts[] = {FIELD("Canopy"), FIELD("purlins with the drifted snow"), FIELD("rafters under snow and wind"), FIELD("rafters lifted by the wind"), FIELD("sag of its rafters"), FIELD("fly braces of its rafters"), FIELD("columns"), FIELD("the plate on the hall's column"),
    FIELD("the bolts of its columns' heads"), FIELD("crosses of its roof and wall"), FIELD("the bases of its columns"), FIELD("the hall's columns across the gap in the wall's crosses"), FIELD("studs of its end walls"), FIELD("its gate's frame"), FIELD("its gutter"),
    FIELD("joists"), FIELD("sag of the joists"), FIELD("main beams"), FIELD("sag of the main beams"), FIELD("the anchors at the stairs' foot"), FIELD("the bolts at the stairs' top"), FIELD("its sway in an earthquake"), FIELD("clear of the hall's columns in an earthquake"),
    FIELD("its columns"), FIELD("fin plates of joists and main beams"), FIELD("its crosses"), FIELD("headroom under it"), FIELD("headroom on it, under the rafters"),
    FIELD("its stairs"), FIELD("the joist with the stairs on it"), FIELD("Foundation under the lean-to's columns"), FIELD("Foundation under the mezzanine's columns"), FIELD("Bars of a block between two aisles: how many, cut length, mass"),
    FIELD("Bars of a block under a lean-to's column: how many, cut length, mass"), FIELD("Bars of a block under a mezzanine's column: how many, cut length, mass"),
    FIELD("Lean-to's rafters"), FIELD("Lean-to's columns"), FIELD("Mezzanine's joists"), FIELD("Mezzanine's main beams"), FIELD("Mezzanine's columns"), FIELD("Columns"), FIELD("Rafters"), FIELD("Gable posts"), FIELD("Roof diagonals"), FIELD("Wall diagonals"), FIELD("Posts and eaves struts"), FIELD("Bars of a block under a column: how many, cut length, mass"), FIELD("Bars of a block under a gable's post: how many, cut length, mass"), FIELD("Gate"), FIELD("Door"), FIELD("Windows"), FIELD("Pull in a tie of the floor, design"), FIELD("Level force, design"), FIELD("Frame"), FIELD("Purlins"), FIELD("Wall rails"), FIELD("Bracing"), FIELD("pressed in, bending with the axial force and buckling"), FIELD("pulled out, its inside flange free"), FIELD("deflection"),
    FIELD("a bolt of the head, shear"), FIELD("a bolt of the head, bearing in the slot"), FIELD("the fin in bending"), FIELD("the fin's welds"), FIELD("the foot"), FIELD("Fly braces of the rafters"), FIELD("Fly braces of the columns")};

}  // namespace

void addHallStudy(std::vector<std::unique_ptr<SteelStudy>>& all) { all.push_back(std::make_unique<HallStudy>()); }

}  // namespace ctrl3d::core
