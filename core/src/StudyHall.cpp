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
    static const std::vector<ToolboxKind> all = {ToolboxKind::IBeam, ToolboxKind::WideBeamA, ToolboxKind::Channel, ToolboxKind::ChannelN, ToolboxKind::SquareTube, ToolboxKind::RectTube, ToolboxKind::HotSquareTube, ToolboxKind::HotRectTube};
    return all;
}

class HallStudy : public SteelStudy {
public:
    SteelHall h;
    HallStudy() {
        h.purlin.size = "180";
        h.rail.size = "160", h.rail.sagRods = 1;
        h.rail.rail = true;
    }
    const char* id() const override { return "steel_hall"; }
    const char* title() const override { return FIELD("Whole hall"); }
    const char* about() const override {
        return "A whole portal frame hall from its span, height, slope and bays: the frames with second order forces, their corner, ridge and base joints, the purlins, the wall rails, the wind bracing of roof and walls, "
               "each checked with the forces the others give it (EN 1990, EN 1991, EN 1993). 'design' finds every section. The model holds every member cut to length with its plates, cleats, holes and bolts, the parts list, the drawing and the NC files.";
    }
    std::vector<SteelField> fields() override {
        std::vector<SteelField> all = portalFields(h.frame);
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
            .group(FIELD("Model"))
            .flag("fasteners", FIELD("With the bolts of purlins, rails and bracing"), h.fasteners)
            .take();
        for (SteelField& each : more) all.push_back(std::move(each));
        return all;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const auto found = designHall(h);
        if (found) h = *found;
        return found.has_value();
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override { return hallModel(h, error); }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto c = checkHall(h);
        if (!c) return std::nullopt;
        const Writer tr(translate);
        const SteelHall whole = hallTogether(h, &c->frame);
        const PortalFrame& f = whole.frame;
        const double length = f.bays * f.spacing;
        JointReport out = start(tr, tr("Hall") + " " + num(f.span / 1000.0, 1) + " x " + num(length / 1000.0, 1) + " m, " + tr("eaves") + " " + num(f.eaves / 1000.0, 1) + " m");
        out.title = tr("Calculation of a structure");
        out.standard = "EN 1993-1-1";
        giveFields(out, tr, fields());
        ReportSection found{tr("The hall"), {}};
        found.lines.push_back({tr("Frames / bays"), "", std::to_string(f.bays + 1) + " / " + std::to_string(f.bays), "", ""});
        found.lines.push_back({tr("Columns / rafters"), "", nameOf(f.columnKind, f.columnSize) + " / " + nameOf(f.rafterKind, f.rafterSize), "", ""});
        found.lines.push_back({tr("Purlins on each slope / between them"), "", std::to_string(c->frame.purlinsAt.size()) + "\xC3\x97 " + nameOf(whole.purlin.kind, whole.purlin.size) + " / " + num(whole.purlin.pitch, 0) + " mm", "", ""});
        found.lines.push_back({tr("Rails on each wall / between them"), "", std::to_string(c->railsAt.size()) + "\xC3\x97 " + nameOf(whole.rail.kind, whole.rail.size) + " / " + num(c->railsAt.size() > 1 ? c->railsAt[1] - c->railsAt[0] : 0.0, 0) + " mm", "", ""});
        found.lines.push_back({tr("Weight of the bars"), "", num(c->steel / 1000.0, 2), "t", ""});
        found.lines.push_back({tr("on the ground plan"), "", num(c->steel / (f.span * length / 1e6)), "kg/m²", ""});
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
        part("Wall rails", purlinReport(whole.rail, translate), own("wall_rail"), false);
        part("Bracing", bracingReport(whole.bracing, translate), own("hall_bracing"), true);
        out.worst = c->worst;
        out.verdict = c->worst <= 1.0 ? tr("It carries it.") : tr("It does not carry it.");
        for (ReportSection& s : out.sections)
            for (ReportLine& line : s.lines) line.text = capital(line.text);
        return out;
    }
};

[[maybe_unused]] const char* const kParts[] = {FIELD("Frame"), FIELD("Purlins"), FIELD("Wall rails"), FIELD("Bracing")};

}  // namespace

void addHallStudy(std::vector<std::unique_ptr<SteelStudy>>& all) { all.push_back(std::make_unique<HallStudy>()); }

}  // namespace ctrl3d::core
