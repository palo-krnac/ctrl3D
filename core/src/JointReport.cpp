#include "ctrl3d/core/JointReport.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/core/Toolbox.h"

// tools/i18n.py finds the texts by this and by the calls of the Writers.
#ifndef QT_TRANSLATE_NOOP
#define QT_TRANSLATE_NOOP(context, text) text
#endif

namespace ctrl3d::core {

namespace {

// 12,5 as on the drawings (ISO 80000-1).
std::string num(double value, int decimals = 1) {
    char out[48];
    std::snprintf(out, sizeof out, "%.*f", decimals, value);
    std::string text = out;
    std::replace(text.begin(), text.end(), '.', ',');
    return text == "-0" || text == "-0,0" || text == "-0,00" ? text.substr(1) : text;
}
// A given size: no more decimals than it has.
std::string given(double value) {
    std::string text = num(value, 2);
    while (text.back() == '0') text.pop_back();
    if (text.back() == ',') text.pop_back();
    return text;
}

std::string fill(std::string text, const std::vector<std::string>& with) {
    for (std::size_t i = with.size(); i-- > 0;) {
        const std::string mark = "%" + std::to_string(i + 1);
        if (const auto at = text.find(mark); at != std::string::npos) text.replace(at, mark.size(), with[i]);
    }
    return text;
}

std::string nameOf(ToolboxKind kind, const std::string& size) { return toolboxDesignation(Standard::Iso, kind, size, 0.0); }

// With a capital: Latin letters of the languages the window speaks.
std::string capital(std::string text) {
    if (text.empty()) return text;
    const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
    if (text[0] >= 'a' && text[0] <= 'z') {
        text[0] = static_cast<char>(text[0] - 'a' + 'A');
    } else if (text.size() > 1 && byte(0) >= 0xC3 && byte(0) <= 0xC5) {
        unsigned code = (byte(0) & 0x1Fu) << 6 | (byte(1) & 0x3Fu);
        if (code >= 0xE0 && code <= 0xFE && code != 0xF7) code -= 0x20;
        else if ((code >= 0x139 && code <= 0x148) || (code >= 0x179 && code <= 0x17E)) code -= code % 2 == 0 ? 1 : 0;
        else if (code >= 0x100 && code <= 0x177) code -= code % 2;
        text[0] = static_cast<char>(0xC0 | (code >> 6));
        text[1] = static_cast<char>(0x80 | (code & 0x3F));
    }
    return text;
}

class Writer {
public:
    explicit Writer(const Translate& translate) : m_translate(translate) {}
    std::string operator()(const char* text) const { return m_translate ? m_translate(text) : std::string(text); }

private:
    const Translate& m_translate;
};

JointReport start(const Writer& tr, std::string subtitle) {
    JointReport out;
    out.title = tr("Joint calculation");
    out.subtitle = std::move(subtitle);
    out.checksHeading = tr("Checks");
    out.actingHeading = tr("Acting");
    out.resistanceHeading = tr("Resistance");
    out.useHeading = tr("Utilisation");
    out.clauseHeading = tr("Clause");
    out.notesHeading = tr("Notes");
    out.page = tr("Page");
    return out;
}

void finish(JointReport& out, const Writer& tr, const Translate& translate, double worst, const std::vector<std::string>& notes) {
    out.worst = worst;
    out.verdict = worst <= 1.0 ? tr("It carries it.") : tr("It does not carry it.");
    for (ReportSection& section : out.sections)
        for (ReportLine& line : section.lines) line.text = capital(line.text);
    for (ReportCheck& check : out.checks) check.text = capital(check.text);
    out.notes.push_back(tr("Clauses without a standard are those of EN 1993-1-8."));
    for (const std::string& note : notes) out.notes.push_back(capital(jointNote(note, translate)));
}

ReportSection factors(const Writer& tr, bool concrete) {
    ReportSection out{tr("Partial factors (recommended values)"), {}};
    out.lines.push_back({tr("Cross-sections and buckling"), "γM0, γM1", num(1.0, 2), "", "EN 1993-1-1 6.1"});
    out.lines.push_back({tr("Bolts, welds, bearing, net sections"), "γM2", num(1.25, 2), "", "2.2"});
    if (concrete) out.lines.push_back({tr("Concrete"), "γc, γMc", num(1.5, 2), "", "EN 1992-1-1, -4"});
    return out;
}

std::string limitName(const EndPlateRow& row, const Writer& tr) {
    const std::vector<std::string> mode = {std::to_string(row.mode)};
    const std::vector<std::string> group = {std::to_string(row.groupFirst), std::to_string(row.groupLast)};
    switch (row.limit) {
        case EndPlateLimit::Plate:             return fill(tr("end plate, mode %1"), mode);
        case EndPlateLimit::BeamWeb:           return tr("beam web in tension");
        case EndPlateLimit::Group:             return fill(tr("rows %1–%2 as a group"), group);
        case EndPlateLimit::GroupWeb:          return tr("beam web in tension (group)");
        case EndPlateLimit::StiffRow:          return tr("a stiff row above (6.2.7.2(9))");
        case EndPlateLimit::Compression:       return tr("the compression flange");
        case EndPlateLimit::ColumnFlange:      return fill(tr("column flange, mode %1"), mode);
        case EndPlateLimit::ColumnWeb:         return tr("column web in tension");
        case EndPlateLimit::ColumnGroup:       return fill(tr("column flange, rows %1–%2"), group);
        case EndPlateLimit::ColumnGroupWeb:    return tr("column web in tension (group)");
        case EndPlateLimit::WebPanel:          return tr("the column web panel in shear");
        case EndPlateLimit::ColumnCompression: return tr("the column web in compression");
    }
    return {};
}

std::string className(const std::string& name, const Writer& tr) {
    if (name == "rigid") return tr("rigid");
    if (name == "semi-rigid") return tr("semi-rigid");
    if (name == "nominally pinned") return tr("nominally pinned");
    if (name == "full strength") return tr("full strength");
    if (name == "partial strength") return tr("partial strength");
    return name;
}

std::string stateName(const std::string& name, const Writer& tr) {
    if (name == "one side in tension") return tr("One side in tension");
    if (name == "both in compression") return tr("Both flanges in compression");
    if (name == "both in tension") return tr("Both sides' anchors in tension");
    return name;
}

// What a force along a beam is checked for beside what its shear is.
[[maybe_unused]] const char* const kAlong[] = {
    QT_TRANSLATE_NOOP("Joint", "the column's own buckling"),
    QT_TRANSLATE_NOOP("Joint", "the flange bolts in shear"),
    QT_TRANSLATE_NOOP("Joint", "bearing at the flange bolts"),
    QT_TRANSLATE_NOOP("Joint", "the flange plates"),
    QT_TRANSLATE_NOOP("Joint", "the flange plates in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the column's flange with its holes"),
    QT_TRANSLATE_NOOP("Joint", "the web bolts in shear"),
    QT_TRANSLATE_NOOP("Joint", "bearing at the web bolts"),
    QT_TRANSLATE_NOOP("Joint", "the web plates"),
    QT_TRANSLATE_NOOP("Joint", "the web plates in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the end plates pulled apart"),
    QT_TRANSLATE_NOOP("Joint", "the bolts, shear and pull"),
    QT_TRANSLATE_NOOP("Joint", "bearing on the end plates"),
    QT_TRANSLATE_NOOP("Joint", "the pressed flange through the end plates"),
    QT_TRANSLATE_NOOP("Joint", "the flange welds"),
    QT_TRANSLATE_NOOP("Joint", "the web welds"),
    QT_TRANSLATE_NOOP("Joint", "the plate, gross and net"),
    QT_TRANSLATE_NOOP("Joint", "block tearing of the beam's web"),
    QT_TRANSLATE_NOOP("Joint", "the plate in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the column's web behind the joint"),
    QT_TRANSLATE_NOOP("Joint", "the angles, gross and net"),
    QT_TRANSLATE_NOOP("Joint", "the angles pulled off the support"),
    QT_TRANSLATE_NOOP("Joint", "the angles in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the column's flange in bending"),
    QT_TRANSLATE_NOOP("Joint", "the support's bolts, shear and pull"),
    QT_TRANSLATE_NOOP("Joint", "the girder's web bent out of its plane"),
    QT_TRANSLATE_NOOP("Joint", "the beam at its notch"),
    QT_TRANSLATE_NOOP("Joint", "the plate pulled off the support"),
    QT_TRANSLATE_NOOP("Joint", "the beam's web at the plate"),
    QT_TRANSLATE_NOOP("Joint", "the notch's size"),
    QT_TRANSLATE_NOOP("Joint", "the joint does not fit"),
    QT_TRANSLATE_NOOP("Joint", "the column below the beams in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the column's section under the beams"),
    QT_TRANSLATE_NOOP("Joint", "the column over the beams in buckling"),
    QT_TRANSLATE_NOOP("Joint", "the column's section over the beams"),
    QT_TRANSLATE_NOOP("Joint", "the column's web in shear"),
    QT_TRANSLATE_NOOP("Joint", "bearing on the column's web"),
    QT_TRANSLATE_NOOP("Joint", "the column's web bent out of its plane"),
    QT_TRANSLATE_NOOP("Joint", "the beam at its trimmed flanges"),
};

// A beam on a girder's web: where it sits, its notches, and what they and the web carry.
void girderLines(ReportSection& in, ReportSection& work, const GirderSupport& g, const GirderCheck& on, const Writer& tr) {
    if (!on.upright) in.lines.push_back({tr("Beam's top under the girder's"), "", given(g.drop), "mm", ""});
    in.lines.push_back({tr("First bolt under the beam's top"), "", num(on.first), "mm", ""});
    if (on.both) {
        in.lines.push_back({tr("Shear of the beam opposite"), "VEd,2", given(g.otherShear), "kN", ""});
        in.lines.push_back({tr("Force along the beam opposite (+ pull)"), "NEd,2", given(g.otherAxial), "kN", ""});
    }
    if (on.length <= 0.0) return;
    if (on.upright) {
        in.lines.push_back({tr("Beam's flanges trimmed: width / length"), "", num(on.trim, 0) + " / " + num(on.length, 0), "mm", ""});
        work.lines.push_back({tr("Column's web to the end of the trimmed flanges"), "", num(on.reach), "mm", ""});
        return;
    }
    in.lines.push_back({tr("Notch: top / bottom / length"), "", num(on.top, 0) + " / " + num(on.bottom, 0) + " / " + num(on.length, 0), "mm", ""});
    work.lines.push_back({tr("Beam's height left at the notch"), "", num(on.left), "mm", ""});
    work.lines.push_back({tr("Girder's web to the notch's end"), "", num(on.reach), "mm", ""});
}
void girderChecks(JointReport& out, const GirderCheck& on, double V, const Writer& tr) {
    const auto check = [&](const std::string& name, double resistance, const char* clause, bool web = false) {
        const double acting = web ? on.onWeb : V;  // the web has both beams
        if (resistance > 0.0) out.checks.push_back({name, num(acting), num(resistance), "kN", std::min(acting / resistance, 99.0), clause});
    };
    check(tr("block tearing of the beam's web"), on.notchTearing, "3.10.2");
    check(tr(on.upright ? "the beam at its trimmed flanges" : "the beam at its notch"), on.notchBending, "EN 1993-1-1 6.2.8");
    check(tr(on.upright ? "the column's web in shear" : "the girder's web in shear"), on.webShear, "EN 1993-1-1 6.2.6", true);
    check(tr(on.upright ? "bearing on the column's web" : "bearing on the girder's web"), on.webBearing, "Tab. 3.4", true);
    if (on.both && on.across > 0.0) {
        const double use = std::min(on.across / on.webOut + std::pow(on.onWeb / on.webShear, 2.0), 99.0);
        out.checks.push_back({tr(on.upright ? "the column's web bent out of its plane" : "the girder's web bent out of its plane") + ", V + N", "", "", "", use, "Tab. 7.13"});
    }
    if (on.both) out.checks.push_back({tr("the joint of the beam opposite") + ": " + tr(on.otherDecides.c_str()), "", "", "", on.otherUse, "3.4 - 3.10"});
    if (on.length <= 0.0 || on.upright) return;
    const double deep = std::max(on.top, on.bottom);
    out.checks.push_back({tr("the notch's length"), num(on.length, 0), num(on.lengthLimit, 0), "mm", on.length / on.lengthLimit, "SCI P358"});
    out.checks.push_back({tr("the notch's depth"), num(deep, 0), num(on.depthLimit, 0), "mm", deep / on.depthLimit, "SCI P358"});
}

// The force along the beam: its resistances each way, then the checks; "V + N" are the two together.
void alongLines(ReportSection& work, const AlongCheck& along, const Writer& tr) {
    work.lines.push_back({tr("Along the beam, pulled") + ": " + tr(along.governsPull.c_str()), "Nt,Rd", num(along.pull), "kN", ""});
    work.lines.push_back({tr("Along the beam, pushed") + ": " + tr(along.governsPush.c_str()), "Nc,Rd", num(along.push), "kN", ""});
}
void alongChecks(JointReport& out, const AlongCheck& along, double axial, const Writer& tr) {
    if (axial == 0.0) return;
    for (const AlongRow& row : along.rows) {
        const double resistance = axial > 0.0 ? row.pull : row.push;
        if (resistance > 0.0)
            out.checks.push_back({tr(row.name.c_str()) + ", N", num(std::fabs(axial)), num(resistance), "kN", std::min(std::fabs(axial) / resistance, 99.0), row.clause});
    }
    for (const TogetherRow& row : along.together) out.checks.push_back({tr(row.name.c_str()) + ", V + N", "", "", "", row.use, row.clause});
}

const char* const kNotes[] = {
    QT_TRANSLATE_NOOP("Joint", "the lower column is smaller than the upper one"),
    QT_TRANSLATE_NOOP("Joint", "the flange bolts are too near the flange's edge: a smaller gauge"),
    QT_TRANSLATE_NOOP("Joint", "the flange bolts sit on the column's root radius: a larger gauge"),
    QT_TRANSLATE_NOOP("Joint", "inner plates go only with two columns of the same size"),
    QT_TRANSLATE_NOOP("Joint", "the upper column's flanges do not stand on the lower one's: end plates, or a splice with a gap"),
    QT_TRANSLATE_NOOP("Joint", "the nuts inside the flanges run into the web's bolts"),
    QT_TRANSLATE_NOOP("Joint", "the inner flange plates run into the web plates"),
    QT_TRANSLATE_NOOP("Joint", "the packs over d/3: the bolts' shear lowered by βp = %1 (3.6.1(12))"),
    QT_TRANSLATE_NOOP("Joint", "the ends are machined for full contact (EN 1090-2): the plates and their bolts take 25 % of the compression at least (6.2.7.1(14))"),
    QT_TRANSLATE_NOOP("Joint", "no contact: the moments are taken as 25 % of the section's at least, the shears as 2.5 % of its axial resistance (6.2.7.1(13))"),
    QT_TRANSLATE_NOOP("Joint", "the end plates are smaller than the column"),
    QT_TRANSLATE_NOOP("Joint", "the bolts are too near the end plates' edges"),
    QT_TRANSLATE_NOOP("Joint", "the bolts' washers sit on the flange welds: further off the flange"),
    QT_TRANSLATE_NOOP("Joint", "the bolts' washers sit on the web's welds: a larger gauge"),
    QT_TRANSLATE_NOOP("Joint", "the bolts run into each other between the flanges"),
    QT_TRANSLATE_NOOP("Joint", "the end plates are too thin to lead the upper column's flanges onto the lower one's"),
    QT_TRANSLATE_NOOP("Joint", "the end plates meet in full contact (EN 1090-2); the friction between them is not counted"),
    QT_TRANSLATE_NOOP("Joint", "a splice away from a floor: the moments of the column's own buckling (second order) belong to the given ones, or give the column's length"),
    QT_TRANSLATE_NOOP("Joint", "the column buckles under this force before the splice matters"),
    QT_TRANSLATE_NOOP("Joint", "the column itself does not carry the force in buckling: see its own check"),
    QT_TRANSLATE_NOOP("Joint", "the moments of the column's own buckling are counted: a bow by its buckling curve between the two floors, about one axis at a time (EN 1993-1-1 5.3.2(11)); the column is braced"),
    QT_TRANSLATE_NOOP("Joint", "the webs differ by less than 2 mm: no packs under the web plates"),
    QT_TRANSLATE_NOOP("Joint", "the packs are loose plates, held by the bolts alone"),
    QT_TRANSLATE_NOOP("Joint", "the splice does not fit the column, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the column or the bolt is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the section is of class 4: its effective area and moduli by EN 1993-1-5"),
    QT_TRANSLATE_NOOP("Joint", "the column is pulled: its joints and its base have to hold that"),
    QT_TRANSLATE_NOOP("Joint", "the frame is taken as braced, the column held at each floor both ways; in one that sways the buckling factors are over 1"),
    QT_TRANSLATE_NOOP("Joint", "beams on both sides turn the column least when both are loaded: check the case with one side unloaded too"),
    QT_TRANSLATE_NOOP("Joint", "the column itself, its compression and bending, is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "a beam on the other side of the column's web, if there is one, is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the beam is taken as held against lateral-torsional buckling: trimmed flanges lower its resistance to it"),
    QT_TRANSLATE_NOOP("Joint", "the column's web under a force along the beam: yield lines as in Table 7.13, its flanges taken as free to turn"),
    QT_TRANSLATE_NOOP("Joint", "the bolts through the column's web hold both beams: the first one must be held while the second goes on"),
    QT_TRANSLATE_NOOP("Joint", "the nuts of the bolts through the column's web run into the beam's: a larger z or gauge"),
    QT_TRANSLATE_NOOP("Joint", "the beam's flanges are trimmed too little for the column's"),
    QT_TRANSLATE_NOOP("Joint", "the column is too small: nothing would be left of the beam's flanges between its own"),
    QT_TRANSLATE_NOOP("Joint", "the joint is wider than the column's web between its root radii"),
    QT_TRANSLATE_NOOP("Joint", "the joint is taller than the beam's web between the root radii"),
    QT_TRANSLATE_NOOP("Joint", "the plate is thick for its bolts: the joint is stiffer than a pin, a thinner plate or larger bolts let it turn"),
    QT_TRANSLATE_NOOP("Joint", "the welds are weaker than the beam's web: they could break before the plate bends"),
    QT_TRANSLATE_NOOP("Joint", "the plate stands past the column flange's edges"),
    QT_TRANSLATE_NOOP("Joint", "the washers sit on the welds: the lines of bolts further apart"),
    QT_TRANSLATE_NOOP("Joint", "the support is not known: the plate's back lies on the plane z = 0, without bolts"),
    QT_TRANSLATE_NOOP("Joint", "a beam on the other side of the girder's web, if there is one, is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the bolts through the girder's web hold both beams: the first one must be held while the second goes on"),
    QT_TRANSLATE_NOOP("Joint", "the nuts of the bolts through the girder run into the web's bolts: a larger z or gauge"),
    QT_TRANSLATE_NOOP("Joint", "nothing is left of the beam between its notches"),
    QT_TRANSLATE_NOOP("Joint", "the notch is too small for the girder's flange"),
    QT_TRANSLATE_NOOP("Joint", "the joint is taller than the webs' flat between the notches and the root radii"),
    QT_TRANSLATE_NOOP("Joint", "the girder itself, its bending and its torsion, is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the beam is taken as held against lateral-torsional buckling: a notch lowers its resistance to it"),
    QT_TRANSLATE_NOOP("Joint", "the girder's web under a force along the beam: yield lines as in Table 7.13, its flanges taken as free to turn"),
    QT_TRANSLATE_NOOP("Joint", "a long joint (over 15 d): the shear resistance lowered by βLf = %1 (3.8)"),
    QT_TRANSLATE_NOOP("Joint", "the inner columns' bearing is taken as the edge columns' (on the safe side)"),
    QT_TRANSLATE_NOOP("Joint", "e1 under 1.2 d0 = %1 mm (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "e2 under 1.2 d0 = %1 mm (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "p1 under 2.2 d0 = %1 mm (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "p2 under 2.4 d0 = %1 mm (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "an edge distance over 4 t + 40 mm: open to rust (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "p1 over 14 t or 200 mm (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "shorter than 30 mm or 6 a: a weld that carries no load (4.5.1)"),
    QT_TRANSLATE_NOOP("Joint", "a throat under 3 mm (4.5.2)"),
    QT_TRANSLATE_NOOP("Joint", "a long lap weld (over 150 a): lowered by βLw (4.11)"),
    QT_TRANSLATE_NOOP("Joint", "the column web buckles under the flange's push: ρ = %1 (6.2.6.2)"),
    QT_TRANSLATE_NOOP("Joint", "the plate thicker than 0.36 d √(fub/fy): little rotation capacity (6.4.2)"),
    QT_TRANSLATE_NOOP("Joint", "the support taken as rigid: a column's flange and web are not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the haunched web is slender: counted elastic, or not at all over 124 ε"),
    QT_TRANSLATE_NOOP("Joint", "the haunch's flange and web should be no thinner than the beam's (6.2.6.7(2))"),
    QT_TRANSLATE_NOOP("Joint", "the beam's bottom flange inside the haunch is not counted; the beam past the haunch and the column need their own check"),
    QT_TRANSLATE_NOOP("Joint", "the beam's bottom flange inside the haunch is not counted; the beam past the haunch needs its own check"),
    QT_TRANSLATE_NOOP("Joint", "two equal beams plate to plate, the same moment on both"),
    QT_TRANSLATE_NOOP("Joint", "the moment pulls the bottom; wind that lifts the roof turns it: give its forces too"),
    QT_TRANSLATE_NOOP("Joint", "no bolt row at the other flange takes the moment turned by the wind"),
    QT_TRANSLATE_NOOP("Joint", "the moment pulls the top; wind that lifts the roof turns it: give its forces too"),
    QT_TRANSLATE_NOOP("Joint", "the plate on the column's end is not counted as a stiffener of its flange"),
    QT_TRANSLATE_NOOP("Joint", "the column ends too near its top bolt row"),
    QT_TRANSLATE_NOOP("Joint", "the haunch is steeper than 45° to the beam (6.2.6.7(2))"),
    QT_TRANSLATE_NOOP("Joint", "a bolt row sits on the beam's bottom flange inside the haunch"),
    QT_TRANSLATE_NOOP("Joint", "an unstiffened column that ends over the joint"),
    QT_TRANSLATE_NOOP("Joint", "an unstiffened column that runs on past the joint"),
    QT_TRANSLATE_NOOP("Joint", "the stiffeners taken as welded to both flanges and the web, level with the beam's flanges; their welds to the flanges are not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the welds are weaker than the joint (6.2.3(4)): size them for Mj,Rd"),
    QT_TRANSLATE_NOOP("Joint", "one bolt cannot take the moment V z: give two at least"),
    QT_TRANSLATE_NOOP("Joint", "welds under 0.5 tp: the plate is stronger than its welds"),
    QT_TRANSLATE_NOOP("Joint", "the plate over 0.5 d: it may not rotate enough for a pinned joint"),
    QT_TRANSLATE_NOOP("Joint", "the plate under 0.6 h of the beam: the beam may twist at its end"),
    QT_TRANSLATE_NOOP("Joint", "an edge under 1.2 d0 (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "p1 under 2.2 d0 (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "flange: %1"),
    QT_TRANSLATE_NOOP("Joint", "the inner plates: the bolts do not fall on them beside the web"),
    QT_TRANSLATE_NOOP("Joint", "the holes in the tension flange count: 0.9 Af,net fu/γM2 under Af fy/γM0 (6.2.5(4))"),
    QT_TRANSLATE_NOOP("Joint", "the web plates are taller than the web between the root radii"),
    QT_TRANSLATE_NOOP("Joint", "the web plates cover under half the web: the web may not take its share"),
    QT_TRANSLATE_NOOP("Joint", "the plates in compression: p1 and the free edges taken as Table 3.3 allows"),
    QT_TRANSLATE_NOOP("Joint", "the column's flange and web in compression limit the compression side (6.2.6.7)"),
    QT_TRANSLATE_NOOP("Joint", "the column's web in tension limits the anchors (6.2.6.3)"),
    QT_TRANSLATE_NOOP("Joint", "weak axis: the anchors sit within the flanges' width, the plate is taken as stiff there"),
    QT_TRANSLATE_NOOP("Joint", "two moments: My/Mj,Rd,y + Mz/Mj,Rd,z, each at the whole axial force (on the safe side)"),
    QT_TRANSLATE_NOOP("Joint", "the foundation thinner than hef + the head + cover: the anchors do not fit (EN 1992-4)"),
    QT_TRANSLATE_NOOP("Joint", "an anchor nearer the edge than 0.5 hef: check blow-out (EN 1992-4 7.2.1.8)"),
    QT_TRANSLATE_NOOP("Joint", "EN 1992-4: splitting is taken as prevented by the reinforcement; no supplementary reinforcement counted"),
    QT_TRANSLATE_NOOP("Joint", "α over 1 needs the foundation larger than the plate (EN 1992-1-1 6.7)"),
    QT_TRANSLATE_NOOP("Joint", "grout over 0.2 of the plate: βj 2/3 is not justified (6.2.5(7))"),
    QT_TRANSLATE_NOOP("Joint", "the support is not known: the beam and its plate alone, without bolts"),
    QT_TRANSLATE_NOOP("Joint", "the weld on the beam's side is larger than the gap before the beam's end: shown smaller"),
    QT_TRANSLATE_NOOP("Joint", "the support is not known: the plate's welded edge lies on the plane z = 0"),
    QT_TRANSLATE_NOOP("Joint", "the IPN's flanges slope 14 %: taper washers are not in the model"),
    QT_TRANSLATE_NOOP("Joint", "the foundation is left out: give its edges both ways and its depth to have it"),
    QT_TRANSLATE_NOOP("Joint", "the bolts under 1.2 d0 from the column flange's edge (Table 3.3)"),
    QT_TRANSLATE_NOOP("Joint", "the angles under 0.6 h of the beam: the beam may twist at its end"),
    QT_TRANSLATE_NOOP("Joint", "the support itself is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the standard has no rule for a block torn out by both forces: their shares are added, on the safe side"),
    QT_TRANSLATE_NOOP("Joint", "the angles stand past the column flange's edges"),
    QT_TRANSLATE_NOOP("Joint", "the angles are taller than the beam's web between the root radii"),
    QT_TRANSLATE_NOOP("Joint", "a bolt's head or washer sits on the angle's root radius"),
    QT_TRANSLATE_NOOP("Joint", "the web's bolts run into the heads of the support's bolts: a larger z"),
    QT_TRANSLATE_NOOP("Joint", "the washers sit on the column's root radius: a larger gauge"),
    QT_TRANSLATE_NOOP("Joint", "the support is not known: the angles' backs lie on the plane z = 0, without bolts to it"),
    QT_TRANSLATE_NOOP("Joint", "a lap with one row of bolts: washers under both the head and the nut (3.6.1(10))"),
    QT_TRANSLATE_NOOP("Joint", "the shear lag at the tube's slot by AISC 360 Table D3.1: EN 1993 has no rule for it"),
    QT_TRANSLATE_NOOP("Joint", "the slot's welds are shorter than the tube is high"),
    QT_TRANSLATE_NOOP("Joint", "each of the two angles taken as one by itself (3.10.3), on the safe side"),
    QT_TRANSLATE_NOOP("Joint", "the system line meets the corner of the column's flange and the beam: the frame carries its distance from their axes"),
    QT_TRANSLATE_NOOP("Joint", "the joint of the beam to the column carries the brace's force on: it is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the system line meets the column's face: the column carries its distance from the axis"),
    QT_TRANSLATE_NOOP("Joint", "the brace's own buckling is not in this check"),
    QT_TRANSLATE_NOOP("Joint", "the brace's buckling takes half of the lap's eccentricity along its whole length"),
    QT_TRANSLATE_NOOP("Joint", "a round tube is taken as cold formed (curve c); hot finished ones may use curve a"),
    QT_TRANSLATE_NOOP("Joint", "class 4 round tube: shell buckling (EN 1993-1-6) is not checked; the full section is used, which overrates it"),
    QT_TRANSLATE_NOOP("Joint", "class 4: effective area and moduli by EN 1993-1-5 4.4 (the bending strips placed by the plates' middles)"),
    QT_TRANSLATE_NOOP("Joint", "the packs are near enough: the two angles act as one member (6.4.4)"),
    QT_TRANSLATE_NOOP("Joint", "the packs are farther apart than 15 iv = %1 mm: the two angles buckle one by one (6.4.4)"),
    QT_TRANSLATE_NOOP("Joint", "the brace's buckling by Annex BB.1.2: the frame has to hold its ends from turning"),
    QT_TRANSLATE_NOOP("Joint", "one bolt does not hold the angle's end: its eccentricity is taken into the buckling (BB.1.2(2))"),
    QT_TRANSLATE_NOOP("Joint", "a lap: its bending is taken into the buckling, in tension it is left out"),
    QT_TRANSLATE_NOOP("Joint", "the joint of the beam to the column is not in the model"),
    QT_TRANSLATE_NOOP("Joint", "the buckling length out of the bay's plane by DIN 18800-2 Table 15: EN 1993-1-1 gives none for a cross"),
    QT_TRANSLATE_NOOP("Joint", "the interrupted brace governs: the other has to hold it at the crossing"),
    QT_TRANSLATE_NOOP("Joint", "the bolt at the crossing holds the two braces together: it carries none of their force"),
    QT_TRANSLATE_NOOP("Joint", "the gusset's welds hand the brace's level part to the beam: the beam's joint has only the forces given with it, so give it what the frame leads through"),
    QT_TRANSLATE_NOOP("Joint", "the beam's joint to the column does not fit the beam or the column"),
    // Why a joint cannot be modelled.
    QT_TRANSLATE_NOOP("Joint", "the tube is too narrow for the centre plate beside its axis"),
    QT_TRANSLATE_NOOP("Joint", "the brace does not fit its gusset, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the brace is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the tongue plate is not wider than the tube with its welds"),
    QT_TRANSLATE_NOOP("Joint", "the bolts run into the tube's end"),
    QT_TRANSLATE_NOOP("Joint", "the angles do not fit the beam or the column, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the angle is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the anchors run into each other between the flanges"),
    QT_TRANSLATE_NOOP("Joint", "the base does not fit the column, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the base plate reaches past the foundation's edges"),
    QT_TRANSLATE_NOOP("Joint", "the beam is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the beam or the bolt is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the beam's end would run into the support: z is less than e2b"),
    QT_TRANSLATE_NOOP("Joint", "the bolt rows run into each other: %1 mm apart, 2.2 d0 is %2 mm"),
    QT_TRANSLATE_NOOP("Joint", "the bolts are nearer each other than 2.2 d0"),
    QT_TRANSLATE_NOOP("Joint", "the column is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the column or the anchor is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the girder is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the washers sit on the welds: the lines of bolts further apart"),
    QT_TRANSLATE_NOOP("Joint", "the plate does not fit the beam or the column, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the nuts of the bolts through the girder run into the web's bolts: a larger z or gauge"),
    QT_TRANSLATE_NOOP("Joint", "the end plate does not fit the beam, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the fin plate does not fit the beam, or a size is unknown"),
    QT_TRANSLATE_NOOP("Joint", "the foundation is not as deep as the anchors"),
    QT_TRANSLATE_NOOP("Joint", "the inner flange plates run into the root radii or the web plates"),
    QT_TRANSLATE_NOOP("Joint", "the plate is taller than the beam's web between the root radii"),
    QT_TRANSLATE_NOOP("Joint", "the splice does not fit the beam, or a size is unknown"),
};

// What a joint's parts and their features are called; the longer texts before those they contain.
const char* const kNames[] = {
    QT_TRANSLATE_NOOP("Joint", "Fin plate %1 on the web of %2"),
    QT_TRANSLATE_NOOP("Joint", "Header plate %1 on the web of %2"),
    QT_TRANSLATE_NOOP("Joint", "Web angles %1 on the web of %2"),
    QT_TRANSLATE_NOOP("Joint", "End plate %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "End plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Fin plate %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Fin plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Header plate %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Header plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Web angles %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Web angles %1"),
    QT_TRANSLATE_NOOP("Joint", "Splice %1"),
    QT_TRANSLATE_NOOP("Joint", "Column base %1"),
    QT_TRANSLATE_NOOP("Joint", "Frame corner %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Frame corner %1"),
    QT_TRANSLATE_NOOP("Joint", "Ridge joint %1"),
    QT_TRANSLATE_NOOP("Joint", "%1 with haunch"),
    QT_TRANSLATE_NOOP("Joint", "Cut to the plate"),
    QT_TRANSLATE_NOOP("Joint", "Haunch web"),
    QT_TRANSLATE_NOOP("Joint", "Haunch flange"),
    QT_TRANSLATE_NOOP("Joint", "Haunch weld"),
    QT_TRANSLATE_NOOP("Joint", "Haunch stiffener"),
    QT_TRANSLATE_NOOP("Joint", "Cap plate"),
    QT_TRANSLATE_NOOP("Joint", "Column splice %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Column splice %1"),
    QT_TRANSLATE_NOOP("Joint", "Flange pack %1"),
    QT_TRANSLATE_NOOP("Joint", "Web pack %1"),
    QT_TRANSLATE_NOOP("Joint", "Cross bracing %1"),
    QT_TRANSLATE_NOOP("Joint", "Centre plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Pack %1"),
    QT_TRANSLATE_NOOP("Joint", "%1 brace x %2"),
    QT_TRANSLATE_NOOP("Joint", "Brace %1 on %2"),
    QT_TRANSLATE_NOOP("Joint", "Brace %1"),
    QT_TRANSLATE_NOOP("Joint", "Gusset plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Tongue plate %1"),
    QT_TRANSLATE_NOOP("Joint", "%1 brace, mirrored"),
    QT_TRANSLATE_NOOP("Joint", "%1 brace"),
    QT_TRANSLATE_NOOP("Joint", "%1 with end plate"),
    QT_TRANSLATE_NOOP("Joint", "%1 with base plate"),
    QT_TRANSLATE_NOOP("Joint", "%1 column"),
    QT_TRANSLATE_NOOP("Joint", "%1 girder"),
    QT_TRANSLATE_NOOP("Joint", "%1 beam"),
    QT_TRANSLATE_NOOP("Joint", "Hex nut ISO 4032 - %1"),
    QT_TRANSLATE_NOOP("Joint", "Washer ISO 7089 - %1"),
    QT_TRANSLATE_NOOP("Joint", "Hex bolt ISO 4014 - %1"),
    QT_TRANSLATE_NOOP("Joint", "Anchor %1"),
    QT_TRANSLATE_NOOP("Joint", "Outer flange plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Inner flange plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Web plate %1"),
    QT_TRANSLATE_NOOP("Joint", "Angle %1"),
    QT_TRANSLATE_NOOP("Joint", "Grout"),
    QT_TRANSLATE_NOOP("Joint", "Foundation"),
    QT_TRANSLATE_NOOP("Joint", "slots %1 mm wide, in the middle %2 mm"),
    QT_TRANSLATE_NOOP("Joint", "slots %1 mm wide"),
    QT_TRANSLATE_NOOP("Joint", "plates"),
    QT_TRANSLATE_NOOP("Joint", "braces"),
    QT_TRANSLATE_NOOP("Joint", "angles"),
    QT_TRANSLATE_NOOP("Joint", "Nut"),
    QT_TRANSLATE_NOOP("Joint", "Washer"),
    QT_TRANSLATE_NOOP("Joint", "Head"),
    QT_TRANSLATE_NOOP("Joint", "Shank"),
    QT_TRANSLATE_NOOP("Joint", "Flange weld"),
    QT_TRANSLATE_NOOP("Joint", "Web weld"),
    QT_TRANSLATE_NOOP("Joint", "Beam"),
    QT_TRANSLATE_NOOP("Joint", "End plate"),
    QT_TRANSLATE_NOOP("Joint", "Column"),
    QT_TRANSLATE_NOOP("Joint", "Bolt holes"),
    QT_TRANSLATE_NOOP("Joint", "Web plate"),
    QT_TRANSLATE_NOOP("Joint", "Stiffener"),
    QT_TRANSLATE_NOOP("Joint", "Loose plate"),
    QT_TRANSLATE_NOOP("Joint", "Brace"),
    QT_TRANSLATE_NOOP("Joint", "Tube slot"),
    QT_TRANSLATE_NOOP("Joint", "Weld"),
    QT_TRANSLATE_NOOP("Joint", "Flange holes"),
    QT_TRANSLATE_NOOP("Joint", "Web holes"),
    QT_TRANSLATE_NOOP("Joint", "Base plate"),
    QT_TRANSLATE_NOOP("Joint", "Anchor rod"),
    QT_TRANSLATE_NOOP("Joint", "Concrete"),
    QT_TRANSLATE_NOOP("Joint", "Anchor rods"),
    QT_TRANSLATE_NOOP("Joint", "Anchor heads"),
    QT_TRANSLATE_NOOP("Joint", "Angle bar"),
    QT_TRANSLATE_NOOP("Joint", "Girder"),
    QT_TRANSLATE_NOOP("Joint", "Top notch"),
    QT_TRANSLATE_NOOP("Joint", "Bottom notch"),
    QT_TRANSLATE_NOOP("Joint", "Trimmed flanges"),
};

// What stands in the places of %1, %2... when 'text' is 'pattern'.
std::optional<std::vector<std::string>> placesIn(const std::string& pattern, const std::string& text) {
    std::vector<std::string> found;
    std::size_t at = 0, from = 0;
    for (int number = 1;; ++number) {
        const std::size_t mark = pattern.find("%" + std::to_string(number), from);
        const std::string piece = pattern.substr(from, mark == std::string::npos ? std::string::npos : mark - from);
        if (number == 1) {
            if (text.compare(0, piece.size(), piece) != 0) return std::nullopt;
            at = piece.size();
        } else {
            // The last piece ends the text; one between two places is where it is first met.
            const std::size_t next = mark == std::string::npos
                                         ? (text.size() >= at + piece.size() && text.compare(text.size() - piece.size(), piece.size(), piece) == 0
                                                ? text.size() - piece.size() : std::string::npos)
                                         : text.find(piece, at);
            if (next == std::string::npos || next == at) return std::nullopt;
            found.push_back(text.substr(at, next - at));
            at = next + piece.size();
        }
        if (mark == std::string::npos) break;
        from = mark + 2;
    }
    if (at != text.size()) return std::nullopt;
    return found;
}

std::string nameIn(const std::string& name, const Translate& translate) {
    for (const char* text : kNames)
        if (name == text) return translate(text);
    for (const char* text : kNames)
        if (const auto places = placesIn(text, name)) return fill(translate(text), *places);
    return name;
}

}  // namespace

const std::vector<const char*>& jointNoteTexts() {
    static const std::vector<const char*> all(std::begin(kNotes), std::end(kNotes));
    return all;
}

std::string jointNote(const std::string& note, const Translate& translate) {
    if (!translate) return note;
    for (const char* text : kNotes) {
        auto places = placesIn(text, note);
        if (!places) continue;
        for (std::string& each : *places) each = jointNote(each, translate);
        return fill(translate(text), *places);
    }
    return note;
}

void nameJoint(JointModel& model, const Translate& translate) {
    if (!translate) return;
    model.name = nameIn(model.name, translate);
    model.plates = nameIn(model.plates, translate);
    model.bars = nameIn(model.bars, translate);
    for (JointPart& each : model.parts) {
        each.name = nameIn(each.name, translate);
        each.remark = nameIn(each.remark, translate);
        each.part.setName(each.name);
        std::vector<std::pair<FeatureId, std::string>> named;
        for (const Feature& feature : each.part.features()) {
            const std::string name = nameIn(feature.name, translate);
            if (name != feature.name) named.push_back({feature.id, name});
        }
        for (auto& [id, name] : named) each.part.rename(id, std::move(name));
    }
}

std::optional<JointReport> jointReport(const BoltedJoint& j, const Translate& translate) {
    const auto c = checkBolts(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const int n = j.rows * j.columns;
    JointReport out = start(tr, tr("Bolts") + " " + std::to_string(n) + "× " + j.size + " - " + j.boltClass);
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Bolt and class"), "", j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Plate steel"), "", j.grade, "", ""});
    in.lines.push_back({tr("Rows along the force / columns across"), "", std::to_string(j.rows) + " / " + std::to_string(j.columns), "", ""});
    in.lines.push_back({tr("Shear planes"), "", std::to_string(j.shearPlanes), "", ""});
    in.lines.push_back({tr("Thinner plate"), "t", given(j.t), "mm", ""});
    in.lines.push_back({tr("End and edge distance"), "e1 / e2", given(j.e1) + " / " + given(j.e2), "mm", ""});
    if (n > 1) in.lines.push_back({tr("Pitch and gauge"), "p1 / p2", given(j.p1) + " / " + given(j.p2), "mm", ""});
    in.lines.push_back({tr("Shear on the group"), "VEd", given(j.shear), "kN", ""});
    in.lines.push_back({tr("Tension on the group"), "NEd", given(j.tension), "kN", ""});
    ReportSection work{tr("Resistances of one bolt"), {}};
    work.lines.push_back({tr("Hole"), "d0", given(c->d0), "mm", "EN 1090-2"});
    work.lines.push_back({tr("Bolt in shear, all its planes"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Bearing, the first row / the others"), "Fb,Rd", num(c->FbRdEnd) + " / " + num(c->FbRdInner), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Bolt in tension"), "Ft,Rd", num(c->FtRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Punching through the plate"), "Bp,Rd", num(c->BpRd), "kN", "Tab. 3.4"});
    out.sections = {in, factors(tr, false), work};
    out.checks.push_back({tr("The group in shear and bearing"), num(j.shear), num(c->groupShear), "kN", c->useShear, "3.7"});
    out.checks.push_back({tr("One bolt in tension"), num(j.tension / n), num(std::min(c->FtRd, c->BpRd)), "kN", c->useTension, "Tab. 3.4"});
    out.checks.push_back({tr("Shear and tension together"), "", "", "", c->useTogether, "Tab. 3.4"});
    if (c->NnetRd > 0.0)
        out.checks.push_back({tr("The plate, gross and net"), num(j.shear), num(std::min(c->NplRd, c->NnetRd)), "kN", c->usePlate, "EN 1993-1-1 6.2.3"});
    finish(out, tr, translate, c->worst, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const FilletWeld& j, const Translate& translate) {
    const auto c = checkWeld(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    JointReport out = start(tr, tr("Fillet welds") + " " + std::to_string(j.welds) + "× a" + given(j.a) + " - " + given(j.length) + " mm");
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Weaker steel joined"), "", j.grade, "", ""});
    in.lines.push_back({tr("Throat"), "a", given(j.a), "mm", ""});
    in.lines.push_back({tr("Welds and the length of each"), "l", std::to_string(j.welds) + " × " + given(j.length), "mm", ""});
    in.lines.push_back({tr("Force on the welds"), "FEd", given(j.force), "kN", ""});
    in.lines.push_back({tr("The force"), "", j.across ? tr("Across the welds") : tr("Along the welds"), "", ""});
    ReportSection work{tr("Worked out"), {}};
    work.lines.push_back({tr("Effective length of each"), "leff", num(c->effectiveLength, 0), "mm", "4.5.1"});
    work.lines.push_back({tr("Design shear strength"), "fvw,d", num(c->fvwd), "N/mm²", "(4.4)"});
    if (j.across) work.lines.push_back({tr("Stress in the throat"), "σ⊥ = τ⊥", num(c->sigma), "N/mm²", "4.5.3.2"});
    out.sections = {in, factors(tr, false), work};
    out.checks.push_back({tr("The welds"), num(j.force), num(c->FwRd), "kN", c->use, j.across ? "4.5.3.2" : "4.5.3.3"});
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const EndPlateJoint& j, const Translate& translate) {
    const auto c = checkEndPlate(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string beam = nameOf(j.beamKind, j.beamSize), column = nameOf(j.columnKind, j.columnSize);
    const bool withColumn = j.column && !j.ridge, wind = !c->turned.empty();
    JointReport out = start(tr, (j.ridge ? tr("Ridge joint") : j.haunchDepth > 0.0 ? tr("Frame corner") : tr("End plate")) + " " + beam + (withColumn ? " - " + column : std::string()));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Beam's support"), "", withColumn ? column + " - " + j.columnGrade : j.ridge ? tr("the same beam, plate to plate") : tr("rigid"), "", ""});
    in.lines.push_back({tr("Plate thickness / width"), "tp / bp", given(j.tp) + " / " + given(j.bp), "mm", ""});
    in.lines.push_back({tr("Plate steel"), "", j.plateGrade, "", ""});
    in.lines.push_back({tr("Bolt and class"), "", j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Gauge"), "w", given(j.w), "mm", ""});
    if (j.extended) in.lines.push_back({j.ridge ? tr("Row outside the pulled flange: from the flange / to the edge") : tr("Row above the flange: from the flange / to the edge"), "", given(j.x) + " / " + given(j.ex), "mm", ""});
    in.lines.push_back({j.ridge ? tr("Rows at the bottom flange / at the top one") : tr("Rows below the flange / shear rows"), "", std::to_string(j.innerRows) + " / " + std::to_string(j.shearRows), "", ""});
    in.lines.push_back({tr("First row from the flange / pitch"), "", given(j.d1) + " / " + given(j.p), "mm", ""});
    in.lines.push_back({tr("Weld throats, flange / web"), "af / aw", given(j.af) + " / " + given(j.aw), "mm", ""});
    if (withColumn && j.stiffeners) in.lines.push_back({tr("Stiffeners level with the beam's flanges"), "as", given(j.as), "mm", ""});
    if (withColumn && j.webPlate) in.lines.push_back({tr("A web plate"), "", tr("yes"), "", "6.2.6.1(6)"});
    if (withColumn) in.lines.push_back({tr("Beams at the column"), "β", given(j.beta), "", "Tab. 5.4"});
    if (j.haunchDepth > 0.0) {
        in.lines.push_back({tr("Haunch: depth at the plate / length"), "", given(j.haunchDepth) + " / " + given(j.haunchLength), "mm", ""});
        const auto dims = rolledDimensions(j.beamKind, j.beamSize);
        in.lines.push_back({tr("Haunch: flange / web thickness"), "t", given(j.haunchTf > 0.0 ? j.haunchTf : dims->tf) + " / " + given(j.haunchTw > 0.0 ? j.haunchTw : dims->tw), "mm", ""});
        in.lines.push_back({tr("Stiffeners in the beam where the haunch ends"), "", j.tipStiffeners ? tr("yes") : tr("no"), "", ""});
    }
    if (j.slope != 0.0) in.lines.push_back({tr("The beam's slope"), "", given(j.slope), "°", ""});
    if (withColumn && j.columnTop > 0.0) in.lines.push_back({tr("Column's end over the beam's top / plate on it"), "", given(j.columnTop) + " / " + (j.cap > 0.0 ? given(j.cap) : std::string("-")), "mm", ""});
    in.lines.push_back({tr("Moment"), "Mj,Ed", given(j.moment), "kN·m", ""});
    in.lines.push_back({tr("Shear"), "Vj,Ed", given(j.shear), "kN", ""});
    if (j.axial != 0.0) in.lines.push_back({tr("Axial force (+ compression)"), "NEd", given(j.axial), "kN", ""});
    if (wind) in.lines.push_back({tr("Turned by the wind: moment / shear / axial force"), "", given(j.momentUp) + " kN·m / " + given(j.shearUp) + " / " + given(j.axialUp) + " kN", "", ""});
    ReportSection parts{tr("Components"), {}};
    parts.lines.push_back({tr("Beam flange and web in compression"), "Fc,fb,Rd", num(c->FcfbRd), "kN", "6.2.6.7"});
    if (withColumn) {
        parts.lines.push_back({tr("Column web panel in shear"), "Vwp,Rd", num(c->VwpRd), "kN", "6.2.6.1"});
        parts.lines.push_back({tr("Column web in compression"), "Fc,wc,Rd", num(c->FcwcRd), "kN", "6.2.6.2"});
        parts.lines.push_back({tr("its effective width"), "beff,c,wc", num(c->beffCwc, 0), "mm", "(6.10)"});
        parts.lines.push_back({tr("its reduction for shear and buckling"), "ω / ρ", num(c->omegaC, 3) + " / " + num(c->rhoC, 3), "", "Tab. 6.3"});
    }
    if (j.haunchDepth > 0.0) parts.lines.push_back({tr("Depth at the plate / angle of the haunch's flange to the beam's"), "", num(c->depth, 0) + " mm / " + num(c->haunchAngle) + "°", "", ""});
    if (j.axial != 0.0) parts.lines.push_back({tr("Moment about the compression's centre"), "MEd - NEd e", num(c->momentThere), "kN·m", "6.2.7.1"});
    parts.lines.push_back({tr("Factor of the row by the flange"), "α", num(c->alpha, 2), "", "Fig. 6.11"});
    const auto rowsOf = [&](const EndPlateCheck& one, const std::string& title) {
        ReportSection rows{title, {}};
        int number = 1;
        for (const EndPlateRow& row : one.rows) {
            rows.lines.push_back({fill(tr("Row %1"), {std::to_string(number)}) + " - " + limitName(row, tr), "h, Ft,Rd, Ft,Ed",
                                  num(row.h, 0) + " mm; " + num(row.alone) + "; " + num(row.Ft), "kN", "6.2.7.2"});
            ++number;
        }
        return rows;
    };
    const ReportSection rows = rowsOf(*c, tr("Bolt rows: lever arm, resistance alone, force carried"));
    ReportSection stiff{tr("Stiffness and class"), {}};
    stiff.lines.push_back({tr("Initial stiffness"), "Sj,ini", num(c->SjIni, 0), "kN·m/rad", "6.3.1"});
    stiff.lines.push_back({tr("Stiffness at the moment"), "Sj", num(c->Sj, 0), "kN·m/rad", "6.3.1"});
    if (!c->stiffnessClass.empty()) {
        stiff.lines.push_back({tr("Rigid over / pinned under"), "", num(c->rigidLimit, 0) + " / " + num(c->pinnedLimit, 0), "kN·m/rad", "5.2.2.5"});
        stiff.lines.push_back({tr("By stiffness"), "", className(c->stiffnessClass, tr), "", "5.2.2"});
    }
    stiff.lines.push_back({tr("Full strength from"), "Mpl,Rd", num(c->MplRd), "kN·m", "5.2.3.3"});
    stiff.lines.push_back({tr("By strength"), "", className(c->strengthClass, tr), "", "5.2.3"});
    out.sections = {in, factors(tr, false), parts, rows, stiff};
    if (wind) {
        const EndPlateCheck& up = c->turned.front();
        ReportSection turned = rowsOf(up, tr("Bolt rows under the moment turned by the wind"));
        turned.lines.push_back({tr("Beam flange and web in compression"), "Fc,fb,Rd", num(up.FcfbRd), "kN", "6.2.6.7"});
        if (withColumn) turned.lines.push_back({tr("Column web in compression"), "Fc,wc,Rd", num(up.FcwcRd), "kN", "6.2.6.2"});
        out.sections.push_back(std::move(turned));
    }
    const auto checksOf = [&](const EndPlateCheck& one, double shear, double axial, const std::string& of) {
        const auto named = [&](const std::string& name) { return of + name; };
        out.checks.push_back({named(tr("Moment")), num(one.momentThere), num(one.MjRd), "kN·m", one.useMoment, "6.2.7.2"});
        if (j.haunchDepth > 0.0 || axial != 0.0)
            out.checks.push_back({named(one.pullsTop ? tr("Compression at the bottom flange") : tr("Compression at the top flange")), num(one.FcEd), num(one.useCompression > 0.0 ? one.FcEd / one.useCompression : 0.0), "kN", one.useCompression, "6.2.6.2, 6.2.6.7"});
        if (j.haunchDepth > 0.0) {
            out.checks.push_back({named(tr("Beam's web where the haunch ends")), num(one.tipForce), num(one.tipRd), "kN", one.useTip, "6.2.6.7(2)"});
            out.checks.push_back({named(tr("Haunch welds to the beam")), num(one.haunchWeldForce), num(one.haunchWeldRd), "kN", one.useHaunchWeld, "4.5.3.3"});
        }
        out.checks.push_back({named(tr("Shear")), num(std::fabs(shear)), num(one.VRd), "kN", one.useShear, "Tab. 3.4"});
        const auto& w = one.welds;
        if (w.flangeRd > 0.0) out.checks.push_back({named(tr("Flange welds")), num(w.flangeEd), num(w.flangeRd), "kN", w.flangeEd / w.flangeRd, "4.5.3.2"});
        if (w.webStress > 0.0) out.checks.push_back({named(tr("Web welds")), num(w.webStress), num(w.fuw), "N/mm²", w.webStress / w.fuw, "4.5.3.2"});
        if (w.stiffenerRd > 0.0)
            out.checks.push_back({named(tr("Stiffener welds")), num(w.stiffenerForce), num(w.stiffenerRd), "kN", w.stiffenerForce / w.stiffenerRd, "4.5.3.3"});
    };
    checksOf(*c, j.shear, j.axial, "");
    if (wind) checksOf(c->turned.front(), j.shearUp, j.axialUp, tr("Wind") + ": ");
    finish(out, tr, translate, c->worst, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const FinPlateJoint& j, const Translate& translate) {
    const auto c = checkFinPlate(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string beam = nameOf(j.beamKind, j.beamSize);
    JointReport out = start(tr, tr("Fin plate") + " " + beam + (c->girder ? " - " + nameOf(j.girder.kind, j.girder.size) : j.column ? " - " + nameOf(j.columnKind, j.columnSize) : std::string()));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Beam's support"), "", c->girder ? nameOf(j.girder.kind, j.girder.size) + " - " + j.girder.grade + (j.girder.upright ? ", " + tr("its web") : std::string()) : j.column ? nameOf(j.columnKind, j.columnSize) + " - " + j.columnGrade : tr("not known"), "", ""});
    in.lines.push_back({tr("Bolts in the line"), "", std::to_string(j.bolts) + "× " + j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Plate thickness"), "tp", given(j.tp), "mm", ""});
    in.lines.push_back({tr("Plate steel"), "", j.plateGrade, "", ""});
    in.lines.push_back({tr("Bolt pitch"), "p1", given(j.p1), "mm", ""});
    in.lines.push_back({tr("End and edge distance"), "e1 / e2", given(j.e1) + " / " + given(j.e2), "mm", ""});
    in.lines.push_back({tr("Welds to the bolts / beam end from the bolts"), "z / e2b", given(j.z) + " / " + given(j.e2b), "mm", ""});
    in.lines.push_back({tr("Throat"), "a", given(j.a), "mm", ""});
    in.lines.push_back({tr("Shear"), "VEd", given(j.shear), "kN", ""});
    in.lines.push_back({tr("Force along the beam (+ pull)"), "NEd", given(j.axial), "kN", ""});
    ReportSection work{tr("Worked out"), {}};
    if (c->girder) girderLines(in, work, j.girder, *c->girder, tr);
    work.lines.push_back({tr("Bolt in shear, all its planes"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("The joint in shear"), "VRd", num(c->VRd), "kN", ""});
    alongLines(work, c->along, tr);
    out.sections = {in, factors(tr, false), work};
    const double V = std::fabs(j.shear);
    const auto check = [&](const std::string& name, double resistance, const char* clause) {
        if (resistance > 0.0) out.checks.push_back({name, num(V), num(resistance), "kN", V / resistance, clause});
    };
    check(tr("bolts in shear"), c->boltGroup, "Tab. 3.4");
    check(tr("bearing on the plate"), c->plateBearing, "Tab. 3.4");
    check(tr("bearing on the web"), c->webBearing, "Tab. 3.4");
    check(tr("the plate in shear"), c->plateShear, "EN 1993-1-1 6.2.6");
    check(tr("block tearing of the plate"), c->blockTearing, "3.10.2");
    check(tr("the plate in bending"), c->plateBending, "EN 1993-1-1 6.2.5");
    check(tr("the web in shear"), c->webShear, "EN 1993-1-1 6.2.6");
    check(tr("the welds"), c->welds, "4.5.3");
    if (c->girder) girderChecks(out, *c->girder, V, tr);
    alongChecks(out, c->along, j.axial, tr);
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const HeaderPlateJoint& j, const Translate& translate) {
    const auto c = checkHeaderPlate(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string beam = nameOf(j.beamKind, j.beamSize), column = nameOf(j.columnKind, j.columnSize);
    JointReport out = start(tr, tr("Header plate") + " " + beam + (c->girder ? " - " + nameOf(j.girder.kind, j.girder.size) : j.column ? " - " + column : std::string()));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Beam's support"), "", c->girder ? nameOf(j.girder.kind, j.girder.size) + " - " + j.girder.grade + (j.girder.upright ? ", " + tr("its web") : std::string()) : j.column ? column + " - " + j.columnGrade : tr("not known"), "", ""});
    in.lines.push_back({tr("Plate: width / height / thickness"), "", given(c->width) + " / " + given(c->height) + " / " + given(j.tp) + " mm - " + j.plateGrade, "", ""});
    in.lines.push_back({tr("Bolts on the support"), "", std::to_string(2 * j.bolts) + "× " + j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Bolt pitch"), "p1", given(j.p1), "mm", ""});
    in.lines.push_back({tr("Between the two lines of bolts"), "w", given(j.w), "mm", ""});
    in.lines.push_back({tr("End distance / side edge"), "e1 / e2", given(j.e1) + " / " + given(j.e2), "mm", ""});
    in.lines.push_back({tr("Throat of the two welds to the web"), "a", given(j.a), "mm", ""});
    in.lines.push_back({tr("Shear"), "VEd", given(j.shear), "kN", ""});
    in.lines.push_back({tr("Force along the beam (+ pull)"), "NEd", given(j.axial), "kN", ""});
    ReportSection work{tr("Worked out"), {}};
    if (c->girder) girderLines(in, work, j.girder, *c->girder, tr);
    work.lines.push_back({tr("Bolt in shear, one plane"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Of it for the shear, beside the pull of the plate's bending"), "", num(0.8), "", "SCI P358"});
    work.lines.push_back({tr("The joint in shear"), "VRd", num(c->VRd), "kN", ""});
    alongLines(work, c->along, tr);
    out.sections = {in, factors(tr, false), work};
    const double V = std::fabs(j.shear);
    const auto check = [&](const std::string& name, double resistance, const char* clause) {
        if (resistance > 0.0) out.checks.push_back({name, num(V), num(resistance), "kN", V / resistance, clause});
    };
    check(tr("the support's bolts in shear"), c->supportBolts, "Tab. 3.4");
    check(tr("bearing on the plate"), c->plateBearing, "Tab. 3.4");
    check(tr("bearing on the column's flange"), c->columnBearing, "Tab. 3.4");
    check(tr("the plate in shear"), c->plateShear, "EN 1993-1-1 6.2.6");
    check(tr("block tearing of the plate"), c->blockTearing, "3.10.2");
    check(tr("the plate in bending"), c->plateBending, "EN 1993-1-1 6.2.5");
    check(tr("the web in shear"), c->webShear, "EN 1993-1-1 6.2.6");
    check(tr("the welds"), c->welds, "4.5.3");
    if (c->girder) girderChecks(out, *c->girder, V, tr);
    alongChecks(out, c->along, j.axial, tr);
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const CleatJoint& j, const Translate& translate) {
    const auto c = checkCleats(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string beam = nameOf(j.beamKind, j.beamSize), column = nameOf(j.columnKind, j.columnSize);
    JointReport out = start(tr, tr("Web angles") + " " + beam + (c->girder ? " - " + nameOf(j.girder.kind, j.girder.size) : j.column ? " - " + column : std::string()));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Beam's support"), "", c->girder ? nameOf(j.girder.kind, j.girder.size) + " - " + j.girder.grade + (j.girder.upright ? ", " + tr("its web") : std::string()) : j.column ? column + " - " + j.columnGrade : tr("not known"), "", ""});
    in.lines.push_back({tr("Angles"), "", "2× " + nameOf(j.angleKind, j.angleSize) + " - " + j.angleGrade, "", ""});
    in.lines.push_back({tr("Length of the angles"), "", given(c->length), "mm", ""});
    if (j.angleKind == ToolboxKind::UnequalAngle) in.lines.push_back({tr("The longer leg"), "", j.longOnBeam ? tr("on the beam's web") : tr("on the support"), "", ""});
    in.lines.push_back({tr("Bolts on the web"), "", std::to_string(j.bolts) + "× " + j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Bolts on the support"), "", std::to_string(2 * j.bolts) + "× " + j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Bolt pitch"), "p1", given(j.p1), "mm", ""});
    in.lines.push_back({tr("End distance"), "e1", given(j.e1), "mm", ""});
    in.lines.push_back({tr("Support to the web's bolts / web to the support's bolts"), "z / g", given(j.z) + " / " + given(j.g), "mm", ""});
    in.lines.push_back({tr("Gap at the beam's end"), "", given(j.gap), "mm", ""});
    in.lines.push_back({tr("Shear"), "VEd", given(j.shear), "kN", ""});
    in.lines.push_back({tr("Force along the beam (+ pull)"), "NEd", given(j.axial), "kN", ""});
    ReportSection work{tr("Worked out"), {}};
    if (c->girder) girderLines(in, work, j.girder, *c->girder, tr);
    work.lines.push_back({tr("Bolt in shear, one plane"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Moment on the web's bolts"), "VEd z", num(std::fabs(j.shear) * j.z / 1000.0), "kN·m", ""});
    work.lines.push_back({tr("Moment on the bolts of one angle to the support"), "VEd g / 2", num(std::fabs(j.shear) * j.g / 2000.0), "kN·m", ""});
    work.lines.push_back({tr("The joint in shear"), "VRd", num(c->VRd), "kN", ""});
    alongLines(work, c->along, tr);
    out.sections = {in, factors(tr, false), work};
    const double V = std::fabs(j.shear);
    const auto check = [&](const std::string& name, double resistance, const char* clause) {
        if (resistance > 0.0) out.checks.push_back({name, num(V), num(resistance), "kN", V / resistance, clause});
    };
    check(tr("the web's bolts in shear"), c->webBolts, "Tab. 3.4");
    check(tr("the support's bolts in shear"), c->supportBolts, "Tab. 3.4");
    check(tr("bearing on the web"), c->webBearing, "Tab. 3.4");
    check(tr("bearing on the angles at the web"), c->angleBearingWeb, "Tab. 3.4");
    check(tr("bearing on the angles at the support"), c->angleBearingSupport, "Tab. 3.4");
    check(tr("bearing on the column's flange"), c->columnBearing, "Tab. 3.4");
    check(tr("the angles in shear"), c->angleShear, "EN 1993-1-1 6.2.6");
    check(tr("block tearing of the angles"), c->blockTearing, "3.10.2");
    check(tr("the angles in bending"), c->angleBending, "EN 1993-1-1 6.2.5");
    check(tr("the web in shear"), c->webShear, "EN 1993-1-1 6.2.6");
    if (c->girder) girderChecks(out, *c->girder, V, tr);
    alongChecks(out, c->along, j.axial, tr);
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const BraceJoint& given1, const Translate& translate) {
    const BraceJoint j = braceInBay(given1);
    const auto c = checkBrace(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const BraceGeometry& at = c->at;
    const bool tube = at.tube, corner = j.support == BraceSupport::Corner, both = !tube && j.two;
    const std::string brace = nameOf(j.braceKind, j.braceSize), column = nameOf(j.columnKind, j.columnSize), beam = nameOf(j.beamKind, j.beamSize);
    JointReport out = start(tr, (j.cross ? tr("Cross bracing") : tr("Brace joint")) + " " + brace + (j.support == BraceSupport::Unknown ? std::string() : " - " + column));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Bracing member"), "", (both ? "2× " : "") + brace + " - " + j.braceGrade, "", ""});
    if (j.cross) in.lines.push_back({tr("Bay between the columns / between the beams"), "B / H", given(j.bay) + " / " + given(j.storey), "mm", ""});
    in.lines.push_back({tr("Its angle from the level"), "α", given(j.angle), "°", ""});
    in.lines.push_back({tr("Column"), "", j.support == BraceSupport::Unknown ? tr("not known") : column + " - " + j.columnGrade, "", ""});
    if (corner) in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Gusset plate"), "tg", given(j.tg) + " mm - " + j.gussetGrade, "", ""});
    in.lines.push_back({tr("Bolts"), "", std::to_string(j.rows * j.columns) + "× " + j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Rows / columns"), "", std::to_string(j.rows) + " / " + std::to_string(j.columns), "", ""});
    in.lines.push_back({tr("Bolt pitch"), j.columns > 1 ? "p1 / p2" : "p1", given(j.p1) + (j.columns > 1 ? " / " + given(j.p2) : std::string()), "mm", ""});
    in.lines.push_back({tr("End distance / the gusset's side edge"), "e1 / e2", given(j.e1) + " / " + given(j.e2), "mm", ""});
    if (!tube) in.lines.push_back({tr("Gauge from the angle's heel"), "g", given(at.g), "mm", ""});
    if (!tube && j.braceKind == ToolboxKind::UnequalAngle)
        in.lines.push_back({tr("The longer leg"), "", j.longOnGusset ? tr("on the gusset") : tr("away from the gusset"), "", ""});
    if (tube) {
        in.lines.push_back({tr("Tongue plate: thickness / width"), "tt / bt", given(j.tt) + " / " + given(at.tongueWidth), "mm", ""});
        in.lines.push_back({tr("Its four welds: throat / length"), "a / l", given(j.at) + " / " + given(at.slot), "mm", ""});
    }
    if (j.length > 0.0) {
        in.lines.push_back({tr("Brace's length between the nodes / its factor"), "L / k", (j.cross ? num(j.length) : given(j.length)) + " mm / " + given(j.lengthFactor), "", ""});
        if (both) in.lines.push_back({tr("Packs between the two angles"), "", std::to_string(j.packs), "", ""});
    }
    in.lines.push_back({tr("Weld throat of the gusset"), "a", given(j.a), "mm", ""});
    in.lines.push_back({tr("Axial force (+ tension)"), "NEd", given(j.force), "kN", ""});
    if (j.cross) in.lines.push_back({tr("Force in the other brace (+ tension)"), "ZEd", given(j.otherForce), "kN", ""});
    ReportSection work{tr("Worked out"), {}};
    work.lines.push_back({tr("Bolt in shear, all its planes"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Gusset's edge on the column"), "Lc", num(at.onColumn), "mm", ""});
    if (corner) work.lines.push_back({tr("Gusset's edge on the beam"), "Lb", num(at.onBeam), "mm", ""});
    work.lines.push_back({tr("Width the force spreads to (30°)"), "bw", num(at.whitmore), "mm", ""});
    work.lines.push_back({tr("Gusset's free length behind it"), "L", num(at.strut), "mm", ""});
    work.lines.push_back({tr("Gusset: slenderness / reduction"), "λ / χ", num(c->slenderness, 2) + " / " + num(c->chi, 2), "", "EN 1993-1-1 6.3.1"});
    if (tube) work.lines.push_back({tr("Shear lag at the slot"), "U", num(c->lag, 2), "", "AISC 360 D3.1"});
    if (j.cross) work.lines.push_back({tr("Buckling length in the plane / out of it"), "Lcr", num(c->lengthIn, 0) + " / " + num(c->lengthOut, 0), "mm", "DIN 18800-2 Tab. 15"});
    if (j.length > 0.0) work.lines.push_back({tr("Brace: slenderness / reduction"), "λ / χ", num(c->memberSlenderness, 2) + " / " + num(c->memberChi, 2), "", c->memberClause});
    if (j.finPlate) {
        const FinPlateJoint& f = *j.finPlate;
        in.lines.push_back({tr("Beam to the column"), "", tr("Fin plate") + " " + given(f.tp) + " mm - " + f.plateGrade, "", ""});
        in.lines.push_back({tr("Its bolts / pitch / end distance"), "", std::to_string(f.bolts) + "× " + f.size + " - " + f.boltClass + " / " + given(f.p1) + " / " + given(f.e1), "mm", ""});
    }
    if (j.cleats) {
        const CleatJoint& a = *j.cleats;
        in.lines.push_back({tr("Beam to the column"), "", "2× " + nameOf(a.angleKind, a.angleSize) + " - " + a.angleGrade, "", ""});
        in.lines.push_back({tr("Its bolts / pitch / end distance"), "", std::to_string(3 * a.bolts) + "× " + a.size + " - " + a.boltClass + " / " + given(a.p1) + " / " + given(a.e1), "mm", ""});
    }
    if (j.headerPlate) {
        const HeaderPlateJoint& p = *j.headerPlate;
        in.lines.push_back({tr("Beam to the column"), "", tr("Header plate") + " " + given(p.tp) + " mm - " + p.plateGrade, "", ""});
        in.lines.push_back({tr("Its bolts / pitch / end distance"), "", std::to_string(2 * p.bolts) + "× " + p.size + " - " + p.boltClass + " / " + given(p.p1) + " / " + given(p.e1), "mm", ""});
    }
    if (j.beamHeld()) {
        in.lines.push_back({tr("Shear of the beam at the column"), "VEd", given(c->beamShear), "kN", ""});
        in.lines.push_back({tr("Force along the beam (+ pull)"), "NEd", given(c->beamAxial), "kN", ""});
        if (c->beamJoint > 0.0) work.lines.push_back({tr("The beam's joint is governed by"), "", tr(c->governsBeam.c_str()), "", ""});
    }
    if (corner) work.lines.push_back({tr("Force along the column / along the beam"), "V / H",
        num(std::fabs(j.force) * std::sin(j.angle * 0.017453292519943295)) + " / " + num(std::fabs(j.force) * std::cos(j.angle * 0.017453292519943295)), "kN", ""});
    work.lines.push_back({tr("The joint in tension / in compression"), "NRd", num(c->tension) + " / " + num(c->compression), "kN", ""});
    out.sections = {in, factors(tr, false), work};
    const double N = std::fabs(j.force);
    const auto check = [&](const std::string& name, double resistance, const char* clause) {
        if (resistance > 0.0) out.checks.push_back({name, num(N), num(resistance), "kN", N / resistance, clause});
    };
    check(tr("bolts in shear"), c->bolts, "Tab. 3.4");
    check(tr("bearing on the gusset"), c->gussetBearing, "Tab. 3.4, 3.7");
    check(tube ? tr("bearing on the tongue plate") : tr("bearing on the angle"), c->braceBearing, "Tab. 3.4, 3.7");
    check(tr("the brace, gross"), c->braceGross, "EN 1993-1-1 6.2.3");
    if (j.force >= 0.0) {
        check(tube ? tr("the tube at its slot") : tr("the angle, net"), c->braceNet, tube ? "EN 1993-1-1 6.2.3" : "3.10.3");
        check(tube ? tr("block tearing of the tongue plate") : tr("block tearing of the angle"), c->braceBlock, "3.10.2");
        check(tr("the tongue plate, gross and net"), c->tongueSection, "EN 1993-1-1 6.2.3");
        check(tr("the gusset, gross and net"), c->gussetSection, "EN 1993-1-1 6.2.3");
        check(tr("block tearing of the gusset"), c->gussetBlock, "3.10.2");
        check(tr("the brace at the crossing"), c->crossing, "EN 1993-1-1 6.2.3");
        check(tr("the centre plate, gross and net"), c->centrePlate, "EN 1993-1-1 6.2.3");
    } else {
        check(tr("the brace in buckling"), c->member, c->memberClause.c_str());
        check(tr("the gusset in buckling"), c->gussetBuckling, "EN 1993-1-1 6.3");
        check(tr("the brace at the crossing"), c->crossingPushed, "EN 1993-1-1 6.2.4");
        check(tr("the centre plate in buckling"), c->centreBuckling, "EN 1993-1-1 6.3");
        check(tr("the tongue plate in buckling"), c->tongueBuckling, "EN 1993-1-1 6.3");
    }
    check(tr("the welds of the tongue plate"), c->tongueWelds, "4.5.3.3");
    check(tr("the tube's walls along the welds"), c->tubeWalls, "EN 1993-1-1 6.2.6");
    check(corner ? tr("the gusset's welds to the column") : tr("the gusset's welds"), c->columnWelds, corner ? "4.5.3.3" : "4.5.3.2");
    check(tr("the gusset's welds to the beam"), c->beamWelds, "4.5.3.3");
    check(tr("the gusset along its welds"), c->gussetEdge, "EN 1993-1-1 6.2.1");
    if (j.beamHeld())
        if (c->beamAxial == 0.0)
            out.checks.push_back({tr("the beam's joint to the column"), num(c->beamShear), num(c->beamJoint), "kN", c->beamJointUse, "3.4 - 3.10"});
        else
            out.checks.push_back({tr("the beam's joint to the column") + ", V + N", "", "", "", c->beamJointUse, "3.4 - 3.10"});
    check(tr("the column's web behind the gusset"), c->columnWeb, j.force < 0.0 ? "6.2.6.2" : "6.2.6.3");
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const BeamSplice& j, const Translate& translate) {
    const auto c = checkBeamSplice(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string beam = nameOf(j.beamKind, j.beamSize);
    JointReport out = start(tr, tr("Beam splice") + " " + beam);
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Beam"), "", beam + " - " + j.beamGrade, "", ""});
    in.lines.push_back({tr("Plate steel"), "", j.plateGrade, "", ""});
    in.lines.push_back({tr("Bolt and class"), "", j.size + " - " + j.boltClass, "", ""});
    in.lines.push_back({tr("Flange: rows of two each side / gauge"), "", std::to_string(j.flangeRows) + " / " + given(j.wf), "mm", ""});
    in.lines.push_back({tr("Flange: pitch / end distance"), "p1 / e1", given(j.fp1) + " / " + given(j.fe1), "mm", ""});
    in.lines.push_back({tr("Outer plate / inner plates"), "t", given(j.tfo) + " / " + (j.innerPlates ? given(j.tfi) : std::string("-")), "mm", ""});
    in.lines.push_back({tr("Web: rows / columns each side"), "", std::to_string(j.webRows) + " / " + std::to_string(j.webColumns), "", ""});
    in.lines.push_back({tr("Web: pitch up / along"), "", given(j.wp1) + " / " + given(j.wp2), "mm", ""});
    in.lines.push_back({tr("Web plates: thickness / height"), "t / h", given(j.twp) + " / " + given(c->webPlateHeight), "mm", ""});
    in.lines.push_back({tr("Moment"), "MEd", given(j.moment), "kN·m", ""});
    in.lines.push_back({tr("Shear"), "VEd", given(j.shear), "kN", ""});
    in.lines.push_back({tr("Axial force (+ tension)"), "NEd", given(j.axial), "kN", ""});
    ReportSection work{tr("Worked out"), {}};
    work.lines.push_back({tr("Moment to the flanges / to the web"), "Mf / Mw", num(c->Mf) + " / " + num(c->Mw), "kN·m", "6.2.7.1"});
    work.lines.push_back({tr("Flange force"), "Ff", num(c->Ff), "kN", ""});
    work.lines.push_back({tr("Bolt in shear, all its planes"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    work.lines.push_back({tr("Web: axial force / shear"), "Nw / Vw", num(c->Nw) + " / " + num(c->Vw), "kN", ""});
    work.lines.push_back({tr("Eccentricity of the web's bolts"), "e", num(c->ecc, 0), "mm", ""});
    out.sections = {in, factors(tr, false), work};
    const auto check = [&](const std::string& name, double acting, double resistance, const char* unit, const char* clause) {
        if (resistance > 0.0) out.checks.push_back({name, num(acting), num(resistance), unit, acting / resistance, clause});
    };
    check(tr("Flange bolts of one side"), c->Ff, c->flangeBolts, "kN", "3.7");
    check(tr("Flange plates, gross and net"), c->Ff, c->flangePlates, "kN", "EN 1993-1-1 6.2.3");
    check(tr("Beam flange with its holes"), c->Ff, c->flangeNet, "kN", "EN 1993-1-1 6.2.3");
    check(tr("The worst web bolt"), c->webBoltForce, c->webBoltRd, "kN", "Tab. 3.4");
    check(tr("Web plates, bending with shear"), c->webPlateStress, c->webPlateLimit, "N/mm²", "EN 1993-1-1 6.2.1");
    check(tr("Web plates in shear"), std::fabs(c->Vw), c->webPlateShear, "kN", "EN 1993-1-1 6.2.6");
    finish(out, tr, translate, c->worst, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const ColumnBase& j, const Translate& translate) {
    const auto c = checkColumnBase(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string column = nameOf(j.columnKind, j.columnSize);
    JointReport out = start(tr, tr("Column base") + " " + column);
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Column"), "", column + " - " + j.columnGrade, "", ""});
    in.lines.push_back({tr("Base plate along the web / across / thickness"), "", given(j.lp) + " / " + given(j.bp) + " / " + given(j.tp), "mm", ""});
    in.lines.push_back({tr("Plate steel"), "", j.plateGrade, "", ""});
    in.lines.push_back({tr("Concrete"), "α", j.concrete + "; " + given(j.alpha), "", "EN 1992-1-1 6.7"});
    in.lines.push_back({tr("Grout"), "", given(j.grout), "mm", ""});
    in.lines.push_back({tr("Anchors"), "", "4× " + j.anchor + " - " + j.anchorClass, "", ""});
    in.lines.push_back({tr("From the flange's face / gauge across"), "ea / wa", given(j.ea) + " / " + given(j.wa), "mm", ""});
    in.lines.push_back({tr("Embedment"), "hef", given(j.hef), "mm", ""});
    in.lines.push_back({tr("Concrete at the anchors"), "", j.cracked ? tr("cracked") : tr("uncracked"), "", ""});
    const auto edge = [&](double value) { return value > 0.0 ? given(value) : tr("far"); };
    in.lines.push_back({tr("Foundation's edges along / across / depth"), "", edge(j.cx) + " / " + edge(j.cy) + " / " + (j.foundation > 0.0 ? given(j.foundation) : tr("deep")), "mm", ""});
    in.lines.push_back({tr("Weld throats, flange / web"), "af / aw", given(j.af) + " / " + given(j.aw), "mm", ""});
    in.lines.push_back({tr("Axial force (+ compression)"), "NEd", given(j.axial), "kN", ""});
    in.lines.push_back({tr("Moment"), "My,Ed", given(j.moment), "kN·m", ""});
    if (j.momentZ != 0.0) in.lines.push_back({tr("Moment about the weak axis"), "Mz,Ed", given(j.momentZ), "kN·m", ""});
    in.lines.push_back({tr("Shear"), "VEd", given(j.shear), "kN", ""});
    ReportSection work{tr("Components"), {}};
    work.lines.push_back({tr("Bearing strength of the joint"), "fjd", num(c->fjd, 2), "N/mm²", "6.2.5(7)"});
    work.lines.push_back({tr("Spread under the plate"), "c", num(c->c), "mm", "(6.5)"});
    work.lines.push_back({tr("Under a flange"), "beff × leff", num(c->beff, 0) + " × " + num(c->leff, 0), "mm", "6.2.5"});
    work.lines.push_back({tr("Compression side"), "FC,Rd", num(c->FcRd), "kN", "6.2.8.3"});
    work.lines.push_back({tr("In compression alone"), "Nj,Rd", num(c->NjRd), "kN", "6.2.8.2"});
    work.lines.push_back({tr("Anchors' side"), "FT,Rd", num(c->FtRd), "kN", "6.2.6.11"});
    work.lines.push_back({tr("its distance and effective length"), "m / leff", num(c->m) + " / " + num(c->leffT, 0), "mm", "Tab. 6.6"});
    work.lines.push_back({tr("Anchor's free length and limit") + " (" + (c->prying ? tr("prying") : tr("no prying")) + ")", "Lb / Lb*", num(c->Lb, 0) + " / " + num(c->LbStar, 0), "mm", "Tab. 6.2"});
    work.lines.push_back({tr("State"), "", stateName(c->state, tr), "", "6.2.8.3"});
    work.lines.push_back({tr("Moment resistance at this axial force"), "Mj,Rd,y", num(c->MjRd), "kN·m", "Tab. 6.7"});
    if (j.momentZ != 0.0) work.lines.push_back({tr("Weak axis"), "Mj,Rd,z", num(c->MjRdZ), "kN·m", "Tab. 6.7"});
    work.lines.push_back({tr("Initial stiffness"), "Sj,ini", num(c->SjIni, 0), "kN·m/rad", "6.3.4"});
    if (!c->stiffnessClass.empty()) work.lines.push_back({tr("By stiffness"), "", className(c->stiffnessClass, tr), "", "5.2.2.5"});
    out.sections = {in, factors(tr, true), work};

    // A side that is not pulled, or not pushed, has no force to show.
    const auto force = [&](double value) { return value > 0.0 ? num(value) : std::string("0"); };
    const bool alone = j.moment == 0.0 && j.axial > 0.0;
    out.checks.push_back({tr("Anchors' side in tension"), force(c->Ft), num(c->FtRd), "kN", c->useTension, "6.2.8.3"});
    out.checks.push_back({tr("Compression side"), alone ? num(j.axial) : force(c->Fc), num(alone ? c->NjRd : c->FcRd), "kN", c->useCompression, "6.2.8"});
    out.checks.push_back({tr("Shear, friction and anchors"), num(std::fabs(j.shear)), num(c->VRd), "kN", c->useShear, "6.2.2"});
    out.checks.push_back({tr("Flange welds"), force(c->Ft), num(c->weldRd), "kN", c->useWeld, "4.5.3.2"});
    if (c->useBiaxial > 0.0) out.checks.push_back({tr("Both moments together"), "", "", "", c->useBiaxial, "6.2.8"});
    const auto& a = c->anchorage;
    const auto anchor = [&](const std::string& name, double acting, double resistance, double use, const char* clause) {
        if (resistance > 0.0 && use > 0.0) out.checks.push_back({name, num(acting), num(resistance), "kN", use, clause});
    };
    anchor(tr("anchor steel in tension"), a.NEd1, a.NRds, a.betaNs, "EN 1992-4 7.2.1.3");
    anchor(tr("pull-out"), a.NEd1, a.NRdp, a.betaNp, "EN 1992-4 7.2.1.5");
    anchor(tr("concrete cone"), a.NEdg, a.NRdc, a.betaNc, "EN 1992-4 7.2.1.4");
    anchor(tr("anchor steel in shear"), a.VEd1, a.VRds, a.betaVs, "EN 1992-4 7.2.2.3");
    anchor(tr("pry-out"), a.VEdg, a.VRdcp, a.betaVcp, "EN 1992-4 7.2.2.4");
    anchor(tr("concrete edge"), a.VEdg, a.VRdc, a.betaVc, "EN 1992-4 7.2.2.5");
    if (a.NEdg > 0.0 && a.VEdg > 0.0) {
        out.checks.push_back({tr("steel, tension and shear"), "", "", "", a.steel, "EN 1992-4 7.2.3"});
        out.checks.push_back({tr("concrete, tension and shear"), "", "", "", a.concrete, "EN 1992-4 7.2.3"});
    }
    finish(out, tr, translate, c->worst, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const ColumnSplice& j, const Translate& translate) {
    const auto c = checkColumnSplice(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string upper = nameOf(j.upperKind, j.upperSize), lower = nameOf(j.lowerKind, j.lowerSize);
    JointReport out = start(tr, tr("Column splice") + " " + upper + (upper == lower ? "" : " / " + lower));
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Upper column / lower column"), "", upper + " / " + lower + " - " + j.grade, "", ""});
    in.lines.push_back({tr("Plate steel"), "", j.plateGrade, "", ""});
    in.lines.push_back({tr("Bolt and class"), "", j.size + " - " + j.boltClass, "", ""});
    if (j.endPlates) {
        in.lines.push_back({tr("End plates: length / width / thickness"), "lp / bp / tp", given(j.lp) + " / " + given(j.bp) + " / " + given(j.tp), "mm", ""});
        in.lines.push_back({j.outside ? tr("Four bolts outside the flanges, off them / gauge") : tr("Four bolts between the flanges, off them / gauge"), "", given(j.ea) + " / " + given(j.w), "mm", ""});
        in.lines.push_back({tr("Weld throats, flange / web"), "a", given(j.af) + " / " + given(j.aw), "mm", ""});
    } else {
        in.lines.push_back({tr("The columns' ends"), "", j.contact ? tr("machined for contact") : tr("a gap of") + " " + given(j.gap) + " mm", "", "6.2.7.1"});
        in.lines.push_back({tr("Flange: rows of two each side / gauge"), "", std::to_string(j.flangeRows) + " / " + given(j.wf), "mm", ""});
        in.lines.push_back({tr("Flange: pitch / end distance"), "p1 / e1", given(j.fp1) + " / " + given(j.fe1), "mm", ""});
        in.lines.push_back({tr("Outer plate / inner plates"), "t", given(j.tfo) + " / " + (j.innerPlates ? given(j.tfi) : std::string("-")), "mm", ""});
        in.lines.push_back({tr("Web: rows along the column / lines each side"), "", std::to_string(j.webRows) + " / " + std::to_string(j.webLines), "", ""});
        in.lines.push_back({tr("Web: pitch along / across"), "", given(j.wp1) + " / " + given(j.wp2), "mm", ""});
        in.lines.push_back({tr("Web: end distance / plate edge"), "", given(j.we1) + " / " + given(j.we2), "mm", ""});
        in.lines.push_back({tr("Web plates: thickness / height"), "t / h", given(j.twp) + " / " + given(c->webPlateHeight), "mm", ""});
    }
    in.lines.push_back({tr("Axial force (+ compression)"), "NEd", given(j.axial), "kN", ""});
    in.lines.push_back({tr("Moment, strong / weak axis"), "My / Mz", given(j.momentY) + " / " + given(j.momentZ), "kN·m", ""});
    in.lines.push_back({tr("Shear along the web / across it"), "Vz / Vy", given(j.shearZ) + " / " + given(j.shearY), "kN", ""});
    if (j.length > 0.0) in.lines.push_back({tr("Column between the floors / splice above the lower one"), "L / x", given(j.length) + " / " + given(j.above), "mm", ""});
    ReportSection work{tr("Worked out"), {}};
    if (j.length > 0.0 && j.axial > 0.0 && c->growZ > 1.0) {
        work.lines.push_back({tr("Bow of the column, strong / weak axis"), "e0", num(c->e0Y) + " / " + num(c->e0Z), "mm", "EN 1993-1-1 5.3.2(11)"});
        work.lines.push_back({tr("The given moments grow by"), "1 / (1 - N / Ncr)", num(c->growY, 3) + " / " + num(c->growZ, 3), "", ""});
        work.lines.push_back({tr("Moment at the splice from buckling, strong / weak axis"), "ΔMy / ΔMz", num(c->bowY) + " / " + num(c->bowZ), "kN·m", ""});
        work.lines.push_back({tr("Shear with it, along the web / across it"), "ΔVz / ΔVy", num(c->bowShearZ) + " / " + num(c->bowShearY), "kN", ""});
    }
    if (j.endPlates) {
        work.lines.push_back({tr("Pull at the bolts of one flange"), "", num(c->flangeForce), "kN", ""});
        work.lines.push_back({tr("Bolt off the weld"), "m", num(c->m), "mm", "6.2.4"});
        work.lines.push_back({tr("Two bolts and the plate in tension"), "FT,Rd", num(c->FtRd), "kN", "Tab. 6.2"});
        work.lines.push_back({tr("Bolt in shear"), "Fv,Rd", num(c->FvRd), "kN", "Tab. 3.4"});
    } else {
        if (j.contact) work.lines.push_back({tr("The joint"), "", c->pulled ? tr("a part of the section is pulled") : tr("the whole section stays pressed"), "", ""});
        if (c->packFlange > 0.01 || c->packWeb > 0.01) work.lines.push_back({tr("Packs at the flanges / at the web"), "", num(c->packFlange) + " / " + num(c->packWeb), "mm", ""});
        work.lines.push_back({tr("Force in the plates of one flange"), "Ff", num(c->flangeForce), "kN", ""});
        work.lines.push_back({tr("Web: axial force / moment"), "Nw / Mw", num(c->webForce) + " kN / " + num(c->webMoment) + " kN·m", "", ""});
        work.lines.push_back({tr("Bolt in shear, all its planes"), "Fv,Rd", num(c->FvRd), "kN", c->betaPack < 1.0 ? "Tab. 3.4, 3.6.1(12)" : "Tab. 3.4"});
    }
    out.sections = {in, factors(tr, false), work};
    for (const SpliceRow& row : c->rows)
        out.checks.push_back({tr(row.name.c_str()), row.resistance > 0.0 ? num(row.acting) : "", row.resistance > 0.0 ? num(row.resistance) : "", row.unit, row.use, row.clause});
    finish(out, tr, translate, c->use, c->notes);
    return out;
}

std::optional<JointReport> jointReport(const ColumnUnderBeams& j, const Translate& translate) {
    const auto c = checkColumnUnderBeams(j);
    if (!c) return std::nullopt;
    const Writer tr(translate);
    const std::string column = nameOf(j.kind, j.size);
    JointReport out = start(tr, tr("Column under its beams") + " " + column);
    ReportSection in{tr("Given"), {}};
    in.lines.push_back({tr("Column"), "", column + " - " + j.grade, "", ""});
    in.lines.push_back({tr("From the storeys above (+ compression)"), "NEd,0", given(j.above), "kN", ""});
    const auto beam = [&](const std::string& name, const ColumnBeam& b) {
        if (b.shear != 0.0) in.lines.push_back({name + ": " + tr("reaction / off the column's face"), "VEd / e", given(b.shear) + " kN / " + given(b.off) + " mm", "", b.off == 100.0 ? "NCCI SN005" : ""});
    };
    beam(tr("Beam on flange A"), j.flangeA);
    beam(tr("Beam on flange B"), j.flangeB);
    beam(tr("Beam on the web, side A"), j.webA);
    beam(tr("Beam on the web, side B"), j.webB);
    if (j.momentY != 0.0 || j.momentZ != 0.0) in.lines.push_back({tr("Other moments at the floor, strong / weak axis"), "", given(j.momentY) + " / " + given(j.momentZ), "kN·m", ""});
    in.lines.push_back({tr("Column's length below the beams / over them"), "", given(j.below) + " / " + (j.over > 0.0 ? given(j.over) : "-"), "mm", ""});
    in.lines.push_back({tr("Buckling length factors, strong / weak axis"), "", given(j.factorY) + " / " + given(j.factorZ), "", ""});
    ReportSection work{tr("Worked out"), {}};
    work.lines.push_back({tr("Moments of the beams at the floor, strong / weak axis"), "My / Mz", num(std::fabs(c->My)) + " / " + num(std::fabs(c->Mz)), "kN·m", "NCCI SN005"});
    if (c->over) work.lines.push_back({tr("Of them below the beams, by the stiffness of the two lengths"), "", num(100.0 * c->share, 0), "%", ""});
    ReportSection partial = factors(tr, false);
    partial.lines.resize(1);  // γM2 has no part in it
    out.sections = {in, partial, work};
    const auto length = [&](const ColumnLength& one, const std::string& heading, const std::string& section) {
        const MemberCheck& m = one.member;
        ReportSection s{heading, {}};
        s.lines.push_back({tr("Forces: axial / moments, strong and weak axis"), "NEd / My / Mz", num(one.N) + " / " + num(std::fabs(one.My)) + " / " + num(std::fabs(one.Mz)), "kN, kN·m", ""});
        s.lines.push_back({tr("Section class"), "", std::to_string(m.sectionClass), "", "EN 1993-1-1 5.5"});
        s.lines.push_back({tr("Resistance of the section: axial / moments"), "Npl / My / Mz", num(m.NplRd) + " / " + num(m.McRdY) + " / " + num(m.McRdZ), "kN, kN·m", "EN 1993-1-1 6.2"});
        if (one.N > 0.0) {
            s.lines.push_back({tr("Slenderness, strong / weak axis"), "λ", num(m.lambdaY, 2) + " / " + num(m.lambdaZ, 2), "", "EN 1993-1-1 6.3.1"});
            s.lines.push_back({tr("Buckling reduction") + ", " + tr("buckling curves") + " " + m.curveY + " / " + m.curveZ, "χy / χz", num(m.chiY, 3) + " / " + num(m.chiZ, 3), "", "EN 1993-1-1 6.3.1"});
        }
        if (one.My != 0.0) s.lines.push_back({tr("Lateral-torsional buckling: reduction / moment"), "χLT / Mb,Rd", num(m.chiLT, 3) + " / " + num(m.MbRd), "kN·m", "EN 1993-1-1 6.3.2.3"});
        out.sections.push_back(std::move(s));
        const std::string where = ", " + section;
        out.checks.push_back({tr("the column's section") + where, "", "", "", std::min(one.section, 99.0), "EN 1993-1-1 6.2.9"});
        if (one.N > 0.0) {
            out.checks.push_back({tr("buckling about the strong axis") + where, num(one.N), num(m.NbRdY), "kN", one.N / m.NbRdY, "EN 1993-1-1 6.3.1"});
            out.checks.push_back({tr("buckling about the weak axis") + where, num(one.N), num(m.NbRdZ), "kN", one.N / m.NbRdZ, "EN 1993-1-1 6.3.1"});
        }
        if (one.My != 0.0) out.checks.push_back({tr("lateral-torsional buckling") + where, num(std::fabs(one.My)), num(m.MbRd), "kN·m", std::fabs(one.My) / m.MbRd, "EN 1993-1-1 6.3.2"});
        if (m.use661 > 0.0) {
            out.checks.push_back({tr("buckling with both moments") + where, "", "", "", m.use661, "EN 1993-1-1 (6.61)"});
            out.checks.push_back({tr("buckling with both moments") + where, "", "", "", m.use662, "EN 1993-1-1 (6.62)"});
        }
    };
    length(c->below, tr("Below the beams"), tr("below the beams"));
    if (c->over) length(*c->over, tr("Over the beams"), tr("over the beams"));
    finish(out, tr, translate, c->use, c->notes);
    out.title = tr("Column calculation");
    out.standard = "EN 1993-1-1";
    out.notes.erase(out.notes.begin());  // every clause here names its standard
    return out;
}

}  // namespace ctrl3d::core
