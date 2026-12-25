#pragma once

// The calculation of a steel joint set out as a report: what was given, what was worked out with
// the clause it comes from, and the checks - the same for the window, for MCP and for a PDF.

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/core/SteelJoint.h"

namespace ctrl3d::core {

struct ReportLine {
    std::string text, symbol, value, unit, clause;
};
struct ReportSection {
    std::string heading;
    std::vector<ReportLine> lines;
};
struct ReportCheck {
    std::string text;
    std::string acting, resistance, unit;  // empty acting: an interaction, the use alone
    double use = 0.0;
    std::string clause;
};
// A picture drawn from the numbers: a frame with its moments, a truss with its forces. In units of
// its own, y up; whoever shows it scales it.
struct ReportFigure {
    enum class Pen { Heavy, Light, Good, Bad, Fill };  // the steel, dimensions and axes, curves, their areas
    struct Line {
        std::vector<Point2> points;
        Pen pen = Pen::Heavy;
        bool dashed = false;
    };
    struct Label {
        Point2 at;
        std::string text;
        int align = 1;         // 0 left, 1 middle, 2 right
        Pen pen = Pen::Light;
    };
    std::string caption;
    std::vector<Line> lines;
    std::vector<Label> labels;
};
struct JointReport {
    std::string title;     // "Joint calculation"
    std::string standard = "EN 1993-1-8";
    std::string subtitle;  // "End plate IPE 300 on HEB 200"
    std::vector<ReportSection> sections;
    std::string checksHeading, actingHeading, resistanceHeading, useHeading, clauseHeading;
    std::vector<ReportCheck> checks;
    double worst = 0.0;
    std::string verdict;
    std::string notesHeading;
    std::vector<std::string> notes;
    std::string page;      // "Page"
    std::vector<ReportFigure> figures;
};

// The report in another language: gives each English text's translation. Empty: English.
using Translate = std::function<std::string(const char*)>;

// Nothing when the joint cannot be checked (as the checks themselves).
std::optional<JointReport> jointReport(const BoltedJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const FilletWeld& weld, const Translate& translate = {});
std::optional<JointReport> jointReport(const EndPlateJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const FinPlateJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const HeaderPlateJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const CleatJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const BraceJoint& joint, const Translate& translate = {});
std::optional<JointReport> jointReport(const BeamSplice& splice, const Translate& translate = {});
std::optional<JointReport> jointReport(const ColumnSplice& splice, const Translate& translate = {});
std::optional<JointReport> jointReport(const ColumnBase& base, const Translate& translate = {});
std::optional<JointReport> jointReport(const ColumnUnderBeams& column, const Translate& translate = {});

// A note of a check in another language, its numbers kept; as it is when it is not known.
std::string jointNote(const std::string& note, const Translate& translate);
// Gives a joint's model, its parts and their features their names in another language.
struct JointModel;
void nameJoint(JointModel& model, const Translate& translate);
// One name of a part as nameJoint says it.
std::string jointName(const std::string& name, const Translate& translate);
// The English texts of the notes, numbers as %1, %2.
const std::vector<const char*>& jointNoteTexts();

}  // namespace ctrl3d::core
