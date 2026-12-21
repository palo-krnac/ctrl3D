#pragma once

#include <functional>
#include <map>
#include <string>

#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/geom/DrawingModel.h"

namespace ctrl3d::geom {

// The drawing of a steel joint written by io::writeJointModel ('assembly', beside its parts):
// a sheet of the joint - its views at a scale they fit, the plates, holes and weld symbols
// dimensioned as the model says, a parts list with its balloons - and one of the loose plates, each
// seen flat with its outline and holes. 'fresh' is the sheet to start from (paper apart: its
// standard, title block, lettering). A3, or A2 when that would be under 1:10.
core::Document jointDrawing(DrawingBuilder& builder, const core::JointModel& model, const std::string& assembly,
                            const core::Sheet& fresh = {});

// Who and what a printed calculation is for; empty ones are left out.
struct ReportHeader {
    std::string project, company, author, date;
};
// The calculation as A4 pages for drawingPdf: a header, the joint's picture (the views of its
// drawing's first sheet with their dimensions, without the isometric one), what was given and
// worked out with the clauses, the checks with their uses, the verdict and the notes.
std::vector<SheetPicture> jointReportPages(const core::JointReport& report, const ReportHeader& header = {},
                                           const core::Drawing* drawing = nullptr, DrawingBuilder* builder = nullptr);

}  // namespace ctrl3d::geom
