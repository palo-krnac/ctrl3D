#pragma once

#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Nesting.h"
#include "ctrl3d/geom/DrawingModel.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// A part file as a part to nest: its flat sheet, and what the sheet it is cut from must be.
struct NestSource {
    core::NestPart part;
    double thickness = 0.0;  // 0: not known
    std::string material;
    std::string error;       // why it cannot be nested; the rest is empty then
};
NestSource nestSourceOf(Kernel& kernel, const core::Document& document, const std::string& name);

// A nested sheet as a picture for the screen, a PDF or an SVG: the stock, the parts in it with
// their bend lines (dash-dot) and names, and a line of what it holds under it.
SheetPicture nestedSheetPicture(const std::vector<core::NestPart>& parts, const core::NestResult& result,
                                std::size_t sheet, const std::vector<core::NestStock>& stock, const std::string& caption);

}  // namespace ctrl3d::geom
