#pragma once

#include <string>
#include <vector>

#include "ctrl3d/geom/DrawingModel.h"

// A sheet of a drawing written out: SVG for the web, DXF for CAD, PDF for printing and sending.
// All three are vector files at the sheet's real size in millimetres.
namespace ctrl3d::geom {

std::string drawingSvg(const SheetPicture& picture);
// ASCII DXF (R12): lines, arcs, circles, polylines and text on layers with their line types.
std::string drawingDxf(const SheetPicture& picture);
// A PDF of one page per picture.
std::string drawingPdf(const std::vector<SheetPicture>& pictures);

// Writes one of them by the path's extension: .svg, .dxf or .pdf. 'pictures' are the sheets;
// SVG and DXF take the first. False with the reason in 'error' when it cannot.
bool writeDrawing(const std::vector<SheetPicture>& pictures, const std::string& path, std::string& error);

}  // namespace ctrl3d::geom
