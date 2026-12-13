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

// Writes one of them by the path's extension: .svg, .dxf, .dwg or .pdf. 'pictures' are the
// sheets; SVG, DXF and DWG take the first. False with the reason in 'error' when it cannot.
bool writeDrawing(const std::vector<SheetPicture>& pictures, const std::string& path, std::string& error);

// DWG is a closed format: a sheet is written as DXF and turned into DWG by a converter - the
// one CTRL3D_DWG_CONVERTER names, else the free ODA File Converter or LibreDWG's dxf2dwg where
// they are usually installed or on the PATH. Empty when there is none.
std::string dwgConverter();
// One sheet as a DWG (AutoCAD 2018) through 'converter' (empty: dwgConverter()). False with
// the reason in 'error' - also when no converter is found.
bool writeDwg(const SheetPicture& picture, const std::string& path, std::string& error, const std::string& converter = {});

}  // namespace ctrl3d::geom
