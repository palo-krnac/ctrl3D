#pragma once

#include <string>

#include <vector>

#include "ctrl3d/core/Nesting.h"
#include "ctrl3d/core/SheetMetal.h"

namespace ctrl3d::io {

// A flat drawing as an ASCII DXF file for a laser or a punch: lines, arcs
// and circles in millimetres, the outlines on the layer "CUT" and the bend
// lines on the layer "BEND".
std::string dxfText(const core::FlatDrawing& drawing);

// Writes dxfText to a file (UTF-8 path). False when the drawing is empty or
// the file cannot be written.
bool writeDxf(const core::FlatDrawing& drawing, const std::string& path);

// A nested sheet for the cutting machine: the stock's outline on the layer "SHEET" (not cut), every
// part where it lies with its outlines on "CUT", its bend lines on "BEND", and with 'labels' its
// name in the middle of it on "LABEL" (for marking or sorting).
std::string nestedDxfText(const std::vector<core::NestPart>& parts, const core::NestedSheet& sheet,
                          const core::NestStock& stock, bool labels = true);

}  // namespace ctrl3d::io
