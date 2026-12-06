#pragma once

#include <string>

#include "ctrl3d/core/SheetMetal.h"

namespace ctrl3d::io {

// A flat drawing as an ASCII DXF file for a laser or a punch: lines, arcs
// and circles in millimetres, the outlines on the layer "CUT" and the bend
// lines on the layer "BEND".
std::string dxfText(const core::FlatDrawing& drawing);

// Writes dxfText to a file (UTF-8 path). False when the drawing is empty or
// the file cannot be written.
bool writeDxf(const core::FlatDrawing& drawing, const std::string& path);

}  // namespace ctrl3d::io
