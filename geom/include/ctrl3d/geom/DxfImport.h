#pragma once

#include <memory>
#include <string>

#include "ctrl3d/core/Drawing.h"

namespace ctrl3d::geom {

// What an ASCII DXF file draws, for laying on a drawing's sheet: lines, polylines (their arcs too),
// circles, arcs, ellipses, splines, solids, texts and multiline texts, blocks where they are
// inserted (nested, scaled, turned, in rows and columns), dimensions as their pictures and
// attributes; in mm as its units say, each on its layer in its colour and line type. The model
// space, or the paper space when the model has nothing. Layers turned off or frozen are left out.
// nullptr with 'error' when it is not a DXF or draws nothing.
std::shared_ptr<core::Underlay> parseDxf(const std::string& text, std::string& error);

// A DXF or DWG file read for the sheet; a DWG through the converter (empty: the one
// CTRL3D_DWG_CONVERTER names, else the ODA File Converter or LibreDWG's dwg2dxf). Its 'source' is
// the path.
std::shared_ptr<core::Underlay> readUnderlay(const std::string& path, std::string& error,
                                             const std::string& converter = {});

// Converts a DWG to a DXF through 'converter' (as above). False with 'error' when there is no
// converter or it makes nothing.
bool dwgToDxf(const std::string& dwg, const std::string& dxf, std::string& error, const std::string& converter = {});
std::string dwgReader();

// Where an underlay goes on a sheet when it is first laid on it and how big: a small one (a title
// block) into the frame's lower right corner, a bigger one in the middle of the paper, one bigger
// than the frame made to fit it. Sets the annotation's 'place' and 'radius' (its scale).
void placeUnderlay(core::Annotation& annotation, const core::Sheet& sheet, bool fit = false);

}  // namespace ctrl3d::geom
