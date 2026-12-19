#pragma once

#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace ctrl3d::io {

// A spreadsheet written as an Office Open XML workbook (.xlsx, its parts stored in the zip
// uncompressed): sheets of rows of text or numbers, the first row bold and frozen, the columns as
// wide as their text.
using XlsxCell = std::variant<std::string, double>;
struct XlsxSheet {
    std::string name;  // at most 31 characters; [ ] : * ? / and backslash are left out
    std::vector<std::vector<XlsxCell>> rows;
};
bool writeXlsx(const std::string& path, const std::vector<XlsxSheet>& sheets, std::string& error);
// The same as bytes (for a test, or to send on).
std::string xlsxBytes(const std::vector<XlsxSheet>& sheets);
// The first sheet of a workbook as rows of text (numbers as written), for importing a table.
std::optional<std::vector<std::vector<std::string>>> readXlsxRows(const std::string& path, std::string* error = nullptr);

}  // namespace ctrl3d::io

#include "ctrl3d/core/Cables.h"
#include "ctrl3d/core/Piping.h"

namespace ctrl3d::io {

// The weld log and the material take-off as sheets (headings in English, as the drawings).
XlsxSheet weldLogSheet(const std::string& route, const core::piping::WeldLog& log);
XlsxSheet takeOffSheet(const std::vector<core::piping::MtoLine>& lines);
// The cable schedule (each cable, its way over the trays and its length) and the trays' fill.
std::vector<XlsxSheet> cableSheets(const core::piping::CableRouting& routing);

}  // namespace ctrl3d::io
