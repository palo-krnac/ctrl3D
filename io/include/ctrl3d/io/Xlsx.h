#pragma once

#include <functional>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace ctrl3d::io {

// A spreadsheet written as an Office Open XML workbook (.xlsx, its parts stored in the zip
// uncompressed): sheets of rows of text or numbers, the first row bold and frozen, the columns as
// wide as their text.
struct XlsxFormula {
    std::string text;      // "D2*E2", as Excel has it in English, without the =
    double value = 0.0;    // what it gives: shown until the sheet is worked out again
};
using XlsxCell = std::variant<std::string, double, XlsxFormula>;
struct XlsxSheet {
    std::string name;  // at most 31 characters; [ ] : * ? / and backslash are left out
    std::vector<std::vector<XlsxCell>> rows;
    std::vector<int> decimals{};       // of each column's numbers, 0 to 3, in thousands; -1 or none given: as they are
    std::vector<std::size_t> bold{};   // rows besides the first, from 0
};
// As the workbook has a sheet's name, to refer to it in a formula: 'My sheet'!
std::string xlsxSheetRef(const std::string& name);
bool writeXlsx(const std::string& path, const std::vector<XlsxSheet>& sheets, std::string& error);
// The same as bytes (for a test, or to send on).
std::string xlsxBytes(const std::vector<XlsxSheet>& sheets);
// The first sheet of a workbook as rows of text (numbers as written), for importing a table.
std::optional<std::vector<std::vector<std::string>>> readXlsxRows(const std::string& path, std::string* error = nullptr);

}  // namespace ctrl3d::io

#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/Cables.h"
#include "ctrl3d/core/Piping.h"

namespace ctrl3d::io {

// A structure's bill: the prices, what it costs by them, how the bars are cut, every piece. The words by
// 'say' (empty: English), a part's own name by 'name'.
std::vector<XlsxSheet> billSheets(const core::Bill& bill, const core::BillSettings& settings, const std::function<std::string(const char*)>& say = {}, const std::function<std::string(const std::string&)>& name = {});

// The weld log and the material take-off as sheets (headings in English, as the drawings).
XlsxSheet weldLogSheet(const std::string& route, const core::piping::WeldLog& log);
XlsxSheet takeOffSheet(const std::vector<core::piping::MtoLine>& lines);
// The cable schedule (each cable, its way over the trays and its length) and the trays' fill.
std::vector<XlsxSheet> cableSheets(const core::piping::CableRouting& routing);

}  // namespace ctrl3d::io
