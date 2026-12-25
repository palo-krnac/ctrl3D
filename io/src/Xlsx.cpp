#include "ctrl3d/io/Xlsx.h"

#include "Zip.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <fstream>

namespace ctrl3d::io {

namespace {

std::uint32_t crc32(const std::string& data) {
    static const auto table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
        return t;
    }();
    std::uint32_t c = 0xFFFFFFFFu;
    for (const unsigned char b : data) c = table[(c ^ b) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

void le16(std::string& out, std::uint32_t v) {
    out.push_back(static_cast<char>(v & 0xFF));
    out.push_back(static_cast<char>((v >> 8) & 0xFF));
}
void le32(std::string& out, std::uint32_t v) {
    le16(out, v & 0xFFFF);
    le16(out, v >> 16);
}

// A zip of stored (uncompressed) entries.
std::string zipStored(const std::vector<std::pair<std::string, std::string>>& files) {
    std::string out, central;
    for (const auto& [name, data] : files) {
        const std::uint32_t offset = static_cast<std::uint32_t>(out.size());
        const std::uint32_t crc = crc32(data);
        const auto header = [&](std::string& h, bool inCentral) {
            le32(h, inCentral ? 0x02014b50u : 0x04034b50u);
            if (inCentral) le16(h, 20);  // made by
            le16(h, 20);                 // needed
            le16(h, 0x0800);             // UTF-8 names
            le16(h, 0);                  // stored
            le16(h, 0);                  // time
            le16(h, 0x21);               // date: 1980-01-01
            le32(h, crc);
            le32(h, static_cast<std::uint32_t>(data.size()));
            le32(h, static_cast<std::uint32_t>(data.size()));
            le16(h, static_cast<std::uint32_t>(name.size()));
            le16(h, 0);  // extra
            if (inCentral) {
                le16(h, 0);  // comment
                le16(h, 0);  // disk
                le16(h, 0);  // internal attributes
                le32(h, 0);  // external attributes
                le32(h, offset);
            }
            h += name;
        };
        header(out, false);
        out += data;
        header(central, true);
    }
    const std::uint32_t at = static_cast<std::uint32_t>(out.size());
    out += central;
    le32(out, 0x06054b50u);
    le16(out, 0);
    le16(out, 0);
    le16(out, static_cast<std::uint32_t>(files.size()));
    le16(out, static_cast<std::uint32_t>(files.size()));
    le32(out, static_cast<std::uint32_t>(central.size()));
    le32(out, at);
    le16(out, 0);
    return out;
}

std::string escaped(const std::string& text) {
    std::string out;
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20 && c != '\t' && c != '\n') break;
                out += c;
        }
    }
    return out;
}

std::string column(std::size_t i) {
    std::string name;
    for (std::size_t n = i + 1; n > 0; n = (n - 1) / 26) name.insert(name.begin(), static_cast<char>('A' + (n - 1) % 26));
    return name;
}

std::string sheetName(const std::string& name, std::size_t index) {
    std::string out;
    for (const char c : name) {
        if (std::string("[]:*?/\\").find(c) == std::string::npos) out += c;
    }
    if (out.empty()) out = "Sheet" + std::to_string(index + 1);
    if (out.size() > 31) out.resize(31);
    return out;
}

// A character count that takes a UTF-8 sequence as one.
std::size_t width(const std::string& text) {
    std::size_t n = 0;
    for (const unsigned char c : text) n += (c & 0xC0) != 0x80;
    return n;
}

}  // namespace

std::string xlsxSheetRef(const std::string& name) {
    std::string out = "'";
    for (const char c : sheetName(name, 0)) out += c == '\'' ? std::string("''") : std::string(1, c);
    return out + "'!";
}

std::string xlsxBytes(const std::vector<XlsxSheet>& sheets) {
    std::vector<std::pair<std::string, std::string>> files;
    std::string types =
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
        "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
        "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
        "<Default Extension=\"xml\" ContentType=\"application/xml\"/>"
        "<Override PartName=\"/xl/workbook.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml\"/>"
        "<Override PartName=\"/xl/styles.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml\"/>";
    for (std::size_t i = 0; i < sheets.size(); ++i) {
        types += "<Override PartName=\"/xl/worksheets/sheet" + std::to_string(i + 1) +
                 ".xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml\"/>";
    }
    types += "</Types>";
    files.push_back({"[Content_Types].xml", types});
    files.push_back({"_rels/.rels",
                     "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
                     "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
                     "<Relationship Id=\"rId1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument\" "
                     "Target=\"xl/workbook.xml\"/></Relationships>"});
    std::string workbook =
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
        "<workbook xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\" "
        "xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\"><sheets>";
    std::string rels =
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
        "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">";
    for (std::size_t i = 0; i < sheets.size(); ++i) {
        const std::string n = std::to_string(i + 1);
        workbook += "<sheet name=\"" + escaped(sheetName(sheets[i].name, i)) + "\" sheetId=\"" + n + "\" r:id=\"rId" + n + "\"/>";
        rels += "<Relationship Id=\"rId" + n + "\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet\" "
                "Target=\"worksheets/sheet" + n + ".xml\"/>";
    }
    workbook += "</sheets></workbook>";
    rels += "<Relationship Id=\"rId" + std::to_string(sheets.size() + 1) +
            "\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles\" Target=\"styles.xml\"/></Relationships>";
    files.push_back({"xl/workbook.xml", workbook});
    files.push_back({"xl/_rels/workbook.xml.rels", rels});
    // Styles: 2 (d + 1) for d decimals of a column (0: as it is), one more when bold.
    std::string formats;
    for (const int number : {0, 3, 170, 4, 171})
        for (const int font : {0, 1})
            formats += "<xf numFmtId=\"" + std::to_string(number) + "\" fontId=\"" + std::to_string(font) + "\" fillId=\"0\" borderId=\"0\" xfId=\"0\"" + (font == 1 ? " applyFont=\"1\"" : "") +
                       (number != 0 ? " applyNumberFormat=\"1\"" : "") + "/>";
    files.push_back({"xl/styles.xml",
                     "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
                     "<styleSheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\">"
                     "<numFmts count=\"2\"><numFmt numFmtId=\"170\" formatCode=\"#,##0.0\"/><numFmt numFmtId=\"171\" formatCode=\"#,##0.000\"/></numFmts>"
                     "<fonts count=\"2\"><font><sz val=\"11\"/><name val=\"Calibri\"/></font><font><b/><sz val=\"11\"/><name val=\"Calibri\"/></font></fonts>"
                     "<fills count=\"2\"><fill><patternFill patternType=\"none\"/></fill><fill><patternFill patternType=\"gray125\"/></fill></fills>"
                     "<borders count=\"1\"><border><left/><right/><top/><bottom/><diagonal/></border></borders>"
                     "<cellStyleXfs count=\"1\"><xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\"/></cellStyleXfs>"
                     "<cellXfs count=\"13\">" + formats +
                     "<xf numFmtId=\"0\" fontId=\"1\" fillId=\"0\" borderId=\"0\" xfId=\"0\" applyFont=\"1\" applyAlignment=\"1\"><alignment horizontal=\"right\"/></xf>"
                     "<xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\" xfId=\"0\" applyAlignment=\"1\"><alignment horizontal=\"left\" indent=\"1\"/></xf>"
                     "<xf numFmtId=\"0\" fontId=\"1\" fillId=\"0\" borderId=\"0\" xfId=\"0\" applyFont=\"1\" applyAlignment=\"1\"><alignment horizontal=\"left\" indent=\"1\"/></xf></cellXfs>"
                     "</styleSheet>"});
    for (std::size_t i = 0; i < sheets.size(); ++i) {
        const XlsxSheet& sheet = sheets[i];
        std::vector<std::size_t> widths;
        for (const auto& row : sheet.rows) {
            for (std::size_t c = 0; c < row.size(); ++c) {
                if (widths.size() <= c) widths.resize(c + 1, 8);
                const std::size_t w = std::holds_alternative<std::string>(row[c]) ? width(std::get<std::string>(row[c])) : 12;
                widths[c] = std::max(widths[c], std::min<std::size_t>(w + 2, 80));
            }
        }
        std::string xml =
            "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
            "<worksheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\">"
            "<sheetPr><pageSetUpPr fitToPage=\"1\"/></sheetPr><sheetViews><sheetView workbookViewId=\"0\"><pane ySplit=\"1\" topLeftCell=\"A2\" activePane=\"bottomLeft\" state=\"frozen\"/>"
            "</sheetView></sheetViews>";
        if (!widths.empty()) {
            xml += "<cols>";
            for (std::size_t c = 0; c < widths.size(); ++c) {
                xml += "<col min=\"" + std::to_string(c + 1) + "\" max=\"" + std::to_string(c + 1) + "\" width=\"" + std::to_string(widths[c]) +
                       "\" customWidth=\"1\"/>";
            }
            xml += "</cols>";
        }
        xml += "<sheetData>";
        for (std::size_t r = 0; r < sheet.rows.size(); ++r) {
            const std::string rn = std::to_string(r + 1);
            xml += "<row r=\"" + rn + "\">";
            for (std::size_t c = 0; c < sheet.rows[r].size(); ++c) {
                const std::string ref = column(c) + rn;
                const XlsxFormula* formula = std::get_if<XlsxFormula>(&sheet.rows[r][c]);
                const bool text = std::holds_alternative<std::string>(sheet.rows[r][c]);
                const int kind = !text && c < sheet.decimals.size() && sheet.decimals[c] >= 0 && r > 0 ? std::min(sheet.decimals[c], 3) + 1 : 0;
                const auto numbers = [&](std::size_t of) { return of < sheet.decimals.size() && sheet.decimals[of] >= 0; };
                int look = 2 * kind + (r == 0 || std::find(sheet.bold.begin(), sheet.bold.end(), r) != sheet.bold.end() ? 1 : 0);
                // A heading stands over its numbers, words do not touch those before them.
                if (text && numbers(c) && look == 1) look = 10;
                else if (text && c > 0 && !numbers(c) && numbers(c - 1)) look += 11;
                const std::string style = look > 0 ? " s=\"" + std::to_string(look) + "\"" : "";
                if (!text) {
                    char number[40];
                    std::snprintf(number, sizeof number, "%.10g", formula != nullptr ? formula->value : std::get<double>(sheet.rows[r][c]));
                    xml += "<c r=\"" + ref + "\"" + style + ">" + (formula != nullptr ? "<f>" + escaped(formula->text) + "</f>" : std::string()) + "<v>" + number + "</v></c>";
                } else {
                    const std::string& words = std::get<std::string>(sheet.rows[r][c]);
                    if (words.empty()) continue;
                    xml += "<c r=\"" + ref + "\"" + style + " t=\"inlineStr\"><is><t xml:space=\"preserve\">" + escaped(words) + "</t></is></c>";
                }
            }
            xml += "</row>";
        }
        xml += "</sheetData><pageMargins left=\"0.4\" right=\"0.4\" top=\"0.5\" bottom=\"0.5\" header=\"0.3\" footer=\"0.3\"/><pageSetup paperSize=\"9\" orientation=\"landscape\" fitToHeight=\"0\"/></worksheet>";
        files.push_back({"xl/worksheets/sheet" + std::to_string(i + 1) + ".xml", xml});
    }
    return zipStored(files);
}

bool writeXlsx(const std::string& path, const std::vector<XlsxSheet>& sheets, std::string& error) {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        error = "cannot write " + path;
        return false;
    }
    const std::string bytes = xlsxBytes(sheets);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    if (!out) {
        error = "cannot write " + path;
        return false;
    }
    return true;
}

XlsxSheet weldLogSheet(const std::string& route, const core::piping::WeldLog& log) {
    XlsxSheet sheet;
    sheet.name = "Weld log " + route;
    sheet.rows.push_back({std::string("Weld"), std::string("Line"), std::string("Spool"), std::string("Type"), std::string("Shop / field"),
                          std::string("OD mm"), std::string("t mm"), std::string("Inch-dia"), std::string("Joins"), std::string("Material"),
                          std::string("Group ISO/TR 15608"), std::string("Process ISO 4063"), std::string("WPS"), std::string("Testing"),
                          std::string("PWHT"), std::string("Welder"), std::string("Date"), std::string("VT result"), std::string("RT/UT result")});
    for (const auto& w : log.welds) {
        sheet.rows.push_back({w.number, route, w.spool, w.type, std::string(w.field ? "field" : "shop"), w.outside, w.thickness, w.inchDia, w.joins,
                              w.material, w.group, w.process, w.wps, w.testing, std::string(w.pwht ? "yes" : "no"), std::string(), std::string(),
                              std::string(), std::string()});
    }
    sheet.rows.push_back({});
    char share[64];
    std::snprintf(share, sizeof share, "%.0f %% of the butt welds RT/UT", log.share);
    sheet.rows.push_back({std::string("Category"), log.category, std::string(), std::string(), std::string(), std::string(), std::string(),
                          log.inchDia, std::string(share)});
    return sheet;
}

XlsxSheet takeOffSheet(const std::vector<core::piping::MtoLine>& lines) {
    XlsxSheet sheet;
    sheet.name = "MTO";
    sheet.rows.push_back({std::string("Line"), std::string("Item"), std::string("Qty"), std::string("Length m"), std::string("Area m2"),
                          std::string("Mass kg")});
    double total = 0.0;
    for (const auto& l : lines) {
        sheet.rows.push_back({l.route, l.item, static_cast<double>(l.count), l.length > 0.0 ? XlsxCell(l.length / 1000.0) : XlsxCell(std::string()),
                              l.area > 0.0 ? XlsxCell(l.area) : XlsxCell(std::string()), l.mass > 0.0 ? XlsxCell(std::round(l.mass * 10.0) / 10.0) : XlsxCell(std::string())});
        total += l.mass;
    }
    sheet.rows.push_back({});
    sheet.rows.push_back({std::string("Total"), std::string(), std::string(), std::string(), std::string(), std::round(total * 10.0) / 10.0});
    return sheet;
}

std::vector<XlsxSheet> cableSheets(const core::piping::CableRouting& routing) {
    XlsxSheet list;
    list.name = "Cable schedule";
    list.rows.push_back({std::string("Cable"), std::string("From"), std::string("To"), std::string("Type"), std::string("OD mm"),
                         std::string("On trays m"), std::string("Drops m"), std::string("Reserve m"), std::string("Length m"), std::string("Way"),
                         std::string("Note")});
    for (const auto& c : routing.cables) {
        std::string way;
        for (const int s : c.stretches) {
            if (!way.empty()) way += " > ";
            way += routing.stretches[static_cast<std::size_t>(s)].label();
        }
        list.rows.push_back({c.cable.tag, c.cable.from, c.cable.to, c.cable.type, c.cable.diameter, std::round(c.tray * 10.0) / 10.0,
                             std::round(c.drops * 10.0) / 10.0, c.reserve, c.length, way, c.ok ? std::string() : c.problem});
    }
    XlsxSheet fill;
    fill.name = "Tray fill";
    fill.rows.push_back({std::string("Tray"), std::string("Width mm"), std::string("Height mm"), std::string("Cables"), std::string("Fill %"),
                         std::string("Load kg/m"), std::string("Which")});
    for (const auto& f : routing.fills) {
        const auto& st = routing.stretches[static_cast<std::size_t>(f.stretch)];
        std::string tags;
        for (const auto& t : f.tags) tags += (tags.empty() ? "" : ", ") + t;
        fill.rows.push_back({st.label(), st.width, st.height, static_cast<double>(f.tags.size()), std::round(f.fill * 10.0) / 10.0,
                             std::round(f.mass * 10.0) / 10.0, tags});
    }
    return {list, fill};
}

namespace {
std::string unescapeXml(std::string s) {
    const std::pair<const char*, const char*> entities[] = {{"&lt;", "<"}, {"&gt;", ">"}, {"&quot;", "\""}, {"&apos;", "'"}, {"&amp;", "&"}};
    for (const auto& [from, to] : entities) {
        for (std::size_t at = 0; (at = s.find(from, at)) != std::string::npos; at += std::string(to).size()) s.replace(at, std::string(from).size(), to);
    }
    return s;
}
// The text of every <t> in a piece of XML, joined (a rich text run is several).
std::string textOf(const std::string& xml) {
    std::string out;
    for (std::size_t at = 0; (at = xml.find("<t", at)) != std::string::npos;) {
        if (at + 2 < xml.size() && xml[at + 2] != '>' && xml[at + 2] != ' ') {
            ++at;
            continue;
        }
        const auto open = xml.find('>', at);
        const auto close = xml.find("</t>", open);
        if (open == std::string::npos || close == std::string::npos) break;
        out += unescapeXml(xml.substr(open + 1, close - open - 1));
        at = close + 4;
    }
    return out;
}
}  // namespace

std::optional<std::vector<std::vector<std::string>>> readXlsxRows(const std::string& path, std::string* error) {
    ZipArchive zip;
    std::string e;
    if (!zip.open(path, e)) {
        if (error) *error = e.empty() ? "Not a workbook" : e;
        return std::nullopt;
    }
    std::vector<std::string> shared;
    std::string xml;
    if (zip.contains("xl/sharedStrings.xml") && zip.read("xl/sharedStrings.xml", xml, e)) {
        for (std::size_t at = 0; (at = xml.find("<si", at)) != std::string::npos;) {
            const auto end = xml.find("</si>", at);
            if (end == std::string::npos) break;
            shared.push_back(textOf(xml.substr(at, end - at)));
            at = end + 5;
        }
    }
    std::string sheet;
    for (const auto& name : zip.names()) {
        if (name.rfind("xl/worksheets/sheet", 0) == 0 && (sheet.empty() || name < sheet)) sheet = name;
    }
    if (sheet.empty() || !zip.read(sheet, xml, e)) {
        if (error) *error = "No sheet in the workbook";
        return std::nullopt;
    }
    std::vector<std::vector<std::string>> rows;
    for (std::size_t at = 0; (at = xml.find("<row", at)) != std::string::npos;) {
        const auto end = xml.find("</row>", at);
        if (end == std::string::npos) break;
        const std::string row = xml.substr(at, end - at);
        std::vector<std::string> cells;
        for (std::size_t c = 0; (c = row.find("<c ", c)) != std::string::npos;) {
            const auto tagEnd = row.find('>', c);
            const bool empty = tagEnd != std::string::npos && row[tagEnd - 1] == '/';
            const auto cellEnd = empty ? tagEnd + 1 : row.find("</c>", c);
            if (tagEnd == std::string::npos || cellEnd == std::string::npos) break;
            const std::string tag = row.substr(c, tagEnd - c);
            const std::string body = empty ? std::string() : row.substr(tagEnd + 1, cellEnd - tagEnd - 1);
            // The column from its reference (A1, AB12).
            std::size_t column = cells.size();
            if (const auto r = tag.find("r=\""); r != std::string::npos) {
                column = 0;
                for (std::size_t k = r + 3; k < tag.size() && std::isalpha(static_cast<unsigned char>(tag[k])); ++k) column = column * 26 + static_cast<std::size_t>(std::toupper(static_cast<unsigned char>(tag[k])) - 'A' + 1);
                column = column > 0 ? column - 1 : 0;
            }
            std::string value;
            const auto t = tag.find("t=\"");
            const std::string type = t == std::string::npos ? std::string() : tag.substr(t + 3, tag.find('"', t + 3) - t - 3);
            if (type == "inlineStr") {
                value = textOf(body);
            } else {
                const auto v = body.find("<v>");
                if (v != std::string::npos) value = unescapeXml(body.substr(v + 3, body.find("</v>", v) - v - 3));
                if (type == "s") {
                    const std::size_t k = static_cast<std::size_t>(std::atoi(value.c_str()));
                    value = k < shared.size() ? shared[k] : std::string();
                }
            }
            if (cells.size() <= column) cells.resize(column + 1);
            cells[column] = value;
            c = cellEnd;
        }
        rows.push_back(cells);
        at = end + 6;
    }
    return rows;
}

}  // namespace ctrl3d::io
