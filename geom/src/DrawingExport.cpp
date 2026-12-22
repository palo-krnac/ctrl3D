#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/DxfImport.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace ctrl3d::geom {
namespace {

using Item = DrawingItem;
using core::DrawingStyle;
using Pen = DrawingItem::Pen;
constexpr double kPi = 3.14159265358979323846;

// The code points of UTF-8 text; a byte that does not fit stands for itself.
std::vector<char32_t> codePoints(const std::string& text) {
    std::vector<char32_t> out;
    std::size_t i = 0;
    while (i < text.size()) {
        const auto c = static_cast<unsigned char>(text[i]);
        const std::size_t extra = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
        char32_t point = extra == 0 ? c : extra == 1 ? (c & 0x1Fu) : extra == 2 ? (c & 0x0Fu) : (c & 0x07u);
        bool ok = i + extra < text.size() || extra == 0;
        for (std::size_t k = 1; ok && k <= extra; ++k) {
            const auto next = static_cast<unsigned char>(text[i + k]);
            ok = (next & 0xC0) == 0x80;
            point = (point << 6) | (next & 0x3Fu);
        }
        if (!ok) {
            out.push_back(c);
            ++i;
            continue;
        }
        out.push_back(point);
        i += extra + 1;
    }
    return out;
}

double penWidth(const DrawingStyle& style, Pen pen) {
    switch (pen) {
        case Pen::Visible: return style.visible;
        case Pen::Frame: return style.frame;
        case Pen::Thin:
        case Pen::Hidden:
        case Pen::Centre:
        case Pen::Phantom:
        case Pen::Text: break;
    }
    return style.thin;
}

std::vector<double> dashesOf(const DrawingStyle& style, Pen pen) {
    if (pen == Pen::Hidden) {
        return {style.hiddenDash[0], style.hiddenDash[1]};
    }
    if (pen == Pen::Centre) {
        return {style.centreDash[0], style.centreDash[1], style.centreDash[2], style.centreDash[3]};
    }
    if (pen == Pen::Phantom) {
        // Long dash, double short dash (ISO 128-2, type 05).
        const auto& d = style.centreDash;
        return {d[0], d[1], d[2], d[1], d[2], d[3]};
    }
    return {};
}

// A colour as #rrggbb, or black.
std::string hexColour(int colour) {
    if (colour < 0) {
        return "black";
    }
    char text[8];
    std::snprintf(text, sizeof text, "#%06x", colour & 0xFFFFFF);
    return text;
}

// The AutoCAD colour index nearest a colour (the first nine and the greys), for DXF R12.
int aciOf(int colour) {
    if (colour < 0) {
        return 7;
    }
    struct Entry {
        int index, r, g, b;
    };
    static constexpr Entry palette[] = {{1, 255, 0, 0},     {2, 255, 255, 0},   {3, 0, 255, 0},     {4, 0, 255, 255},
                                        {5, 0, 0, 255},     {6, 255, 0, 255},   {7, 0, 0, 0},       {8, 128, 128, 128},
                                        {9, 192, 192, 192}, {30, 255, 127, 0},  {130, 0, 127, 255}, {250, 51, 51, 51},
                                        {94, 0, 127, 0},    {14, 127, 0, 0},    {174, 0, 0, 127},   {40, 255, 191, 0}};
    const int r = (colour >> 16) & 0xFF, g = (colour >> 8) & 0xFF, b = colour & 0xFF;
    int best = 7;
    long nearest = 1L << 30;
    for (const Entry& e : palette) {
        const long d = (r - e.r) * (r - e.r) + (g - e.g) * (g - e.g) + (b - e.b) * (b - e.b);
        if (d < nearest) {
            nearest = d;
            best = e.index;
        }
    }
    return best;
}

std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.4f", value);
    std::string out(text);
    while (!out.empty() && out.back() == '0') {
        out.pop_back();
    }
    if (!out.empty() && out.back() == '.') {
        out.pop_back();
    }
    return out == "-0" ? "0" : out;
}

// The points along an arc or a circle, for writers without arcs of their own.
std::vector<std::array<double, 2>> alongArc(const Item& item) {
    const int steps = std::max(8, static_cast<int>((item.to - item.from) / (kPi / 36.0)));
    std::vector<std::array<double, 2>> points;
    for (int i = 0; i <= steps; ++i) {
        const double a = item.from + (item.to - item.from) * i / steps;
        points.push_back({item.centre[0] + item.radius * std::cos(a), item.centre[1] + item.radius * std::sin(a)});
    }
    return points;
}

// --- SVG ---------------------------------------------------------------------------------

std::string xmlEscaped(const std::string& text) {
    std::string out;
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default: out += c;
        }
    }
    return out;
}

// --- PDF: the standard Helvetica with a code page of its own for letters past ASCII ------------

// Widths of Helvetica (thousandths of the height) for ASCII 32..126.
const int kHelvetica[95] = {278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278,
                            556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556,
                            1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778,
                            667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556,
                            333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556,
                            556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584};

struct Glyph {
    char32_t code;
    const char* name;
    char base;  // the letter it is drawn on, for its width
};

// Letters of Western and Central Europe and a few signs drawings use, as Helvetica names them.
const Glyph kGlyphs[] = {
    {0x00A7, "section", 'S'}, {0x00B0, "degree", 'o'}, {0x00B1, "plusminus", '+'}, {0x00B2, "twosuperior", '2'},
    {0x00B3, "threesuperior", '3'}, {0x00B7, "periodcentered", '.'}, {0x00B5, "mu", 'u'}, {0x00D7, "multiply", '+'}, {0x00F7, "divide", '+'},
    {0x2300, "Oslash", 'O'}, {0x2205, "Oslash", 'O'}, {0x2013, "endash", 'n'}, {0x2014, "emdash", 'm'},
    {0x2026, "ellipsis", 'm'}, {0x2264, "lessequal", '<'}, {0x2265, "greaterequal", '>'}, {0x00AB, "guillemotleft", 'n'},
    {0x00BB, "guillemotright", 'n'}, {0x201E, "quotedblbase", '"'}, {0x201C, "quotedblleft", '"'},
    {0x00C0, "Agrave", 'A'}, {0x00C1, "Aacute", 'A'}, {0x00C2, "Acircumflex", 'A'}, {0x00C3, "Atilde", 'A'},
    {0x00C4, "Adieresis", 'A'}, {0x00C5, "Aring", 'A'}, {0x00C6, "AE", 'W'}, {0x00C7, "Ccedilla", 'C'},
    {0x00C8, "Egrave", 'E'}, {0x00C9, "Eacute", 'E'}, {0x00CA, "Ecircumflex", 'E'}, {0x00CB, "Edieresis", 'E'},
    {0x00CC, "Igrave", 'I'}, {0x00CD, "Iacute", 'I'}, {0x00CE, "Icircumflex", 'I'}, {0x00CF, "Idieresis", 'I'},
    {0x00D1, "Ntilde", 'N'}, {0x00D2, "Ograve", 'O'}, {0x00D3, "Oacute", 'O'}, {0x00D4, "Ocircumflex", 'O'},
    {0x00D5, "Otilde", 'O'}, {0x00D6, "Odieresis", 'O'}, {0x00D8, "Oslash", 'O'}, {0x00D9, "Ugrave", 'U'},
    {0x00DA, "Uacute", 'U'}, {0x00DB, "Ucircumflex", 'U'}, {0x00DC, "Udieresis", 'U'}, {0x00DD, "Yacute", 'Y'},
    {0x00DF, "germandbls", 'b'}, {0x00E0, "agrave", 'a'}, {0x00E1, "aacute", 'a'}, {0x00E2, "acircumflex", 'a'},
    {0x00E3, "atilde", 'a'}, {0x00E4, "adieresis", 'a'}, {0x00E5, "aring", 'a'}, {0x00E6, "ae", 'm'},
    {0x00E7, "ccedilla", 'c'}, {0x00E8, "egrave", 'e'}, {0x00E9, "eacute", 'e'}, {0x00EA, "ecircumflex", 'e'},
    {0x00EB, "edieresis", 'e'}, {0x00EC, "igrave", 'i'}, {0x00ED, "iacute", 'i'}, {0x00EE, "icircumflex", 'i'},
    {0x00EF, "idieresis", 'i'}, {0x00F1, "ntilde", 'n'}, {0x00F2, "ograve", 'o'}, {0x00F3, "oacute", 'o'},
    {0x00F4, "ocircumflex", 'o'}, {0x00F5, "otilde", 'o'}, {0x00F6, "odieresis", 'o'}, {0x00F8, "oslash", 'o'},
    {0x00F9, "ugrave", 'u'}, {0x00FA, "uacute", 'u'}, {0x00FB, "ucircumflex", 'u'}, {0x00FC, "udieresis", 'u'},
    {0x00FD, "yacute", 'y'}, {0x00FF, "ydieresis", 'y'}, {0x0102, "Abreve", 'A'}, {0x0103, "abreve", 'a'},
    {0x0104, "Aogonek", 'A'}, {0x0105, "aogonek", 'a'}, {0x0106, "Cacute", 'C'}, {0x0107, "cacute", 'c'},
    {0x010C, "Ccaron", 'C'}, {0x010D, "ccaron", 'c'}, {0x010E, "Dcaron", 'D'}, {0x010F, "dcaron", 'd'},
    {0x0110, "Dcroat", 'D'}, {0x0111, "dcroat", 'd'}, {0x0118, "Eogonek", 'E'}, {0x0119, "eogonek", 'e'},
    {0x011A, "Ecaron", 'E'}, {0x011B, "ecaron", 'e'}, {0x011E, "Gbreve", 'G'}, {0x011F, "gbreve", 'g'},
    {0x0130, "Idotaccent", 'I'}, {0x0131, "dotlessi", 'i'}, {0x0139, "Lacute", 'L'}, {0x013A, "lacute", 'l'},
    {0x013D, "Lcaron", 'L'}, {0x013E, "lcaron", 'l'}, {0x0141, "Lslash", 'L'}, {0x0142, "lslash", 'l'},
    {0x0143, "Nacute", 'N'}, {0x0144, "nacute", 'n'}, {0x0147, "Ncaron", 'N'}, {0x0148, "ncaron", 'n'},
    {0x0150, "Ohungarumlaut", 'O'}, {0x0151, "ohungarumlaut", 'o'}, {0x0152, "OE", 'W'}, {0x0153, "oe", 'm'},
    {0x0154, "Racute", 'R'}, {0x0155, "racute", 'r'}, {0x0158, "Rcaron", 'R'}, {0x0159, "rcaron", 'r'},
    {0x015A, "Sacute", 'S'}, {0x015B, "sacute", 's'}, {0x015E, "Scedilla", 'S'}, {0x015F, "scedilla", 's'},
    {0x0160, "Scaron", 'S'}, {0x0161, "scaron", 's'}, {0x0162, "Tcommaaccent", 'T'}, {0x0163, "tcommaaccent", 't'},
    {0x0164, "Tcaron", 'T'}, {0x0165, "tcaron", 't'}, {0x016E, "Uring", 'U'}, {0x016F, "uring", 'u'},
    {0x0170, "Uhungarumlaut", 'U'}, {0x0171, "uhungarumlaut", 'u'}, {0x0178, "Ydieresis", 'Y'},
    {0x0179, "Zacute", 'Z'}, {0x017A, "zacute", 'z'}, {0x017B, "Zdotaccent", 'Z'}, {0x017C, "zdotaccent", 'z'},
    {0x017D, "Zcaron", 'Z'}, {0x017E, "zcaron", 'z'}, {0x20AC, "Euro", 'C'},
};

// Greek letters (αn, β, εα, σH ... in gear tables and formulas) from the standard Symbol font:
// its letter for each and its width in thousandths.
struct GreekGlyph {
    char32_t code;
    char letter;
    int width;
};
const GreekGlyph kGreek[] = {
    {0x03B1, 'a', 631}, {0x03B2, 'b', 549}, {0x03B3, 'g', 411}, {0x03B4, 'd', 494}, {0x03B5, 'e', 439},
    {0x03B6, 'z', 494}, {0x03B7, 'h', 603}, {0x03B8, 'q', 521}, {0x03B9, 'i', 329}, {0x03BA, 'k', 549},
    {0x03BB, 'l', 549}, {0x03BC, 'm', 576}, {0x03BD, 'n', 521}, {0x03BE, 'x', 493}, {0x03BF, 'o', 549},
    {0x03C0, 'p', 549}, {0x03C1, 'r', 549}, {0x03C3, 's', 603}, {0x03C4, 't', 439}, {0x03C5, 'u', 576},
    {0x03C6, 'f', 521}, {0x03C7, 'c', 549}, {0x03C8, 'y', 686}, {0x03C9, 'w', 686}, {0x0391, 'A', 722},
    {0x0392, 'B', 667}, {0x0393, 'G', 603}, {0x0394, 'D', 612}, {0x0395, 'E', 611}, {0x0396, 'Z', 611},
    {0x0397, 'H', 722}, {0x0398, 'Q', 741}, {0x0399, 'I', 333}, {0x039A, 'K', 722}, {0x039B, 'L', 686},
    {0x039C, 'M', 889}, {0x039D, 'N', 722}, {0x039E, 'X', 645}, {0x039F, 'O', 722}, {0x03A0, 'P', 768},
    {0x03A1, 'R', 556}, {0x03A3, 'S', 592}, {0x03A4, 'T', 611}, {0x03A5, 'U', 690}, {0x03A6, 'F', 763},
    {0x03A7, 'C', 722}, {0x03A8, 'Y', 795}, {0x03A9, 'W', 768},
    // Signs of formulas: the root, square to, minus.
    {0x221A, '\xD6', 549}, {0x22A5, '^', 658}, {0x2212, '-', 549},
};

const GreekGlyph* greekOf(char32_t code) {
    for (const GreekGlyph& glyph : kGreek) {
        if (glyph.code == code) {
            return &glyph;
        }
    }
    return nullptr;
}

// A text cut where it changes between Helvetica and Symbol (Greek).
std::vector<std::pair<bool, std::string>> fontRuns(const std::string& text) {
    std::vector<std::pair<bool, std::string>> runs;
    std::size_t at = 0;
    while (at < text.size()) {
        const unsigned char lead = static_cast<unsigned char>(text[at]);
        const std::size_t length = lead < 0x80 ? 1 : lead < 0xE0 ? 2 : lead < 0xF0 ? 3 : 4;
        const std::string piece = text.substr(at, length);
        at += length;
        const auto codes = codePoints(piece);
        const GreekGlyph* greek = codes.empty() ? nullptr : greekOf(codes.front());
        const bool symbol = greek != nullptr;
        const std::string part = symbol ? std::string(1, greek->letter) : piece;
        if (runs.empty() || runs.back().first != symbol) {
            runs.push_back({symbol, part});
        } else {
            runs.back().second += part;
        }
    }
    return runs;
}

const Glyph* glyphOf(char32_t code) {
    for (const Glyph& glyph : kGlyphs) {
        if (glyph.code == code) {
            return &glyph;
        }
    }
    return nullptr;
}

// One code page of the PDF's font: ASCII as it is, the other letters at 128 and on in the
// order they are met. Text that needs more than 128 others gets '?' for the rest.
class CodePage {
public:
    std::string encode(const std::string& text) {
        std::string out;
        for (const char32_t code : codePoints(text)) {
            if (code >= 32 && code < 127) {
                out += static_cast<char>(code);
                continue;
            }
            const Glyph* glyph = glyphOf(code);
            if (glyph == nullptr) {
                out += '?';
                continue;
            }
            auto at = m_codes.find(glyph->name);
            if (at == m_codes.end()) {
                if (m_names.size() >= 128) {
                    out += '?';
                    continue;
                }
                at = m_codes.emplace(glyph->name, static_cast<int>(128 + m_names.size())).first;
                m_names.push_back(glyph->name);
            }
            out += static_cast<char>(at->second);
        }
        return out;
    }
    const std::vector<std::string>& names() const { return m_names; }

private:
    std::map<std::string, int> m_codes;
    std::vector<std::string> m_names;
};

double helveticaWidth(const std::string& text) {
    double sum = 0.0;
    for (const char32_t code : codePoints(text)) {
        if (const GreekGlyph* greek = greekOf(code)) {
            sum += greek->width;
            continue;
        }
        char base = '?';
        if (code >= 32 && code < 127) {
            base = static_cast<char>(code);
        } else if (const Glyph* glyph = glyphOf(code)) {
            base = glyph->base;
        }
        sum += kHelvetica[static_cast<unsigned char>(base) - 32];
    }
    return sum / 1000.0;
}

std::string pdfString(const std::string& bytes) {
    std::string out = "(";
    for (const char c : bytes) {
        if (c == '(' || c == ')' || c == '\\') {
            out += '\\';
            out += c;
        } else if (static_cast<unsigned char>(c) >= 128) {
            char octal[8];
            std::snprintf(octal, sizeof octal, "\\%03o", static_cast<unsigned char>(c));
            out += octal;
        } else {
            out += c;
        }
    }
    return out + ")";
}

}  // namespace

// Bytes from base64 (whitespace and padding skipped).
std::string fromBase64(const std::string& text) {
    static const std::string letters = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    unsigned value = 0;
    int bits = 0;
    for (const char c : text) {
        const auto at = letters.find(c);
        if (at == std::string::npos) {
            continue;
        }
        value = (value << 6) | static_cast<unsigned>(at);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out += static_cast<char>((value >> bits) & 0xFF);
        }
    }
    return out;
}

std::string drawingSvg(const SheetPicture& picture) {
    const DrawingStyle& style = picture.style;
    const double H = picture.height;
    std::ostringstream out;
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << number(picture.width) << "mm\" height=\""
        << number(H) << "mm\" viewBox=\"0 0 " << number(picture.width) << ' ' << number(H) << "\">\n"
        << "<rect x=\"0\" y=\"0\" width=\"" << number(picture.width) << "\" height=\"" << number(H)
        << "\" fill=\"white\"/>\n"
        << "<g fill=\"none\" stroke=\"black\" stroke-linecap=\"round\" stroke-linejoin=\"round\">\n";
    const auto stroke = [&](const Item& item) {
        const Pen pen = item.pen;
        std::string attributes = " stroke-width=\"" + number(item.width > 0.0 ? item.width : penWidth(style, pen)) + "\"";
        if (item.colour >= 0) {
            attributes += " stroke=\"" + hexColour(item.colour) + "\"";
        }
        const auto dashes = dashesOf(style, pen);
        if (!dashes.empty()) {
            attributes += " stroke-linecap=\"butt\" stroke-dasharray=\"";
            for (std::size_t i = 0; i < dashes.size(); ++i) {
                attributes += (i > 0 ? " " : "") + number(dashes[i]);
            }
            attributes += "\"";
        }
        return attributes;
    };
    const auto point = [&](const std::array<double, 2>& p) { return number(p[0]) + "," + number(H - p[1]); };
    for (const Item& item : picture.items) {
        if (!item.printed) {
            continue;
        }
        switch (item.kind) {
            case Item::Kind::Line:
                out << "<line x1=\"" << number(item.points[0][0]) << "\" y1=\"" << number(H - item.points[0][1])
                    << "\" x2=\"" << number(item.points[1][0]) << "\" y2=\"" << number(H - item.points[1][1]) << "\""
                    << stroke(item) << "/>\n";
                break;
            case Item::Kind::Polyline: {
                out << "<polyline points=\"";
                for (std::size_t i = 0; i < item.points.size(); ++i) {
                    out << (i > 0 ? " " : "") << point(item.points[i]);
                }
                out << "\"" << stroke(item) << (item.filled ? " fill=\"" + hexColour(item.colour) + "\"" : std::string()) << "/>\n";
                break;
            }
            case Item::Kind::Circle:
                out << "<circle cx=\"" << number(item.centre[0]) << "\" cy=\"" << number(H - item.centre[1])
                    << "\" r=\"" << number(item.radius) << "\"" << stroke(item) << "/>\n";
                break;
            case Item::Kind::Arc: {
                // Counter-clockwise on the paper is clockwise once y points down.
                const std::array<double, 2> a{item.centre[0] + item.radius * std::cos(item.from),
                                              item.centre[1] + item.radius * std::sin(item.from)};
                const std::array<double, 2> b{item.centre[0] + item.radius * std::cos(item.to),
                                              item.centre[1] + item.radius * std::sin(item.to)};
                const bool large = item.to - item.from > kPi;
                out << "<path d=\"M " << point(a) << " A " << number(item.radius) << ' ' << number(item.radius) << " 0 "
                    << (large ? 1 : 0) << " 0 " << point(b) << "\"" << stroke(item) << "/>\n";
                break;
            }
            case Item::Kind::Text: {
                const char* anchor = item.align == 1 ? "middle" : item.align == 2 ? "end" : "start";
                // Cap height is about 0.7 of the font size: lift or drop by it for middle and top.
                double dy = 0.0;
                if (item.valign == 1) {
                    dy = item.height / 2.0;
                } else if (item.valign == 2) {
                    dy = item.height;
                }
                const double x = item.points[0][0], y = H - item.points[0][1];
                out << "<text x=\"" << number(x) << "\" y=\"" << number(y) << "\" dy=\"" << number(dy)
                    << "\" font-size=\"" << number(item.height / 0.7) << "\" font-family=\"" << style.font
                    << ", 'DejaVu Sans', Arial, sans-serif\" fill=\"black\" stroke=\"none\" text-anchor=\"" << anchor << "\"";
                if (std::abs(item.angle) > 1e-9) {
                    out << " transform=\"rotate(" << number(-item.angle) << ' ' << number(x) << ' ' << number(y) << ")\"";
                }
                out << ">" << xmlEscaped(item.text) << "</text>\n";
                break;
            }
            case Item::Kind::Image: {
                if (item.points.size() < 2 || item.text.empty()) {
                    break;
                }
                const double x = item.points[0][0], y = H - item.points[1][1];
                out << "<image x=\"" << number(x) << "\" y=\"" << number(y) << "\" width=\""
                    << number(item.points[1][0] - item.points[0][0]) << "\" height=\"" << number(item.points[1][1] - item.points[0][1])
                    << "\" preserveAspectRatio=\"none\" href=\"data:image/png;base64," << item.text << "\"/>\n";
                break;
            }
        }
    }
    out << "</g>\n</svg>\n";
    return out.str();
}

std::string drawingDxf(const SheetPicture& picture) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);
    const auto group = [&](int code, const auto& value) { out << code << '\n' << value << '\n'; };
    // Layers and the line types they are drawn in.
    struct Layer {
        std::string name;
        const char* type;
        int colour;
    };
    std::vector<Layer> layers = {{"0", "CONTINUOUS", 7},        {"VISIBLE", "CONTINUOUS", 7}, {"HIDDEN", "HIDDEN", 8},
                                 {"TANGENT", "CONTINUOUS", 9}, {"CENTER", "CENTER", 1},      {"FRAME", "CONTINUOUS", 7},
                                 {"TITLE", "CONTINUOUS", 7},   {"TEXT", "CONTINUOUS", 7},    {"VIEWS", "CONTINUOUS", 8},
                                 {"DIMENSIONS", "CONTINUOUS", 3}};
    for (const Item& item : picture.items) {
        if (std::none_of(layers.begin(), layers.end(), [&](const Layer& layer) { return layer.name == item.layer; })) {
            layers.push_back({item.layer, "CONTINUOUS", 7});
        }
    }
    group(0, "SECTION");
    group(2, "HEADER");
    group(9, "$ACADVER");
    group(1, "AC1009");
    group(9, "$INSUNITS");
    group(70, 4);
    group(9, "$EXTMIN");
    group(10, 0.0);
    group(20, 0.0);
    group(9, "$EXTMAX");
    group(10, picture.width);
    group(20, picture.height);
    group(9, "$LTSCALE");
    group(40, 1.0);
    group(0, "ENDSEC");
    group(0, "SECTION");
    group(2, "TABLES");
    group(0, "TABLE");
    group(2, "LTYPE");
    group(70, 4);
    const auto lineType = [&](const char* name, const char* description, const std::vector<double>& pattern) {
        group(0, "LTYPE");
        group(2, name);
        group(70, 0);
        group(3, description);
        group(72, 65);
        group(73, static_cast<int>(pattern.size()));
        double total = 0.0;
        for (const double part : pattern) {
            total += std::abs(part);
        }
        group(40, total);
        for (const double part : pattern) {
            group(49, part);
        }
    };
    const DrawingStyle& style = picture.style;
    lineType("CONTINUOUS", "Solid line", {});
    lineType("HIDDEN", "Hidden __ __ __", {style.hiddenDash[0], -style.hiddenDash[1]});
    lineType("CENTER", "Center ____ _ ____", {style.centreDash[0], -style.centreDash[1], style.centreDash[2], -style.centreDash[3]});
    lineType("PHANTOM", "Phantom ____ _ _ ____",
             {style.centreDash[0], -style.centreDash[1], style.centreDash[2], -style.centreDash[1], style.centreDash[2], -style.centreDash[3]});
    group(0, "ENDTAB");
    group(0, "TABLE");
    group(2, "LAYER");
    group(70, static_cast<int>(layers.size()));
    for (const Layer& layer : layers) {
        group(0, "LAYER");
        group(2, layer.name);
        group(70, 0);
        group(62, layer.colour);
        group(6, layer.type);
    }
    group(0, "ENDTAB");
    group(0, "TABLE");
    group(2, "STYLE");
    group(70, 1);
    group(0, "STYLE");
    group(2, "STANDARD");
    group(70, 0);
    group(40, 0.0);
    group(41, 1.0);
    group(50, 0.0);
    group(71, 0);
    group(42, 3.5);
    group(3, "txt");
    group(4, "");
    group(0, "ENDTAB");
    group(0, "ENDSEC");
    group(0, "SECTION");
    group(2, "ENTITIES");
    // Letters past ASCII as \U+XXXX, which CAD programs read in any code page.
    const auto dxfText = [](const std::string& text) {
        std::string result;
        for (const char32_t code : codePoints(text)) {
            if (code < 128) {
                result += static_cast<char>(code);
            } else if (code == 0x2300 || code == 0x2205) {
                result += "%%c";  // the diameter sign, as every CAD program writes it
            } else if (code == 0x00B0) {
                result += "%%d";
            } else if (code == 0x00B1) {
                result += "%%p";
            } else {
                char escape[16];
                std::snprintf(escape, sizeof escape, "\\U+%04X", static_cast<unsigned>(code));
                result += escape;
            }
        }
        return result;
    };
    const auto typeOf = [](Pen pen) -> const char* {
        return pen == Pen::Hidden ? "HIDDEN" : pen == Pen::Centre ? "CENTER" : pen == Pen::Phantom ? "PHANTOM" : nullptr;
    };
    for (const Item& item : picture.items) {
        if (!item.printed) {
            continue;
        }
        const char* type = typeOf(item.pen);
        const auto common = [&](const char* entity) {
            group(0, entity);
            group(8, item.layer);
            if (item.colour >= 0) {
                group(62, aciOf(item.colour));
            }
            if (type != nullptr && item.layer != "HIDDEN" && item.layer != "CENTER") {
                group(6, type);
            }
        };
        switch (item.kind) {
            case Item::Kind::Line:
                common("LINE");
                group(10, item.points[0][0]);
                group(20, item.points[0][1]);
                group(30, 0.0);
                group(11, item.points[1][0]);
                group(21, item.points[1][1]);
                group(31, 0.0);
                break;
            case Item::Kind::Polyline:
                if (item.filled && item.points.size() >= 3 && item.points.size() <= 5) {
                    // A filled arrowhead: a SOLID of its three corners (the fourth repeats the third).
                    common("SOLID");
                    const auto& p = item.points;
                    const std::array<double, 2> corners[4] = {p[0], p[1], p[2], p[2]};
                    for (int k = 0; k < 4; ++k) {
                        group(10 + k, corners[k][0]);
                        group(20 + k, corners[k][1]);
                        group(30 + k, 0.0);
                    }
                    break;
                }
                common("POLYLINE");
                group(66, 1);
                group(10, 0.0);
                group(20, 0.0);
                group(30, 0.0);
                group(70, 0);
                for (const auto& p : item.points) {
                    group(0, "VERTEX");
                    group(8, item.layer);
                    group(10, p[0]);
                    group(20, p[1]);
                    group(30, 0.0);
                }
                group(0, "SEQEND");
                group(8, item.layer);
                break;
            case Item::Kind::Circle:
                common("CIRCLE");
                group(10, item.centre[0]);
                group(20, item.centre[1]);
                group(30, 0.0);
                group(40, item.radius);
                break;
            case Item::Kind::Arc: {
                common("ARC");
                group(10, item.centre[0]);
                group(20, item.centre[1]);
                group(30, 0.0);
                group(40, item.radius);
                const auto degrees = [](double radians) {
                    double angle = std::fmod(radians * 180.0 / kPi, 360.0);
                    return angle < 0.0 ? angle + 360.0 : angle;
                };
                group(50, degrees(item.from));
                group(51, degrees(item.to));
                break;
            }
            case Item::Kind::Image:
                break;  // a DXF has no pictures of its own; the logo's box is drawn
            case Item::Kind::Text: {
                common("TEXT");
                group(10, item.points[0][0]);
                group(20, item.points[0][1]);
                group(30, 0.0);
                group(40, item.height);
                group(1, dxfText(item.text));
                if (std::abs(item.angle) > 1e-9) {
                    group(50, item.angle);
                }
                const int vertical = item.valign == 1 ? 2 : item.valign == 2 ? 3 : 0;
                if (item.align != 0 || vertical != 0) {
                    group(72, item.align);
                    group(11, item.points[0][0]);
                    group(21, item.points[0][1]);
                    group(31, 0.0);
                    group(73, vertical);
                }
                break;
            }
        }
    }
    group(0, "ENDSEC");
    group(0, "EOF");
    return out.str();
}

std::string drawingPdf(const std::vector<SheetPicture>& pictures) {
    const double toPoints = 72.0 / 25.4;
    CodePage page;
    std::vector<std::string> contents;
    struct Placed {
        std::size_t sheet;
        std::string name;
        const Item* item;
    };
    std::vector<Placed> images;
    for (const SheetPicture& picture : pictures) {
        const DrawingStyle& style = picture.style;
        std::ostringstream out;
        out << std::fixed << std::setprecision(4);
        // Millimetres from here on.
        out << number(toPoints) << " 0 0 " << number(toPoints) << " 0 0 cm\n1 J 1 j 0 G 0 g\n";
        Pen current = Pen::Text;
        int colour = -2;
        double width = -1.0;
        bool first = true;
        const auto paint = [&](int wanted) {
            if (wanted == colour) {
                return;
            }
            colour = wanted;
            const double r = wanted < 0 ? 0.0 : ((wanted >> 16) & 0xFF) / 255.0, g = wanted < 0 ? 0.0 : ((wanted >> 8) & 0xFF) / 255.0,
                         b = wanted < 0 ? 0.0 : (wanted & 0xFF) / 255.0;
            out << number(r) << ' ' << number(g) << ' ' << number(b) << " RG " << number(r) << ' ' << number(g) << ' ' << number(b)
                << " rg\n";
        };
        const auto use = [&](const Item& item) {
            const Pen pen = item.pen;
            paint(item.colour);
            const double wanted = item.width > 0.0 ? item.width : penWidth(style, pen);
            if (!first && pen == current && wanted == width) {
                return;
            }
            first = false;
            current = pen;
            width = wanted;
            out << number(wanted) << " w\n";
            const auto dashes = dashesOf(style, pen);
            out << '[';
            for (std::size_t i = 0; i < dashes.size(); ++i) {
                out << (i > 0 ? " " : "") << number(dashes[i]);
            }
            out << "] 0 d\n" << (dashes.empty() ? "1 J\n" : "0 J\n");
        };
        const auto path = [&](const std::vector<std::array<double, 2>>& points) {
            for (std::size_t i = 0; i < points.size(); ++i) {
                out << number(points[i][0]) << ' ' << number(points[i][1]) << (i == 0 ? " m\n" : " l\n");
            }
            out << "S\n";
        };
        for (const Item& item : picture.items) {
            if (item.kind == Item::Kind::Text || !item.printed) {
                continue;
            }
            if (item.kind == Item::Kind::Image) {
                // Painted from its pixels, an XObject of the page's own.
                if (item.points.size() >= 2 && !item.image.empty() && item.pixels[0] > 0 && item.pixels[1] > 0) {
                    const std::string name = "Im" + std::to_string(images.size());
                    images.push_back({contents.size(), name, &item});
                    out << "q " << number(item.points[1][0] - item.points[0][0]) << " 0 0 "
                        << number(item.points[1][1] - item.points[0][1]) << ' ' << number(item.points[0][0]) << ' '
                        << number(item.points[0][1]) << " cm /" << name << " Do Q\n";
                }
                continue;
            }
            use(item);
            switch (item.kind) {
                case Item::Kind::Line:
                case Item::Kind::Polyline:
                    if (item.filled) {
                        for (std::size_t i = 0; i < item.points.size(); ++i) {
                            out << number(item.points[i][0]) << ' ' << number(item.points[i][1]) << (i == 0 ? " m\n" : " l\n");
                        }
                        out << "h B\n";
                    } else {
                        path(item.points);
                    }
                    break;
                case Item::Kind::Arc:
                case Item::Kind::Circle: {
                    // Bezier curves of at most a quarter turn each.
                    const double sweep = item.to - item.from;
                    const int parts = std::max(1, static_cast<int>(std::ceil(sweep / (kPi / 2.0) - 1e-9)));
                    const double step = sweep / parts, k = 4.0 / 3.0 * std::tan(step / 4.0);
                    const double cx = item.centre[0], cy = item.centre[1], r = item.radius;
                    out << number(cx + r * std::cos(item.from)) << ' ' << number(cy + r * std::sin(item.from)) << " m\n";
                    for (int i = 0; i < parts; ++i) {
                        const double a = item.from + i * step, b = a + step;
                        out << number(cx + r * (std::cos(a) - k * std::sin(a))) << ' '
                            << number(cy + r * (std::sin(a) + k * std::cos(a))) << ' '
                            << number(cx + r * (std::cos(b) + k * std::sin(b))) << ' '
                            << number(cy + r * (std::sin(b) - k * std::cos(b))) << ' ' << number(cx + r * std::cos(b))
                            << ' ' << number(cy + r * std::sin(b)) << " c\n";
                    }
                    out << "S\n";
                    break;
                }
                case Item::Kind::Text:
                case Item::Kind::Image:
                    break;
            }
        }
        // Lettering: the font size is the height over the cap height of Helvetica (0.718).
        for (const Item& item : picture.items) {
            if (item.kind != Item::Kind::Text || item.text.empty() || !item.printed) {
                continue;
            }
            paint(item.colour);
            const double size = item.height / 0.718;
            const double width = helveticaWidth(item.text) * size;
            double dx = item.align == 1 ? -width / 2.0 : item.align == 2 ? -width : 0.0;
            double dy = item.valign == 1 ? -item.height / 2.0 : item.valign == 2 ? -item.height : 0.0;
            const double a = item.angle * kPi / 180.0, c = std::cos(a), s = std::sin(a);
            const double x = item.points[0][0] + dx * c - dy * s, y = item.points[0][1] + dx * s + dy * c;
            out << "BT " << number(c) << ' ' << number(s) << ' ' << number(-s) << ' ' << number(c) << ' ' << number(x)
                << ' ' << number(y) << " Tm";
            for (const auto& [symbol, run] : fontRuns(item.text)) {
                out << (symbol ? " /F2 " : " /F1 ") << number(size) << " Tf "
                    << pdfString(symbol ? run : page.encode(run)) << " Tj";
            }
            out << " ET\n";
        }
        contents.push_back(out.str());
    }
    // The objects: catalog, pages, the font, then a page and its content for each sheet.
    std::vector<std::string> objects;
    objects.push_back("<< /Type /Catalog /Pages 2 0 R >>");
    std::string kids;
    for (std::size_t i = 0; i < pictures.size(); ++i) {
        kids += std::to_string(4 + 2 * i) + " 0 R ";
    }
    objects.push_back("<< /Type /Pages /Kids [" + kids + "] /Count " + std::to_string(pictures.size()) + " >>");
    std::string differences;
    for (std::size_t i = 0; i < page.names().size(); ++i) {
        differences += (i == 0 ? "128 /" : " /") + page.names()[i];
    }
    objects.push_back("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding << /Type /Encoding "
                      "/BaseEncoding /WinAnsiEncoding" +
                      (differences.empty() ? std::string() : " /Differences [" + differences + "]") + " >> >>");
    // The pictures go after the pages: page i is object 4 + 2i, the pictures from 4 + 2n on.
    const std::size_t firstImage = 4 + 2 * pictures.size();
    // The Symbol font for Greek letters goes last, after the pictures.
    const std::size_t symbolFont = firstImage + images.size();
    for (std::size_t i = 0; i < pictures.size(); ++i) {
        std::string xobjects;
        for (std::size_t k = 0; k < images.size(); ++k) {
            if (images[k].sheet == i) {
                xobjects += "/" + images[k].name + " " + std::to_string(firstImage + k) + " 0 R ";
            }
        }
        objects.push_back("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 " + number(pictures[i].width * toPoints) + " " +
                          number(pictures[i].height * toPoints) + "] /Resources << /Font << /F1 3 0 R /F2 " + std::to_string(symbolFont) + " 0 R >>" +
                          (xobjects.empty() ? std::string() : " /XObject << " + xobjects + ">>") + " >> /Contents " +
                          std::to_string(5 + 2 * i) + " 0 R >>");
        objects.push_back("<< /Length " + std::to_string(contents[i].size()) + " >>\nstream\n" + contents[i] + "endstream");
    }
    for (const Placed& placed : images) {
        const std::string rgb = fromBase64(placed.item->image);
        objects.push_back("<< /Type /XObject /Subtype /Image /Width " + std::to_string(placed.item->pixels[0]) + " /Height " +
                          std::to_string(placed.item->pixels[1]) + " /ColorSpace /DeviceRGB /BitsPerComponent 8 /Length " +
                          std::to_string(rgb.size()) + " >>\nstream\n" + rgb + "\nendstream");
    }
    objects.push_back("<< /Type /Font /Subtype /Type1 /BaseFont /Symbol >>");
    std::string file = "%PDF-1.4\n%\xE2\xE3\xCF\xD3\n";
    std::vector<std::size_t> offsets;
    for (std::size_t i = 0; i < objects.size(); ++i) {
        offsets.push_back(file.size());
        file += std::to_string(i + 1) + " 0 obj\n" + objects[i] + "\nendobj\n";
    }
    const std::size_t table = file.size();
    file += "xref\n0 " + std::to_string(objects.size() + 1) + "\n0000000000 65535 f \n";
    for (const std::size_t offset : offsets) {
        char entry[24];
        std::snprintf(entry, sizeof entry, "%010zu 00000 n \n", offset);
        file += entry;
    }
    file += "trailer\n<< /Size " + std::to_string(objects.size() + 1) + " /Root 1 0 R >>\nstartxref\n" +
            std::to_string(table) + "\n%%EOF\n";
    return file;
}

namespace {

std::filesystem::path pathOf(const std::string& text) {
    return std::filesystem::path(std::u8string(text.begin(), text.end()));
}

std::string textOf(const std::filesystem::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

// A word of a command line, quoted for the system's shell.
std::string quoted(const std::string& word) {
#ifdef _WIN32
    return "\"" + word + "\"";
#else
    std::string out = "'";
    for (const char c : word) {
        out += c == '\'' ? std::string("'\\''") : std::string(1, c);
    }
    return out + "'";
#endif
}

int runCommand(const std::vector<std::string>& words) {
    std::string command;
    for (const std::string& word : words) {
        command += (command.empty() ? "" : " ") + quoted(word);
    }
#ifdef _WIN32
    command = "\"" + command + "\"";  // cmd.exe takes off the outer quotes
    // Paths may hold any letters: the command goes as UTF-16.
    return _wsystem(pathOf(command).wstring().c_str());
#else
    command += " >/dev/null 2>&1";
    return std::system(command.c_str());
#endif
}

std::string lowerName(const std::filesystem::path& path) {
    std::string name = textOf(path.filename());
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return name;
}

}  // namespace

namespace {
std::string findConverter(const std::vector<const char*>& programs);
}

std::string dwgConverter() { return findConverter({"ODAFileConverter", "dxf2dwg"}); }
std::string dwgReader() { return findConverter({"ODAFileConverter", "dwg2dxf"}); }

namespace {
std::string findConverter(const std::vector<const char*>& programs) {
    if (const char* own = std::getenv("CTRL3D_DWG_CONVERTER"); own != nullptr && *own != '\0') {
        return own;
    }
    std::error_code ignored;
    std::vector<std::filesystem::path> places;
    // Where the ODA File Converter is installed: a folder of its own per version.
    for (const char* root : {"C:/Program Files/ODA", "C:/Program Files (x86)/ODA", "/opt", "/usr/local", "/Applications"}) {
        if (!std::filesystem::is_directory(root, ignored)) {
            continue;
        }
        for (const auto& entry : std::filesystem::directory_iterator(root, ignored)) {
            const std::string name = lowerName(entry.path());
            if (name.rfind("odafileconverter", 0) == 0) {
                places.push_back(entry.path() / "ODAFileConverter.exe");
                places.push_back(entry.path() / "ODAFileConverter");
                places.push_back(entry.path() / "Contents" / "MacOS" / "ODAFileConverter");
            }
        }
    }
    // On the PATH: ODAFileConverter, then dxf2dwg.
    if (const char* path = std::getenv("PATH"); path != nullptr) {
#ifdef _WIN32
        const char separator = ';';
#else
        const char separator = ':';
#endif
        std::string all = path;
        std::size_t start = 0;
        for (const char* program : programs) {
            start = 0;
            while (start <= all.size()) {
                const std::size_t end = all.find(separator, start);
                const std::string folder = all.substr(start, end == std::string::npos ? std::string::npos : end - start);
                if (!folder.empty()) {
                    places.push_back(pathOf(folder) / program);
                    places.push_back(pathOf(folder) / (std::string(program) + ".exe"));
                }
                if (end == std::string::npos) {
                    break;
                }
                start = end + 1;
            }
        }
    }
    for (const auto& place : places) {
        if (std::filesystem::is_regular_file(place, ignored)) {
            return textOf(place);
        }
    }
    return {};
}

}  // namespace

bool dwgToDxf(const std::string& dwg, const std::string& dxf, std::string& error, const std::string& converter) {
    const std::string program = converter.empty() ? dwgReader() : converter;
    if (program.empty()) {
        error = "DWG needs a converter: install the free ODA File Converter (or LibreDWG's dwg2dxf) or name it in "
                "CTRL3D_DWG_CONVERTER, or save the drawing as a DXF";
        return false;
    }
    std::error_code failed;
    std::random_device seed;
    const std::filesystem::path work =
        std::filesystem::temp_directory_path(failed) / ("ctrl3d-dwg-" + std::to_string(seed()) + std::to_string(seed()));
    const std::filesystem::path in = work / "in", out = work / "out";
    std::filesystem::create_directories(in, failed);
    std::filesystem::create_directories(out, failed);
    if (failed) {
        error = "no room to convert the DWG: " + failed.message();
        return false;
    }
    const auto cleanUp = [&] {
        std::error_code ignored;
        std::filesystem::remove_all(work, ignored);
    };
    const std::filesystem::path copy = in / "drawing.dwg", made = out / "drawing.dxf";
    std::filesystem::copy_file(pathOf(dwg), copy, std::filesystem::copy_options::overwrite_existing, failed);
    if (failed) {
        cleanUp();
        error = "cannot read " + dwg;
        return false;
    }
    const std::string name = lowerName(pathOf(program));
    int status = 0;
    if (name.find("odafileconverter") != std::string::npos) {
        status = runCommand({program, textOf(in), textOf(out), "ACAD2018", "DXF", "0", "1", "*.DWG"});
    } else if (name.find("dwg2dxf") != std::string::npos) {
        status = runCommand({program, "-y", "-o", textOf(made), textOf(copy)});
    } else {
        status = runCommand({program, textOf(copy), textOf(made)});
    }
    std::error_code ignored;
    if (!std::filesystem::is_regular_file(made, ignored) || std::filesystem::file_size(made, ignored) == 0) {
        cleanUp();
        error = "the converter (" + program + ") made no DXF" + (status != 0 ? " (it ended with " + std::to_string(status) + ")" : "");
        return false;
    }
    std::filesystem::copy_file(made, pathOf(dxf), std::filesystem::copy_options::overwrite_existing, failed);
    cleanUp();
    if (failed) {
        error = "the DXF could not be put in its place: " + failed.message();
        return false;
    }
    return true;
}

bool writeDwg(const SheetPicture& picture, const std::string& path, std::string& error, const std::string& converter) {
    const std::string program = converter.empty() ? dwgConverter() : converter;
    if (program.empty()) {
        error = "DWG needs a converter: install the free ODA File Converter (or LibreDWG's dxf2dwg) or name it in "
                "CTRL3D_DWG_CONVERTER; DXF opens in every CAD program as it is";
        return false;
    }
    std::error_code failed;
    // A folder of its own for the DXF and what the converter makes of it.
    std::random_device seed;
    const std::filesystem::path work =
        std::filesystem::temp_directory_path(failed) / ("ctrl3d-dwg-" + std::to_string(seed()) + std::to_string(seed()));
    const std::filesystem::path in = work / "in", out = work / "out";
    std::filesystem::create_directories(in, failed);
    std::filesystem::create_directories(out, failed);
    if (failed) {
        error = "no room for the DXF to convert: " + failed.message();
        return false;
    }
    const auto cleanUp = [&] {
        std::error_code ignored;
        std::filesystem::remove_all(work, ignored);
    };
    const std::filesystem::path dxf = in / "sheet.dxf", made = out / "sheet.dwg";
    {
        std::ofstream file(dxf, std::ios::binary | std::ios::trunc);
        file << drawingDxf(picture);
        if (!file) {
            cleanUp();
            error = "the DXF to convert could not be written";
            return false;
        }
    }
    const std::string name = lowerName(pathOf(program));
    int status = 0;
    if (name.find("odafileconverter") != std::string::npos) {
        // Input folder, output folder, version, type, recurse, audit, filter.
        status = runCommand({program, textOf(in), textOf(out), "ACAD2018", "DWG", "0", "1", "*.DXF"});
    } else if (name.find("dxf2dwg") != std::string::npos) {
        status = runCommand({program, "-y", "-o", textOf(made), textOf(dxf)});
    } else {
        status = runCommand({program, textOf(dxf), textOf(made)});  // a converter of one's own: input, output
    }
    std::error_code ignored;
    if (!std::filesystem::is_regular_file(made, ignored) || std::filesystem::file_size(made, ignored) == 0) {
        cleanUp();
        error = "the converter (" + program + ") made no DWG" + (status != 0 ? " (it ended with " + std::to_string(status) + ")" : "");
        return false;
    }
    const std::filesystem::path target = pathOf(path);
    std::filesystem::remove(target, ignored);
    std::filesystem::rename(made, target, failed);
    if (failed) {
        failed.clear();
        std::filesystem::copy_file(made, target, std::filesystem::copy_options::overwrite_existing, failed);
    }
    cleanUp();
    if (failed) {
        error = "the DWG could not be put in its place: " + failed.message();
        return false;
    }
    return true;
}

bool writeDrawing(const std::vector<SheetPicture>& pictures, const std::string& path, std::string& error) {
    if (pictures.empty()) {
        error = "the drawing has no sheet";
        return false;
    }
    std::string extension;
    if (const auto dot = path.find_last_of('.'); dot != std::string::npos) {
        extension = path.substr(dot + 1);
        for (char& c : extension) {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
    }
    if (extension == "dwg") {
        return writeDwg(pictures.front(), path, error);
    }
    std::string bytes;
    if (extension == "pdf") {
        bytes = drawingPdf(pictures);
    } else if (extension == "dxf") {
        bytes = drawingDxf(pictures.front());
    } else if (extension == "svg") {
        bytes = drawingSvg(pictures.front());
    } else {
        error = "the file must end in .pdf, .dxf, .dwg or .svg";
        return false;
    }
    std::ofstream file(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary | std::ios::trunc);
    if (!file) {
        error = "the file could not be opened for writing";
        return false;
    }
    file << bytes;
    file.close();
    if (!file) {
        error = "writing the file failed";
        return false;
    }
    return true;
}

}  // namespace ctrl3d::geom
