#pragma once

// What the written calculations share: numbers as on the drawings, the texts in the language asked
// for, the frame of a report. For the sources of core alone.

#include <algorithm>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/Toolbox.h"

// tools/i18n.py finds the texts by this and by the calls of the Writers.
#ifndef QT_TRANSLATE_NOOP
#define QT_TRANSLATE_NOOP(context, text) text
#endif

namespace ctrl3d::core {

// More texts for jointNote and nameJoint, of the hall's checks and parts (SteelStudies.cpp).
const std::vector<const char*>& hallNoteTexts();
const std::vector<const char*>& hallNameTexts();

namespace writing {

// 12,5 as on the drawings (ISO 80000-1).
inline std::string num(double value, int decimals = 1) {
    char out[48];
    std::snprintf(out, sizeof out, "%.*f", decimals, value);
    std::string text = out;
    std::replace(text.begin(), text.end(), '.', ',');
    return text == "-0" || text == "-0,0" || text == "-0,00" ? text.substr(1) : text;
}
// A given size: no more decimals than it has.
inline std::string given(double value) {
    std::string text = num(value, 2);
    while (text.back() == '0') text.pop_back();
    if (text.back() == ',') text.pop_back();
    return text;
}

inline std::string fill(std::string text, const std::vector<std::string>& with) {
    for (std::size_t i = with.size(); i-- > 0;) {
        const std::string mark = "%" + std::to_string(i + 1);
        if (const auto at = text.find(mark); at != std::string::npos) text.replace(at, mark.size(), with[i]);
    }
    return text;
}

inline std::string nameOf(ToolboxKind kind, const std::string& size) { return toolboxDesignation(Standard::Iso, kind, size, 0.0); }

// With a capital: Latin letters of the languages the window speaks.
inline std::string capital(std::string text) {
    if (text.empty()) return text;
    const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
    if (text[0] >= 'a' && text[0] <= 'z') {
        text[0] = static_cast<char>(text[0] - 'a' + 'A');
    } else if (text.size() > 1 && byte(0) >= 0xC3 && byte(0) <= 0xC5) {
        unsigned code = (byte(0) & 0x1Fu) << 6 | (byte(1) & 0x3Fu);
        if (code >= 0xE0 && code <= 0xFE && code != 0xF7) code -= 0x20;
        else if ((code >= 0x139 && code <= 0x148) || (code >= 0x179 && code <= 0x17E)) code -= code % 2 == 0 ? 1 : 0;
        else if (code >= 0x100 && code <= 0x177) code -= code % 2;
        text[0] = static_cast<char>(0xC0 | (code >> 6));
        text[1] = static_cast<char>(0x80 | (code & 0x3F));
    }
    return text;
}

class Writer {
public:
    explicit Writer(const Translate& translate) : m_translate(translate) {}
    std::string operator()(const char* text) const { return m_translate ? m_translate(text) : std::string(text); }

private:
    const Translate& m_translate;
};

inline JointReport start(const Writer& tr, std::string subtitle) {
    JointReport out;
    out.title = tr("Joint calculation");
    out.subtitle = std::move(subtitle);
    out.checksHeading = tr("Checks");
    out.actingHeading = tr("Acting");
    out.resistanceHeading = tr("Resistance");
    out.useHeading = tr("Utilisation");
    out.clauseHeading = tr("Clause");
    out.notesHeading = tr("Notes");
    out.page = tr("Page");
    return out;
}

inline void finish(JointReport& out, const Writer& tr, const Translate& translate, double worst, const std::vector<std::string>& notes,
                   const char* standard = "Clauses without a standard are those of EN 1993-1-8.") {
    out.worst = worst;
    out.verdict = worst <= 1.0 ? tr("It carries it.") : tr("It does not carry it.");
    for (ReportSection& section : out.sections)
        for (ReportLine& line : section.lines) line.text = capital(line.text);
    for (ReportCheck& check : out.checks) check.text = capital(check.text);
    if (standard != nullptr) out.notes.push_back(tr(standard));
    for (const std::string& note : notes) out.notes.push_back(capital(jointNote(note, translate)));
}

inline ReportSection factors(const Writer& tr, bool concrete) {
    ReportSection out{tr("Partial factors (recommended values)"), {}};
    out.lines.push_back({tr("Cross-sections and buckling"), "γM0, γM1", num(1.0, 2), "", "EN 1993-1-1 6.1"});
    out.lines.push_back({tr("Bolts, welds, bearing, net sections"), "γM2", num(1.25, 2), "", "2.2"});
    if (concrete) out.lines.push_back({tr("Concrete"), "γc, γMc", num(1.5, 2), "", "EN 1992-1-1, -4"});
    return out;
}

}  // namespace writing
}  // namespace ctrl3d::core
