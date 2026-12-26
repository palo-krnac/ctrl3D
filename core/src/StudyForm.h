#pragma once

// How a SteelStudy lists its fields and writes its calculation; for the sources of core alone.

#include <string>
#include <utility>
#include <vector>

#include "ReportWriter.h"
#include "ctrl3d/core/SteelStudy.h"

namespace ctrl3d::core::writing {

class Form {
public:
    Form& group(const char* name) {
        m_group = name;
        return *this;
    }
    Form& number(const char* id, const char* label, double& at, const char* unit, double low, double high, int decimals = 1) {
        SteelField f = field(SteelField::Kind::Number, id, label);
        f.number = &at, f.unit = unit, f.low = low, f.high = high, f.decimals = decimals;
        return add(std::move(f));
    }
    Form& whole(const char* id, const char* label, int& at, int low, int high) {
        SteelField f = field(SteelField::Kind::Whole, id, label);
        f.whole = &at, f.low = low, f.high = high;
        return add(std::move(f));
    }
    Form& flag(const char* id, const char* label, bool& at) {
        SteelField f = field(SteelField::Kind::Flag, id, label);
        f.flag = &at;
        return add(std::move(f));
    }
    Form& choice(const char* id, const char* label, int& at, std::vector<std::pair<std::string, const char*>> choices) {
        SteelField f = field(SteelField::Kind::Choice, id, label);
        f.whole = &at, f.choices = std::move(choices);
        return add(std::move(f));
    }
    Form& profile(const char* id, const char* label, ToolboxKind& kind, std::string& size, std::vector<ToolboxKind> kinds) {
        SteelField f = field(SteelField::Kind::Profile, id, label);
        f.profile = &kind, f.text = &size, f.kinds = std::move(kinds);
        return add(std::move(f));
    }
    Form& text(const char* id, const char* label, std::string& at, std::vector<std::string> options) {
        SteelField f = field(SteelField::Kind::Text, id, label);
        f.text = &at, f.options = std::move(options);
        return add(std::move(f));
    }
    Form& numbers(const char* id, const char* label, std::vector<double>& at, const char* unit, double low, double high) {
        SteelField f = field(SteelField::Kind::Numbers, id, label);
        f.numbers = &at, f.unit = unit, f.low = low, f.high = high;
        return add(std::move(f));
    }
    Form& grade(const char* id, std::string& at) {
        std::vector<std::string> all;
        for (const SteelGrade& each : steelGrades()) all.push_back(each.name);
        return text(id, "Steel", at, std::move(all));
    }
    Form& bolt(std::string& size, std::string& strength) {
        std::vector<std::string> sizes, classes;
        for (const BoltSize& each : boltSizes()) sizes.push_back(each.name);
        for (const BoltClass& each : boltClasses()) classes.push_back(each.name);
        text("bolt", "Bolts", size, std::move(sizes));
        return text("bolt_class", "Bolts' class", strength, std::move(classes));
    }
    // The last field is shown (and written) only when this holds.
    Form& when(std::function<bool()> shown) {
        m_fields.back().shown = std::move(shown);
        return *this;
    }
    std::vector<SteelField> take() { return std::move(m_fields); }

private:
    SteelField field(SteelField::Kind kind, const char* id, const char* label) const {
        SteelField f;
        f.kind = kind, f.id = id, f.label = label, f.group = m_group;
        return f;
    }
    Form& add(SteelField f) {
        m_fields.push_back(std::move(f));
        return *this;
    }
    const char* m_group = "";
    std::vector<SteelField> m_fields;
};

// The fields as the report's sections, one for each group.
inline void giveFields(JointReport& out, const Writer& tr, const std::vector<SteelField>& fields) {
    for (const SteelField& f : fields) {
        if (f.shown && !f.shown()) continue;
        const std::string heading = tr(f.group);
        if (out.sections.empty() || out.sections.back().heading != heading) out.sections.push_back({heading, {}});
        std::string value;
        switch (f.kind) {
            case SteelField::Kind::Number:  value = given(*f.number); break;
            case SteelField::Kind::Whole:   value = std::to_string(*f.whole); break;
            case SteelField::Kind::Flag:    value = tr(*f.flag ? "yes" : "no"); break;
            case SteelField::Kind::Choice:  value = tr(f.choices[static_cast<std::size_t>(*f.whole)].second); break;
            case SteelField::Kind::Profile: value = nameOf(*f.profile, *f.text); break;
            case SteelField::Kind::Text:    value = *f.text; break;
            case SteelField::Kind::Numbers:
                if (f.numbers->empty()) continue;
                value = fieldText(f);
                break;
        }
        out.sections.back().lines.push_back({tr(f.label), "", value, f.unit, ""});
    }
}

inline const std::vector<ToolboxKind>& beamKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::IBeam, ToolboxKind::WideBeamA, ToolboxKind::WideBeamB, ToolboxKind::WideBeamM};
    return all;
}
inline const std::vector<ToolboxKind>& tubeKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::SquareTube, ToolboxKind::RectTube, ToolboxKind::HotSquareTube, ToolboxKind::HotRectTube, ToolboxKind::RoundTube};
    return all;
}

}  // namespace ctrl3d::core::writing
