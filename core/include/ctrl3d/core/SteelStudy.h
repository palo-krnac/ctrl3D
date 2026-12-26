#pragma once

// The checks of a steel hall and what belongs to it, each described once: the fields it takes, its
// calculation, its model. The window makes its page of that, MCP its tool, the report its "Given".

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelJointModel.h"

namespace ctrl3d::core {

struct SteelField {
    enum class Kind { Number, Whole, Flag, Choice, Profile, Text, Numbers };
    Kind kind = Kind::Number;
    std::string id;                  // for tools: "span"
    const char* label = "";          // English
    std::string unit;                // "mm", "kN"
    const char* group = "";          // the heading it stands under, English
    double low = 0.0, high = 0.0;
    int decimals = 1;
    // What it stands for; the one of its kind is set.
    double* number = nullptr;
    int* whole = nullptr;            // a Choice's: which of the choices
    bool* flag = nullptr;
    std::vector<double>* numbers = nullptr;   // as many as wanted: "6000 3x4500"
    std::string* text = nullptr;     // a Text's: one of the options; a Profile's size
    ToolboxKind* profile = nullptr;
    std::vector<std::pair<std::string, const char*>> choices;  // id, English label
    std::vector<std::string> options;                          // names shown as they are: grades, bolts
    std::vector<ToolboxKind> kinds;                            // a Profile's
    std::function<bool()> shown;     // empty: always
};
// Its value as a person reads it, and setting it from such a text ("IPE 360", "true", "18000"):
// false when the text is not one of its values or out of its range.
std::string fieldText(const SteelField& field);
bool setField(const SteelField& field, const std::string& text);

class SteelStudy {
public:
    virtual ~SteelStudy() = default;
    virtual const char* id() const = 0;       // "portal_frame"
    virtual const char* title() const = 0;    // English, "Portal frame"
    virtual const char* about() const = 0;    // for tools: what it works out and by what
    virtual std::vector<SteelField> fields() = 0;
    // Nothing when the fields make no sense together.
    virtual std::optional<JointReport> report(const Translate& translate = {}) = 0;
    virtual bool hasModel() const { return false; }
    virtual std::optional<JointModel> model(std::string* error = nullptr);
    // What the bill of its model needs that the model does not hold (a slab's mesh, a fire's paint).
    virtual std::vector<BillLine> bill() { return {}; }
    // Finds sizes that carry it; false when none do.
    virtual bool canDesign() const { return false; }
    virtual bool design() { return false; }
};
std::vector<std::unique_ptr<SteelStudy>> steelStudies();

}  // namespace ctrl3d::core
