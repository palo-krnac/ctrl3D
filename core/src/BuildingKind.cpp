#include "ctrl3d/core/BuildingKind.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "ctrl3d/core/SteelJointModel.h"

namespace ctrl3d::core {

BuildingKind buildingKind(const std::string& given) {
    using K = BuildingKind;
    const std::string name = bareName(given);
    const auto begins = [&](const char* text) { return name.rfind(text, 0) == 0; };
    const auto has = [&](const char* text) { return name.find(text) != std::string::npos; };
    // By how a name begins, then by a word in it: a bar's follows its profile. The first that fits.
    static const std::vector<std::pair<const char*, K>> first = {
        {"Hex bolt", K::Bolt}, {"Hex nut", K::Nut}, {"Washer", K::Washer}, {"Taper washer", K::Washer}, {"Anchor ", K::Anchor}, {"Fixing anchor", K::Anchor}, {"Threaded rod", K::Rod},
        {"Foundation", K::Footing}, {"Concrete wall", K::Slab}, {"Frost strip", K::StripFooting}, {"Floor slab", K::Slab}, {"Grout", K::Grout}, {"Filling of a barrier", K::Grout},
        {"Roof sheet", K::Roofing}, {"Roof panel", K::Roofing}, {"Roof light", K::RoofWindow}, {"Roof window", K::RoofWindow}, {"Ridge cap", K::Flashing}, {"Wall sheet", K::Cladding}, {"Wall panel", K::Cladding},
        {"Gable sheet", K::Cladding}, {"Gable panel", K::Cladding}, {"Corner flashing", K::Flashing}, {"Verge flashing", K::Flashing}, {"Wall flashing", K::Flashing}, {"Flashing", K::Flashing}, {"Trim of", K::Flashing},
        {"Gutter bracket", K::Accessory}, {"Gutter", K::Gutter}, {"Downpipe", K::Downpipe}, {"Pipe clip", K::Accessory}, {"Gate ", K::Gate}, {"Door ", K::Door}, {"Window ", K::Window},
        {"Floor grating", K::Grating}, {"Landing grating", K::Grating}, {"Tread", K::Tread}, {"Railing post", K::Railing}, {"Barrier post", K::Post}, {"Toe board", K::Railing},
        {"Gusset", K::Gusset}, {"Fin plate", K::Plate}, {"Spacer tube", K::Accessory}, {"Tie ", K::Brace}, {"Jamb's angle", K::Bracket}, {"Crane rail", K::Member}};
    for (const auto& [text, kind] : first)
        if (begins(text)) return kind;
    static const std::vector<std::pair<const char*, K>> inside = {
        {"base plate", K::BasePlate}, {"end plate", K::Plate}, {"cap plate", K::Plate}, {"handrail", K::Railing}, {"knee rail", K::Railing}, {" bracket of", K::Bracket}, {" fly brace", K::Brace}, {" diagonal", K::Brace}, {" brace", K::Brace},
        {" gable post", K::Column}, {" stud", K::Stud}, {" column", K::Column}, {" rafter", K::Rafter}, {" purlin", K::Purlin}, {" rail", K::Member}, {" joist", K::Joist}, {" main beam", K::Beam}, {" runway girder", K::Beam},
        {" stringer", K::Stringer}, {" jamb", K::Stud}, {" beam", K::Beam}, {" chord", K::Member}, {" strut", K::Member}, {" post", K::Post}, {"plate", K::Plate}};
    for (const auto& [text, kind] : inside)
        if (has(text)) return kind;
    return K::Unknown;
}

namespace {
const Feature* markedIn(const Document& part, const char* what) {
    for (const Feature& each : part.features())
        if (each.params.count(what)) return &each;
    return nullptr;
}
}  // namespace

void markBuildingKinds(JointModel& model) {
    for (JointModel& each : model.also) markBuildingKinds(each);
    for (JointPart& part : model.parts) {
        if (markedIn(part.part, "building") != nullptr) continue;
        const BuildingKind kind = buildingKind(part.name);
        if (kind == BuildingKind::Unknown) continue;
        // On its first body, beside what the NC files go by.
        const auto& all = part.part.features();
        auto made = std::find_if(all.begin(), all.end(), [](const Feature& f) { return f.type == FeatureType::Extrude; });
        if (made == all.end()) made = std::find_if(all.begin(), all.end(), [](const Feature& f) { return f.type != FeatureType::Origin && f.type != FeatureType::Sketch && f.type != FeatureType::Plane; });
        if (made == all.end()) continue;
        std::map<std::string, double> params = made->params;
        params["building"] = static_cast<double>(kind);
        if (part.grade.size() > 1 && part.grade.front() == 'S') params["yield"] = std::atof(part.grade.c_str() + 1);
        part.part.setParams(made->id, std::move(params));
    }
}

BuildingKind buildingKindOf(const Document& part) {
    const Feature* marked = markedIn(part, "building");
    const double kind = marked != nullptr ? marked->params.at("building") : 0.0;
    return kind >= 1.0 && kind <= static_cast<double>(BuildingKind::Downpipe) ? static_cast<BuildingKind>(static_cast<int>(kind)) : BuildingKind::Unknown;
}

std::string markedGrade(const Document& part) {
    const Feature* marked = markedIn(part, "yield");
    return marked == nullptr ? std::string() : "S" + std::to_string(std::lround(marked->params.at("yield")));
}

}  // namespace ctrl3d::core
