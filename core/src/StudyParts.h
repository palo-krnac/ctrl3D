#pragma once

// What the studies of the hall's parts and their models give each other; for the sources of core alone.

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ReportWriter.h"
#include "ctrl3d/core/SteelAccess.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelCrane.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/core/SteelPurlin.h"
#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/core/TubeJoint.h"

namespace ctrl3d::core {

void addPartStudies(std::vector<std::unique_ptr<SteelStudy>>& all);
void addHallStudy(std::vector<std::unique_ptr<SteelStudy>>& all);                        // StudyHall.cpp
std::vector<SteelField> portalFields(PortalFrame& frame, bool alone = true);                                // SteelStudies.cpp
std::optional<JointReport> portalReport(const PortalFrame& frame, const Translate& translate);
ReportSection platformQuake(const writing::Writer& tr, const PlatformCheck& check);
std::optional<JointReport> purlinReport(const Purlin& purlin, const Translate& translate);   // StudyParts.cpp
std::optional<JointReport> bracingReport(const HallBracing& bracing, const Translate& translate);
void addPartNotes(std::vector<const char*>& notes);
void addHallNames(std::vector<const char*>& names, std::vector<const char*>& notes);    // SteelHallModel.cpp
void addModelNames(std::vector<const char*>& names, std::vector<const char*>& notes);   // SteelPartModels.cpp

// Each as solids; nothing, with why in 'error', when its check refuses it (SteelHallModel.cpp, SteelPartModels.cpp).
std::optional<JointModel> purlinModel(const Purlin& purlin, std::string* error);
std::optional<JointModel> bracingModel(const HallBracing& bracing, std::string* error);
std::optional<JointModel> tubeJointModel(const TubeJoint& joint, std::string* error);
std::optional<JointModel> trussModel(const TubeTruss& truss, std::string* error);
std::optional<JointModel> runwayModel(const CraneRunway& runway, std::string* error);
std::optional<JointModel> wallPlateModel(const WallPlate& plate, std::string* error);
std::optional<JointModel> stairsModel(const SteelStairs& stairs, std::string* error);
std::optional<JointModel> platformModel(const SteelPlatform& platform, std::string* error);

}  // namespace ctrl3d::core
