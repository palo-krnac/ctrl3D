#pragma once

// The signal bus of an assembly: generated from its model, kept in it, read and written.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Signals.h"

namespace ctrl3d::io {

// The signals the model has: each sensor's (its role on its axis), each drive's (a CiA 402 /
// PROFIdrive axis per motor: control and status word, target and actual position and speed), each
// robot's outputs and inputs its programs use.
std::vector<core::bus::Signal> modelSignals(const core::Document& assembly);
// The bus kept in the assembly (none: empty).
core::bus::Bus busOf(const core::Document& assembly);
// Writes the bus in a format by the file's extension or 'format': tia (.xlsx), plcopen (.xml),
// ctrl32 (.json), plan32 (.json), csv.
bool writeBus(const core::bus::Bus& bus, const std::string& path, const std::string& format, std::string* error,
              const core::bus::Ctrl32Link& link = {});
// Reads one (tia .xlsx, plcopen .xml, csv).
std::optional<core::bus::Bus> readBus(const std::string& path, std::string* error);

}  // namespace ctrl3d::io
