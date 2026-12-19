#pragma once

// Virtual commissioning (R6.3): the machine simulated for its real PLC program. The PLC talks to it
// over Modbus TCP as to the real machine's I/O: it reads the sensors (from the geometry, as the
// axes stand) and the drives' status, and writes the drives' control words and set-points; the
// virtual drives move the joints. The signal bus says which signal is at which Modbus address.

#include <map>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Modbus.h"
#include "ctrl3d/core/Sensor.h"
#include "ctrl3d/core/Signals.h"
#include "ctrl3d/core/VirtualDrive.h"
#include "ctrl3d/geom/AssemblyModel.h"

namespace ctrl3d::geom {

// A drive of the bus (its signals <prefix>_ControlWord, _StatusWord, _TargetPosition,
// _ActualPosition, _TargetVelocity, _ActualVelocity, _ModesOfOperation) and the joint it moves.
struct DriveLink {
    std::string prefix;  // M1
    core::JointId joint = 0;
    core::drive::DriveSetup setup;
    bool profidrive = false;
    int mode = 1;  // when the bus has no _ModesOfOperation
};

class Commissioning {
public:
    Commissioning(const AssemblyResult& built, std::vector<core::Component> components, std::vector<core::Joint> joints, core::bus::Bus bus,
                  std::vector<core::sensor::PlacedSensor> sensors, std::map<core::ComponentId, std::string> materials, std::vector<DriveLink> drives);
    // One cycle: the PLC's outputs read from the tables, the drives stepped, the joints moved, the
    // sensors and the drives' status written back.
    void cycle(double dt);
    core::modbus::Tables& tables() { return m_tables; }
    const std::vector<core::Joint>& joints() const { return m_joints; }
    // What each signal is now (inputs and outputs, by name), for a display.
    std::map<std::string, double> values() const;
    const std::vector<core::drive::DriveStatus>& driveStatus() const { return m_status; }
    // Problems found when starting: signals without Modbus addresses, drives without joints.
    const std::vector<std::string>& problems() const { return m_problems; }

private:
    struct Slot {
        int table = -1;   // 0 coil, 1 discrete input, 3 input register, 4 holding register
        std::size_t at = 0;
        std::string type;
    };
    Slot slotOf(const std::string& name) const;
    double read(const Slot& s) const;
    void write(const Slot& s, double v);

    const AssemblyResult& m_built;
    std::vector<core::Component> m_components;
    std::vector<core::Joint> m_joints, m_start;
    core::bus::Bus m_bus;
    std::vector<core::sensor::PlacedSensor> m_sensors;
    std::map<core::ComponentId, std::string> m_materials;
    std::vector<DriveLink> m_links;
    std::vector<core::drive::VirtualDrive> m_drives;
    std::vector<core::drive::DriveStatus> m_status;
    std::vector<bool> m_sensorOn;
    core::modbus::Tables m_tables;
    std::vector<std::string> m_problems;
};

}  // namespace ctrl3d::geom
