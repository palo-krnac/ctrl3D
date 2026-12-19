#pragma once

// Virtual commissioning (R6.3): the machine simulated for its real PLC program. The PLC talks to it
// as to the real machine's I/O: it reads the sensors (from the geometry, as the axes stand) and the
// drives' status, and writes the drives' control words and set-points; the virtual drives move the
// joints. Each signal of the bus has its value here, by name; Modbus TCP (its tables, at the bus's
// Modbus addresses) and OPC UA (a node per signal) are two ways of the PLC to the same values.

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
    // What each signal is now (inputs and outputs, by name).
    const std::map<std::string, double>& values() const { return m_values; }
    double value(const std::string& name) const;
    // An output of the PLC written (by OPC UA, by hand); false for an input or no such signal.
    bool setValue(const std::string& name, double v);
    // After a Modbus client wrote: the outputs from the coils and holding registers.
    void fromModbus();
    const core::bus::Bus& bus() const { return m_bus; }
    const std::vector<core::drive::DriveStatus>& driveStatus() const { return m_status; }
    // Problems found when starting: drives without joints.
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
    void put(const std::string& name, double v);  // its value and its Modbus mirror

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
    std::map<std::string, double> m_values;
    std::map<std::string, Slot> m_slots;
};

}  // namespace ctrl3d::geom
