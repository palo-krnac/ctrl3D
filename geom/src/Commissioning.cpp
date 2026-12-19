// Virtual commissioning: the machine's signals by name, mirrored into Modbus tables.

#include "ctrl3d/geom/Commissioning.h"

#include <cmath>
#include <cstdlib>

#include "ctrl3d/core/MotionStudy.h"

namespace ctrl3d::geom {

Commissioning::Commissioning(const AssemblyResult& built, std::vector<core::Component> components, std::vector<core::Joint> joints, core::bus::Bus bus,
                             std::vector<core::sensor::PlacedSensor> sensors, std::map<core::ComponentId, std::string> materials,
                             std::vector<DriveLink> drives)
    : m_built(built),
      m_components(std::move(components)),
      m_joints(std::move(joints)),
      m_bus(std::move(bus)),
      m_sensors(std::move(sensors)),
      m_materials(std::move(materials)),
      m_links(std::move(drives)) {
    // A joint a virtual drive moves follows that drive alone (not a coupling to another joint).
    for (auto& j : m_joints) {
        for (const auto& l : m_links) {
            if (j.id == l.joint) j.driver = 0;
        }
    }
    m_start = m_joints;
    for (const auto& s : m_bus.list) {
        m_values[s.name] = 0.0;
        m_slots[s.name] = slotOf(s.name);
    }
    for (const auto& l : m_links) {
        m_drives.emplace_back(l.setup, l.profidrive);
        bool found = false;
        for (const auto& j : m_joints) {
            if (j.id == l.joint) m_drives.back().setPosition(j.value), found = true;
        }
        if (!found) m_problems.push_back(l.prefix + ": no joint to move");
    }
    m_status.resize(m_links.size());
    m_sensorOn.assign(m_sensors.size(), false);
}

Commissioning::Slot Commissioning::slotOf(const std::string& name) const {
    for (const auto& s : m_bus.list) {
        if (s.name != name) continue;
        const auto a = s.address.find("modbus");
        if (a == s.address.end() || a->second.size() < 2) return {};
        Slot slot;
        slot.table = a->second[0] - '0';
        const long n = std::atol(a->second.c_str() + 1);
        if (n < 1) return {};
        slot.at = static_cast<std::size_t>(n - 1);
        slot.type = s.type;
        return slot;
    }
    return {};
}

double Commissioning::read(const Slot& s) const {
    const bool wide = core::bus::typeBytes(s.type) == 4;
    switch (s.table) {
        case 0: return s.at < m_tables.coils.size() && m_tables.coils[s.at] ? 1.0 : 0.0;
        case 1: return s.at < m_tables.discreteInputs.size() && m_tables.discreteInputs[s.at] ? 1.0 : 0.0;
        case 3:
        case 4: {
            const auto& regs = s.table == 3 ? m_tables.input : m_tables.holding;
            if (s.type == "REAL") return core::modbus::getReal(regs, s.at);
            if (wide) return core::modbus::getDint(regs, s.at);
            if (s.at >= regs.size()) return 0.0;
            return s.type == "INT" ? static_cast<double>(static_cast<std::int16_t>(regs[s.at])) : regs[s.at];
        }
        default: return 0.0;
    }
}

void Commissioning::write(const Slot& s, double v) {
    const bool wide = core::bus::typeBytes(s.type) == 4;
    switch (s.table) {
        case 0:
            if (s.at < m_tables.coils.size()) m_tables.coils[s.at] = v != 0.0;
            break;
        case 1:
            if (s.at < m_tables.discreteInputs.size()) m_tables.discreteInputs[s.at] = v != 0.0;
            break;
        case 3:
        case 4: {
            auto& regs = s.table == 3 ? m_tables.input : m_tables.holding;
            if (s.type == "REAL") core::modbus::putReal(regs, s.at, static_cast<float>(v));
            else if (wide) core::modbus::putDint(regs, s.at, static_cast<std::int32_t>(std::lround(v)));
            else if (s.at < regs.size()) regs[s.at] = static_cast<std::uint16_t>(static_cast<std::int32_t>(std::lround(v)) & 0xFFFF);
            break;
        }
        default: break;
    }
}

void Commissioning::cycle(double dt) {
    // The drives: their commands from the PLC, a step, the joints where they are.
    for (std::size_t i = 0; i < m_links.size(); ++i) {
        const auto& l = m_links[i];
        core::drive::DriveCommand c;
        c.controlWord = static_cast<std::uint16_t>(value(l.prefix + "_ControlWord"));
        const bool hasMode = m_values.count(l.prefix + "_ModesOfOperation") > 0;
        c.mode = static_cast<std::int8_t>(hasMode ? value(l.prefix + "_ModesOfOperation") : l.mode);
        c.targetPosition = static_cast<std::int32_t>(value(l.prefix + "_TargetPosition"));
        c.targetVelocity = static_cast<std::int32_t>(value(l.prefix + "_TargetVelocity"));
        m_status[i] = m_drives[i].step(c, dt);
        for (auto& j : m_joints) {
            if (j.id == l.joint) j.value = m_drives[i].position();
        }
        put(l.prefix + "_StatusWord", m_status[i].statusWord);
        put(l.prefix + "_ActualPosition", m_status[i].actualPosition);
        put(l.prefix + "_ActualVelocity", m_status[i].actualVelocity);
    }
    // The sensors from the geometry as it stands now.
    if (m_sensors.empty()) return;
    core::study::Frame frame;
    for (const auto& j : m_joints) {
        if (j.driver == 0) frame.values.push_back({j.id, j.value});  // the coupled ones follow their drivers
    }
    const auto now = core::study::componentsAt(m_components, m_start, frame);  // from the joints as the assembly stands
    std::map<core::ComponentId, core::Transform> moved;
    for (std::size_t i = 0; i < now.size() && i < m_components.size(); ++i) {
        if (!(now[i].placement == m_components[i].placement)) moved[now[i].id] = now[i].placement * m_components[i].placement.inverse();
    }
    for (std::size_t s = 0; s < m_sensors.size(); ++s) {
        const auto& p = m_sensors[s];
        auto origin = p.origin;
        auto direction = p.direction;
        if (const auto m = moved.find(p.component); m != moved.end()) {
            origin = m->second.apply(p.origin);
            const auto o = m->second.apply({0, 0, 0});
            const auto w = m->second.apply(p.direction);
            direction = {w[0] - o[0], w[1] - o[1], w[2] - o[2]};
        }
        const double range = core::sensor::lookRange(p.sensor);
        Sensed seen;
        if (range > 0.0) seen = senseAlong(m_built, origin, direction, core::sensor::lookRadius(p.sensor), range, p.component, moved);
        std::string material;
        if (const auto f = m_materials.find(seen.target); f != m_materials.end()) material = f->second;
        const auto r = core::sensor::readAt(p, seen.distance, seen.target, material, m_sensorOn[s]);
        m_sensorOn[s] = r.on;
        // Its signals on the bus: a switch's state, a distance's reading.
        for (const auto& b : m_bus.list) {
            if (b.source != p.sensor.tag || b.direction != "input") continue;
            put(b.name, b.type == "BOOL" ? (r.on ? 1.0 : 0.0) : r.value);
        }
    }
}

double Commissioning::value(const std::string& name) const {
    const auto f = m_values.find(name);
    return f == m_values.end() ? 0.0 : f->second;
}

void Commissioning::put(const std::string& name, double v) {
    const auto f = m_values.find(name);
    if (f == m_values.end()) return;
    f->second = v;
    if (const auto slot = m_slots.find(name); slot != m_slots.end() && slot->second.table >= 0) write(slot->second, v);
}

bool Commissioning::setValue(const std::string& name, double v) {
    for (const auto& s : m_bus.list) {
        if (s.name != name) continue;
        if (s.direction == "input") return false;
        put(name, v);
        return true;
    }
    return false;
}

void Commissioning::fromModbus() {
    for (const auto& s : m_bus.list) {
        if (s.direction == "input") continue;
        const auto slot = m_slots.find(s.name);
        if (slot != m_slots.end() && slot->second.table >= 0) m_values[s.name] = read(slot->second);
    }
}

}  // namespace ctrl3d::geom
