// A virtual servo drive: CiA 402 or PROFIdrive.

#include "ctrl3d/core/VirtualDrive.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core::drive {

std::string stateName(State s) {
    switch (s) {
        case State::NotReady: return "Not ready to switch on";
        case State::SwitchOnDisabled: return "Switch on disabled";
        case State::ReadyToSwitchOn: return "Ready to switch on";
        case State::SwitchedOn: return "Switched on";
        case State::OperationEnabled: return "Operation enabled";
        case State::QuickStopActive: return "Quick stop active";
        case State::FaultReaction: return "Fault reaction active";
        case State::Fault: return "Fault";
    }
    return "";
}

State stateOf(std::uint16_t sw) {
    if ((sw & 0x4F) == 0x08) return State::Fault;
    if ((sw & 0x4F) == 0x0F) return State::FaultReaction;
    if ((sw & 0x4F) == 0x40) return State::SwitchOnDisabled;
    if ((sw & 0x4F) == 0x00) return State::NotReady;
    switch (sw & 0x6F) {
        case 0x21: return State::ReadyToSwitchOn;
        case 0x23: return State::SwitchedOn;
        case 0x27: return State::OperationEnabled;
        case 0x07: return State::QuickStopActive;
        default: return State::NotReady;
    }
}

VirtualDrive::VirtualDrive(DriveSetup setup, bool profidrive) : m_setup(setup), m_profidrive(profidrive) {}

void VirtualDrive::raiseFault(const std::string& why) {
    if (m_state == State::Fault || m_state == State::FaultReaction) return;
    m_fault = why;
    m_state = State::FaultReaction;
}

void VirtualDrive::stateMachine(std::uint16_t cw) {
    const bool on = cw & 0x01, voltage = cw & 0x02, noQuickStop = cw & 0x04, operation = cw & 0x08;
    const bool resetEdge = (cw & 0x80) && !(m_lastCw & 0x80);
    const bool shutdown = !on && voltage && noQuickStop;
    const bool switchOn = on && voltage && noQuickStop && !operation;
    const bool enable = on && voltage && noQuickStop && operation;
    switch (m_state) {
        case State::NotReady:  // its own start-up done at once
            m_state = State::SwitchOnDisabled;
            [[fallthrough]];
        case State::SwitchOnDisabled:
            if (shutdown && !(cw & 0x80)) m_state = State::ReadyToSwitchOn;
            break;
        case State::ReadyToSwitchOn:
            if (!voltage || !noQuickStop) m_state = State::SwitchOnDisabled;
            else if (enable) m_state = State::OperationEnabled;  // through switched on, in one cycle
            else if (switchOn) m_state = State::SwitchedOn;
            break;
        case State::SwitchedOn:
            if (!voltage || !noQuickStop) m_state = State::SwitchOnDisabled;
            else if (shutdown) m_state = State::ReadyToSwitchOn;
            else if (enable) m_state = State::OperationEnabled;
            break;
        case State::OperationEnabled:
            if (!voltage) m_state = State::SwitchOnDisabled, m_velocity = 0.0;  // coasting: no more torque
            else if (!noQuickStop) m_state = State::QuickStopActive;
            else if (shutdown) m_state = State::ReadyToSwitchOn, m_velocity = 0.0;
            else if (switchOn) m_state = State::SwitchedOn, m_velocity = 0.0;
            break;
        case State::QuickStopActive:
            if (!voltage) m_state = State::SwitchOnDisabled, m_velocity = 0.0;
            else if (enable && std::fabs(m_velocity) > 0.0) m_state = State::OperationEnabled;
            else if (std::fabs(m_velocity) < 1e-9) m_state = State::SwitchOnDisabled;
            break;
        case State::FaultReaction:
            if (std::fabs(m_velocity) < 1e-9) m_state = State::Fault;
            break;
        case State::Fault:
            if (resetEdge) m_state = State::SwitchOnDisabled, m_fault.clear();
            break;
    }
}

void VirtualDrive::move(const DriveCommand& c, double dt) {
    const double a = std::max(1e-9, m_setup.accel);
    const auto towardsSpeed = [&](double want) {
        const double dv = std::clamp(want - m_velocity, -a * dt, a * dt);
        m_velocity += dv;
    };
    const auto stop = [&](double decel) {
        const double dv = std::min(std::fabs(m_velocity), decel * dt);
        m_velocity -= std::copysign(dv, m_velocity);
    };
    if (m_state == State::QuickStopActive || m_state == State::FaultReaction) {
        stop(2.0 * a);
    } else if (m_state != State::OperationEnabled) {
        m_velocity = 0.0;
    } else if (m_profidrive) {
        // Speed axis: the ramp generator follows NSOLL while bits 4, 5 and 6 are set.
        const bool rampOn = (c.controlWord & 0x70) == 0x70;
        const double want = rampOn ? m_setup.referenceSpeed * c.targetVelocity / 16384.0 : 0.0;
        if (!(c.controlWord & 0x10)) m_velocity = 0.0;  // ramp generator disabled: stop at once
        else towardsSpeed(std::clamp(want, -m_setup.maxSpeed, m_setup.maxSpeed));
        m_setPoint = want;
    } else {
        const bool halt = c.controlWord & 0x100;
        const bool startEdge = (c.controlWord & 0x10) && !(m_lastCw & 0x10);
        const double unit = m_setup.unitsPerIncrement;
        switch (c.mode) {
            case 1: {  // profile position
                if (startEdge) {
                    double t = c.targetPosition * unit;
                    if (c.controlWord & 0x40) t += m_target;  // relative to the last target
                    m_limit = t < m_setup.low || t > m_setup.high;
                    m_target = std::clamp(t, m_setup.low, m_setup.high);
                    m_ack = true;
                    m_reached = false;
                }
                if (!(c.controlWord & 0x10)) m_ack = false;
                const double vmax = std::min(m_setup.maxSpeed, c.profileVelocity > 0 ? c.profileVelocity * unit : m_setup.maxSpeed);
                if (halt) {
                    stop(a);
                } else {
                    const double left = m_target - m_position;
                    const double braking = m_velocity * m_velocity / (2.0 * a);
                    double want = std::copysign(vmax, left);
                    if (std::fabs(left) <= braking + std::fabs(m_velocity) * dt) want = 0.0;
                    towardsSpeed(want);
                    // Arriving: settle on the target.
                    if (std::fabs(left) < std::max(1e-6, std::fabs(m_velocity) * dt) && std::fabs(m_velocity) <= a * dt) {
                        m_position = m_target;
                        m_velocity = 0.0;
                    }
                }
                m_reached = std::fabs(m_target - m_position) < 1e-6 && std::fabs(m_velocity) < 1e-9;
                break;
            }
            case 3: {  // profile velocity
                const double want = halt ? 0.0 : std::clamp(c.targetVelocity * unit, -m_setup.maxSpeed, m_setup.maxSpeed);
                towardsSpeed(want);
                m_reached = std::fabs(m_velocity - want) < 1e-6;
                break;
            }
            case 6: {  // homing: methods 35 / 37, here where it stands
                if (startEdge) m_homing = true, m_homingDone = false;
                if (m_homing) {
                    m_position = m_setup.homeOffset;
                    m_target = m_position;
                    m_velocity = 0.0;
                    m_homed = true;
                    m_homingDone = true;
                    m_homing = false;
                }
                m_reached = !m_homing;
                break;
            }
            case 8: {  // cyclic synchronous position
                const double want = std::clamp(c.targetPosition * unit, m_setup.low, m_setup.high);
                m_limit = c.targetPosition * unit < m_setup.low || c.targetPosition * unit > m_setup.high;
                const double v = std::clamp((want - m_position) / dt, -m_setup.maxSpeed, m_setup.maxSpeed);
                m_velocity = v;
                if (std::fabs(want - (m_position + v * dt)) > m_setup.followingError) raiseFault("following error");
                m_target = want;
                m_reached = std::fabs(want - m_position) < 1e-6;
                break;
            }
            case 9: {  // cyclic synchronous velocity
                m_velocity = std::clamp(c.targetVelocity * unit, -m_setup.maxSpeed, m_setup.maxSpeed);
                m_reached = true;
                break;
            }
            default: m_velocity = 0.0; break;
        }
    }
    m_position += m_velocity * dt;
    // The software limits: stop there.
    if (m_position < m_setup.low || m_position > m_setup.high) {
        m_position = std::clamp(m_position, m_setup.low, m_setup.high);
        m_velocity = 0.0;
        m_limit = true;
    }
}

std::uint16_t VirtualDrive::statusWord() const {
    std::uint16_t sw = 0;
    switch (m_state) {
        case State::NotReady: sw = 0x0000; break;
        case State::SwitchOnDisabled: sw = 0x0040; break;
        case State::ReadyToSwitchOn: sw = 0x0031; break;
        case State::SwitchedOn: sw = 0x0033; break;
        case State::OperationEnabled: sw = 0x0037; break;
        case State::QuickStopActive: sw = 0x0017; break;
        case State::FaultReaction: sw = 0x001F; break;
        case State::Fault: sw = 0x0008; break;
    }
    if (m_warning || m_limit) sw |= 0x0080;
    if (m_profidrive) {
        sw |= 0x0200;  // control requested
        if (m_state == State::OperationEnabled) {
            if (std::fabs(m_velocity - std::clamp(m_setPoint, -m_setup.maxSpeed, m_setup.maxSpeed)) < 1e-6) sw |= 0x0500;  // speed within tolerance, reached
            else sw |= 0x0000;
        }
        return sw;
    }
    sw |= 0x0200;  // remote
    if (m_reached) sw |= 0x0400;
    if (m_limit) sw |= 0x0800;
    if (m_ack || m_homingDone) sw |= 0x1000;
    return sw;
}

DriveStatus VirtualDrive::step(const DriveCommand& c, double dt) {
    m_time += dt;
    stateMachine(c.controlWord);
    if (m_state == State::OperationEnabled && !(m_lastCw & 0x08) && !m_profidrive) {
        // Just enabled: no jump - the target is where it stands.
        if (c.mode != 8) m_target = m_position;
    }
    move(c, dt);
    m_lastCw = c.controlWord;
    DriveStatus s;
    s.state = m_state;
    s.statusWord = statusWord();
    s.modeDisplay = c.mode;
    s.actualPosition = static_cast<std::int32_t>(std::lround(m_position / m_setup.unitsPerIncrement));
    s.actualVelocity = m_profidrive ? static_cast<std::int32_t>(std::lround(m_velocity / m_setup.referenceSpeed * 16384.0))
                                    : static_cast<std::int32_t>(std::lround(m_velocity / m_setup.unitsPerIncrement));
    s.fault = m_fault;
    return s;
}

}  // namespace ctrl3d::core::drive
