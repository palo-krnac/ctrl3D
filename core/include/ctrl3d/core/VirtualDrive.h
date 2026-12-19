#pragma once

// A virtual drive (R6.2): an axis's servo drive as its PLC sees it over the bus - CiA 402 (CANopen,
// EtherCAT CoE) or PROFIdrive - with its state machine, control and status words, modes and a
// motion that follows them (limited speed and acceleration). The PLC program is tested against it
// before the real drive is there; the simulation takes its actual position for the axis.
//
// CiA 402 state machine: Not ready to switch on > Switch on disabled > Ready to switch on > Switched
// on > Operation enabled (and Quick stop active, Fault reaction active, Fault). Control word bits: 0
// switch on, 1 enable voltage, 2 quick stop (0 = stop), 3 enable operation, 4 new set-point (pp) /
// homing start (hm), 5 change set immediately, 6 relative, 7 fault reset, 8 halt. Status word bits:
// 0 ready to switch on, 1 switched on, 2 operation enabled, 3 fault, 4 voltage enabled, 5 quick
// stop (0 = active), 6 switch on disabled, 7 warning, 9 remote, 10 target reached, 11 internal
// limit, 12 set-point acknowledge (pp) / homing attained (hm), 13 following error / homing error.
// Modes (6060h): 1 profile position, 3 profile velocity, 6 homing, 8 cyclic synchronous position,
// 9 cyclic synchronous velocity.
//
// PROFIdrive (telegram 1, speed axis; telegram 3 adds the position): STW1 bit 0 ON / OFF1, 1 no
// OFF2, 2 no OFF3, 3 enable operation, 4-6 ramp generator enabled / unfrozen / setpoint enabled, 7
// fault acknowledge, 10 control by PLC; ZSW1 bit 0 ready to switch on, 1 ready to operate, 2
// operation enabled, 3 fault, 4 no OFF2, 5 no OFF3, 6 switching on inhibited, 7 warning, 8 speed
// error within tolerance, 9 control requested, 10 f or n reached; NSOLL_A and NIST_A with
// 0x4000 = the reference speed.

#include <cstdint>
#include <string>
#include <vector>

namespace ctrl3d::core::drive {

enum class State { NotReady, SwitchOnDisabled, ReadyToSwitchOn, SwitchedOn, OperationEnabled, QuickStopActive, FaultReaction, Fault };
std::string stateName(State s);

struct DriveSetup {
    std::string name = "Axis";
    double unitsPerIncrement = 0.001;  // mm (or degrees) per increment of the bus's positions
    double maxSpeed = 500.0;           // units/s
    double accel = 2000.0;             // units/s2
    double low = -1e9, high = 1e9;     // software limits (units)
    double followingError = 5.0;       // units: more than this off the set-point is a fault
    double referenceSpeed = 1000.0;    // PROFIdrive: units/s at NSOLL 0x4000
    double homeOffset = 0.0;           // units: the position homing sets
};

// What the PLC writes (CiA 402 objects; PROFIdrive takes control word as STW1, target velocity as NSOLL).
struct DriveCommand {
    std::uint16_t controlWord = 0;
    std::int8_t mode = 1;             // 6060h
    std::int32_t targetPosition = 0;  // 607Ah, increments
    std::int32_t targetVelocity = 0;  // 60FFh, increments/s (CiA 402); NSOLL_A (PROFIdrive)
    std::uint32_t profileVelocity = 0;  // 6081h, increments/s (0: the setup's)
};
// What the drive answers.
struct DriveStatus {
    std::uint16_t statusWord = 0;
    std::int8_t modeDisplay = 0;      // 6061h
    std::int32_t actualPosition = 0;  // 6064h, increments
    std::int32_t actualVelocity = 0;  // 606Ch, increments/s (PROFIdrive: NIST_A)
    State state = State::NotReady;
    std::string fault;                // why it is in fault
};

class VirtualDrive {
public:
    explicit VirtualDrive(DriveSetup setup = {}, bool profidrive = false);
    // One cycle of 'dt' seconds with the PLC's command.
    DriveStatus step(const DriveCommand& command, double dt);
    double position() const { return m_position; }  // units
    double velocity() const { return m_velocity; }
    State state() const { return m_state; }
    bool homed() const { return m_homed; }
    // A fault from outside (a limit switch, an overload, the simulation's collision).
    void raiseFault(const std::string& why);
    // The axis put somewhere by the simulation (no motion).
    void setPosition(double units) { m_position = units; }

private:
    void stateMachine(std::uint16_t cw);
    void move(const DriveCommand& c, double dt);
    std::uint16_t statusWord() const;

    DriveSetup m_setup;
    bool m_profidrive = false;
    State m_state = State::NotReady;
    double m_position = 0.0, m_velocity = 0.0, m_target = 0.0, m_setPoint = 0.0;
    double m_time = 0.0;
    std::uint16_t m_lastCw = 0;
    bool m_ack = false, m_reached = true, m_limit = false, m_homed = false, m_homing = false, m_homingDone = false, m_warning = false;
    std::string m_fault;
};

// The control words a PLC writes to bring a CiA 402 drive up (shutdown, switch on, enable operation)
// and the status word's state.
constexpr std::uint16_t kShutdown = 0x0006, kSwitchOn = 0x0007, kEnableOperation = 0x000F, kFaultReset = 0x0080, kQuickStop = 0x0002;
State stateOf(std::uint16_t statusWord);

}  // namespace ctrl3d::core::drive
