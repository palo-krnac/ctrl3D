#pragma once

// The robot controllers' own interfaces for moving a real robot from outside, as messages: what the
// controller sends (its axes where they are) and what goes back (where they go next). The sockets
// are the caller's; these only read and write the bytes.
//
//   KUKA RSI (RSI-Ethernet, UDP, every 4 or 12 ms; the robot asks, we answer at once): XML <Rob> in,
//     <Sen> out with axis corrections (AKorr) and the IPOC echoed.
//   ABB EGM (UDP, 4 ms; the robot sends EgmRobot, we answer EgmSensor): protobuf, joint targets.
//   FANUC Stream Motion (UDP, 8 ms, port 60015; we start it, the robot sends its status and we
//     answer each with the next command): big-endian binary packets.
//   Universal Robots (TCP): a URScript program (port 30002) moving through the points with servoj,
//     and the real-time port (30003) whose packets carry where the joints are.
//
// Tried against simulated controllers here, not yet against real ones: run a new link slowly (T1,
// reduced speed) and with a hand on the stop.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ctrl3d::core::robot {

// KUKA RSI.
struct RsiState {
    long long ipoc = 0;            // the controller's time stamp, echoed back
    std::vector<double> axes;      // AIPos A1..A6, degrees (empty when not sent)
    std::vector<double> cartesian; // RIst X Y Z A B C (empty when not sent)
};
std::optional<RsiState> rsiParse(const std::string& xml);
// The answer: corrections of the axes (degrees, AKorr, relative to where they are) and the IPOC.
std::string rsiReply(long long ipoc, const std::vector<double>& correction, bool stop = false);
// The corrections towards a target: each axis no more than 'step' degrees this cycle.
std::vector<double> rsiCorrection(const std::vector<double>& actual, const std::vector<double>& target, double step);

// ABB EGM (the subset of egm.proto used for joint motion).
struct EgmRobot {
    std::uint32_t seqno = 0, tm = 0;
    std::vector<double> joints;  // feedback, degrees
};
std::optional<EgmRobot> egmParseRobot(const std::string& bytes);
std::string egmSensor(std::uint32_t seqno, std::uint32_t tm, const std::vector<double>& joints);  // planned joints, degrees
// For a simulated controller: an EgmRobot message, and reading the sensor's.
std::string egmRobot(std::uint32_t seqno, std::uint32_t tm, const std::vector<double>& joints);
std::optional<EgmRobot> egmParseSensor(const std::string& bytes);

// FANUC Stream Motion.
struct StreamStatus {
    std::uint32_t sequence = 0;
    std::uint8_t status = 0;  // bit 0 ready for commands, bit 1 command received, bit 2 system ready, bit 3 in motion
    std::uint32_t time = 0;   // ms
    std::vector<double> cartesian, joints;  // 9 each (mm, degrees)
};
std::string streamStart();
std::string streamStop();
std::string streamCommand(std::uint32_t sequence, const std::vector<double>& joints, bool last);
std::optional<StreamStatus> streamParseStatus(const std::string& bytes);
// For a simulated controller.
std::string streamStatus(std::uint32_t sequence, std::uint8_t status, const std::vector<double>& joints);
struct StreamCommand {
    std::uint32_t type = 0, sequence = 0;
    bool last = false;
    std::vector<double> joints;
};
std::optional<StreamCommand> streamParse(const std::string& bytes);

// Universal Robots.
// A script that goes through the joint points (degrees), 'dt' s apart, with servoj.
std::string urServoScript(const std::vector<std::vector<double>>& points, double dt, const std::string& name = "ctrl3d_move");
// The joints (degrees) from a real-time (port 30003) packet: q_actual.
std::optional<std::vector<double>> urRealtimeJoints(const std::string& packet);
std::string urRealtimePacket(const std::vector<double>& joints);  // a simulated one

}  // namespace ctrl3d::core::robot
