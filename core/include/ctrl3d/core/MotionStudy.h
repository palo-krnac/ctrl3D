#pragma once

// A motion study (R7): the assembly moving over time - its joints driven by a drive train's move
// profile (an element's travel or a shaft's turning bound to a joint, scaled) or going through its
// poses; the frames of that motion at a frame rate, with the drive's values at each frame for the
// picture, kept in the assembly by name.

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Motion.h"

namespace ctrl3d::core::study {

// A joint driven by an element of the drive train: its value = offset + scale x the element's
// 'quantity' - "position" (its output's travel: mm for a linear one, degrees for a rotary one) or
// "angle" (its input shaft's turning, degrees).
struct Binding {
    JointId joint = 0;
    std::string element;
    std::string quantity = "position";
    double scale = 1.0;
    double offset = 0.0;
};

struct Study {
    std::string name = "Study";
    std::string drive;    // a drive train kept in the assembly; empty: through the poses
    std::string program;  // a robot program kept in the assembly (it moves the robot); empty: none
    motion::MoveProfile profile;
    std::vector<Binding> bindings;
    double fps = 30.0;
};

// A part carried: it stays where it is on its holder (a robot's flange link) while that moves.
struct Carry {
    ComponentId part = 0, holder = 0;
    Transform offset;  // the part in the holder's frame (no holder: where it was put down, in the world)
};

struct Frame {
    double t = 0.0;
    std::vector<Carry> carried;  // the parts a robot holds then
    std::vector<ComponentId> hidden;  // parts not there then (a simulation's show and hide)
    std::vector<std::pair<JointId, double>> values;  // the bound joints (or every joint of the poses)
    // The drive's values then (none through poses): its moving element's position and speed, the
    // motor's speed, torque and power, a winder's diameter and tension.
    double position = 0.0, speed = 0.0, motorSpeed = 0.0, motorTorque = 0.0, motorPower = 0.0, diameter = 0.0, tension = 0.0;
};
struct Timeline {
    double duration = 0.0;
    std::vector<Frame> frames;
    std::string element;  // the drive's moving element
    bool linear = true;
    std::vector<std::string> problems, warnings;
};

// The frames of a study driven by its drive train ('model'), every 1/fps seconds.
Timeline timeline(const Study& study, const motion::Model& model);
// The frames of the motion through the poses.
Timeline posesTimeline(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double fps);
// The joints at a frame: the bound ones set (within their limits), the ones they drive following.
std::vector<Joint> jointsAt(const std::vector<Joint>& joints, const Frame& frame);
// The components at a frame: the joints' set, the carried parts on their holders.
std::vector<Component> componentsAt(const std::vector<Component>& components, const std::vector<Joint>& joints, const Frame& frame);
// Parts a frame hides ('now' hidden, 'original' not) put far out of the way: for collisions and
// views that cannot leave them out.
void putAwayHidden(std::vector<Component>& now, const std::vector<Component>& original);
// The frame at time t (the nearest before it).
std::size_t frameAt(const Timeline& timeline, double t);

std::string studyText(const Study& study);
std::optional<Study> studyFromText(const std::string& text);
constexpr const char* kStudyProperty = "Study ";

}  // namespace ctrl3d::core::study
