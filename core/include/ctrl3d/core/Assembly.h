#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace ctrl3d::core {

using ComponentId = std::uint64_t;

// A rigid placement: a rotation followed by a translation, in millimetres.
// Stored as the three rows of [R | t].
struct Transform {
    std::array<double, 12> m = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

    static Transform translation(double x, double y, double z);
    // Rotation about an axis through the origin; the axis need not be unit length.
    static Transform rotation(double ax, double ay, double az, double radians);

    // The placement that applies 'first' and then this one.
    Transform operator*(const Transform& first) const;
    std::array<double, 3> apply(const std::array<double, 3>& point) const;
    Transform inverse() const;

    bool operator==(const Transform&) const = default;
};

// One part, solid or sub-assembly placed in an assembly. Several components
// may use the same file: they are instances of one part.
struct Component {
    ComponentId id = 0;
    std::string name;
    // The file this component shows: a ctrl3CAD part (.ctrl3d), a ctrl3CAD
    // assembly (.ctrl3dasm), plain geometry (.step, .stp, .brep, .brp) or a mesh (.stl).
    std::string path;
    Transform placement;
    std::uint32_t color = 0;  // 0xFFRRGGBB override; 0 = the part's own look
    bool fixed = false;       // cannot be moved
    bool hidden = false;

    bool operator==(const Component&) const = default;
};

using MateId = std::uint64_t;

// What a mate holds on to on a component: a flat face (a point on it and its
// outward normal), the axis of a round face (a point on it and its
// direction), a line (a straight edge, or an axis taken as a line) or a point
// (a corner, the centre of a round edge). Kept in the component's own coordinates, so it stays valid
// when the component moves.
struct MateAnchor {
    enum class Kind { Plane, Axis, Line, Point };
    ComponentId component = 0;
    Kind kind = Kind::Plane;
    std::array<double, 3> point = {0, 0, 0};
    std::array<double, 3> direction = {0, 0, 1};
    // Axis and Line: the radius of the round face, for a tangent mate. 0 when
    // it is not known (files from before tangent mates).
    double radius = 0.0;

    bool operator==(const MateAnchor&) const = default;
};

// A relation between two components.
//   Coincident: two flat faces lie in one plane, facing each other
//               (or the same way when 'aligned').
//   Distance:   as Coincident, 'distance' millimetres apart.
//               With a line or a point on either side: a point lies in the face, on
//               the line or on the other point, a line in the face or on the other
//               line; Distance keeps them that far apart (from a face on the side its
//               normal looks to, or behind it when 'aligned').
//   Concentric: two round faces share their axis; a point lies on it.
//   Parallel, Perpendicular, Angle: only the directions count (normals of
//               flat faces, axes of round ones): parallel, square to each
//               other, or 'angle' degrees apart. The components stay free
//               to slide. A line against a flat face is measured as one sees
//               it: parallel when it runs along the face. An Axis there
//               (files from before lines) counts by the normal of the face.
//   Tangent:    a round face touches a flat one (its axis runs along the
//               face, one radius above it) or another round one (the axes
//               are parallel and the radii apart; with 'aligned' one sits
//               inside the other and they touch from within).
struct Mate {
    enum class Type { Coincident, Distance, Concentric, Parallel, Perpendicular, Angle, Tangent };
    MateId id = 0;
    Type type = Type::Coincident;
    std::string name;
    MateAnchor a;
    MateAnchor b;
    double distance = 0.0;
    double angle = 0.0;  // Angle only: degrees between the two directions, 0..180
    bool aligned = false;
    bool suppressed = false;

    bool operator==(const Mate&) const = default;
};

// The name of a mate type as it is written to files, and back.
const char* toString(Mate::Type type);
const char* toString(MateAnchor::Kind kind);
bool anchorKindFromString(const std::string& text, MateAnchor::Kind& kind);
bool mateTypeFromString(const std::string& text, Mate::Type& type);

// Whether the mate can hold on to these two things; a sentence when it cannot.
const char* mateProblem(Mate::Type type, const MateAnchor& a, const MateAnchor& b);

// Moves the components that are not fixed so that every mate holds, moving
// them as little as possible. 'held' (0 for none) is a component that should
// stay where it is as far as the mates allow, for example the one being
// dragged. Returns false and leaves the components untouched when the mates
// cannot all be met; 'error' then says why.
bool solveMates(std::vector<Component>& components, const std::vector<Mate>& mates,
                ComponentId held = 0, std::string* error = nullptr);

using JointId = std::uint64_t;

// A joint: one component ('moving') turns about an axis of another ('base')
// or slides along it, by 'value' (degrees or millimetres), between 'low' and
// 'high'. Unlike a mate it is not solved for: the place of the moving
// component follows from the base, the value and where it stood against the
// base when the joint was made ('rest'). Joints in a row make an arm: each
// base may itself be moved by another joint.
struct Joint {
    enum class Type { Revolute, Prismatic };
    JointId id = 0;
    Type type = Type::Revolute;
    std::string name;
    ComponentId base = 0;
    ComponentId moving = 0;
    // The axis, in the base component's own coordinates.
    std::array<double, 3> point = {0, 0, 0};
    std::array<double, 3> direction = {0, 0, 1};
    // The moving component in the base's coordinates at value 0.
    Transform rest;
    double value = 0.0;
    double low = -180.0;
    double high = 180.0;
    // A coupling: when 'driver' names another joint, this one is not free
    // but follows it, value = offset + ratio * the driver's value. Two
    // revolute joints are a pair of gears (ratio -z1/z2), a revolute driving
    // a prismatic one a screw (millimetres per degree), a prismatic driving a
    // revolute one a rack and pinion (degrees per millimetre).
    JointId driver = 0;
    double ratio = 1.0;
    double offset = 0.0;
    // The fastest it may move, degrees or millimetres a second; 0: not said.
    double speed = 0.0;

    bool operator==(const Joint&) const = default;
};

// Gives every driven joint the value its driver calls for, drivers before
// what they drive, each within its own limits. A joint whose driver is not
// among the joints stays as it is.
void resolveDrivenJoints(std::vector<Joint>& joints);

// Sets a joint to a value. A driven joint cannot be set by itself: its
// driver (and the driver's driver) is set to what brings it there, and
// everything driven follows.
void driveJoint(std::vector<Joint>& joints, JointId id, double value);

const char* toString(Joint::Type type);
bool jointTypeFromString(const std::string& text, Joint::Type& type);

// A joint between two components as they stand now, about an axis given in
// the assembly's coordinates; its value is 0 here.
Joint makeJoint(Joint::Type type, const Component& base, const Component& moving,
                const std::array<double, 3>& point, const std::array<double, 3>& direction);

// Puts every moving component where its joint says, bases before what they
// carry. A joint whose components are missing, or that would close a loop,
// is left out.
void applyJoints(std::vector<Component>& components, const std::vector<Joint>& joints);

// Inverse kinematics: changes the values of the joints that carry 'tip' (its
// own joint and those of the bases up the chain) so that the point 'local'
// of that component comes to 'target' in the assembly, as near as the
// limits and the reach of the chain allow. Each joint in turn is moved to
// bring the point closest, from the tip towards the foot, round after
// round. Returns the distance that is left; 'joints' start from the values
// they have, so a small move of the target gives a small move of the arm.
double reachPoint(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip,
                  const std::array<double, 3>& local, const std::array<double, 3>& target,
                  double tolerance = 0.01, int rounds = 80);

// How many joints carry a component: the length of the chain above it.
std::size_t jointChainLength(const std::vector<Joint>& joints, ComponentId tip);

// How much of a target reachFrame is to meet: the place alone; the place with the tool's Z axis
// pointing the target's way, free to turn about it (a drill, a torch); or the whole frame.
enum class ReachHold { Place, Axis, Frame };
struct ReachOptions {
    ReachHold hold = ReachHold::Frame;
    double tolerance = 0.01;       // mm
    double angleTolerance = 0.01;  // degrees
    int rounds = 120;
    // Tries again from other stands of the arm when the way from here ends short of the target.
    // Off to follow a hand or a path: the arm then never jumps to another stand.
    bool elsewhere = true;
};
struct ReachResult {
    double distance = 0.0;  // left to the target, mm
    double angle = 0.0;     // left to its direction, degrees (0 when only the place counts)
    bool reached = false;
};
// Inverse kinematics with the tool's direction: changes the free joints that carry 'tip' (the
// drivers of driven ones too) so that the frame 'tool' of that component comes to 'target' in the
// assembly. Damped least squares within the joints' limits, from the values they have.
ReachResult reachFrame(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip,
                       const Transform& tool, const Transform& target, const ReachOptions& options = {});

// The same, going there in a straight line and turning evenly on the way: the arm keeps its stand
// (elbow, wrist), so a pose saved there can be reached in a line. Where the line cannot be followed
// it stops, and what is left to the target is returned.
ReachResult reachStraight(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip,
                          const Transform& tool, const Transform& target);

// Where a frame of a component stands in the assembly for these joints. Only the chain that carries
// it is worked out, whatever the size of the assembly.
Transform carriedFrame(const std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip,
                       const Transform& tool = Transform{});

// The point an arm works with, kept in the assembly's properties: a frame of the component at its
// end (its Z the way the tool points).
struct ToolPoint {
    ComponentId tip = 0;
    Transform frame;
    bool operator==(const ToolPoint&) const = default;
};
constexpr const char* kToolPointProperty = "Tool point";
std::string toolPointText(const ToolPoint& tool);
// The one kept, when its component is there and a joint carries it; otherwise the end of the longest
// chain of joints (tip 0 when no joint moves anything).
ToolPoint toolPointOf(const std::map<std::string, std::string>& properties, const std::vector<Component>& components,
                      const std::vector<Joint>& joints);

using PoseId = std::uint64_t;

// A pose: the values of the joints at one moment, kept by name. Poses in a
// row are a motion: the assembly goes from each to the next in 'seconds'
// (the time to reach this pose from the one before it), and stands in it for
// 'hold' seconds.
struct Pose {
    // How it is arrived in: stopping gently, running through without a stop, or at an even speed all
    // the way from the pose before.
    enum class Arrive { Stop, Through, Even };
    PoseId id = 0;
    std::string name;
    double seconds = 1.0;
    // A joint a pose leaves out has no key there: it runs on between the poses that name it.
    std::vector<std::pair<JointId, double>> values;
    double hold = 0.0;
    Arrive arrive = Arrive::Stop;
    // The way here: every joint by itself, or the frame 'tool' of component 'tip' in a straight line,
    // turning evenly.
    bool straight = false;
    ComponentId tip = 0;
    Transform tool;

    bool operator==(const Pose&) const = default;
};
const char* toString(Pose::Arrive arrive);
bool arriveFromString(const std::string& text, Pose::Arrive& arrive);

// How long the motion through the poses takes: the first pose is at time 0.
double motionSeconds(const std::vector<Pose>& poses);
// When each pose is reached.
std::vector<double> poseTimes(const std::vector<Pose>& poses);

// The joints as they stand 'time' seconds into the motion; values stay within the joints' limits and
// driven joints follow. Straight ways need the components (without them the joints go by themselves).
std::vector<Joint> jointsAt(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double time,
                            const std::vector<Component>* components = nullptr);

// The joints with the values of one pose.
std::vector<Joint> jointsInPose(const std::vector<Joint>& joints, const Pose& pose);

// The motion looked over: how fast each joint gets and when, against its speed; and the poses the
// straight way to which the arm cannot follow, with how far off it gets.
struct MotionReport {
    struct Peak {
        JointId joint = 0;
        double speed = 0.0, time = 0.0;  // the fastest, degrees or mm a second, and when
        bool over = false;
    };
    struct Stray {
        PoseId pose = 0;
        double time = 0.0, distance = 0.0, angle = 0.0;
    };
    double seconds = 0.0;
    std::vector<Peak> peaks;  // of the free joints and the driven ones, in order
    std::vector<Stray> strays;
};
MotionReport checkMotion(const std::vector<Joint>& joints, const std::vector<Pose>& poses, const std::vector<Component>& components);
// The poses with the times that take each way as fast as the joints' speeds allow. A way on which no
// joint with a speed moves keeps its time.
std::vector<Pose> fitPoseTimes(const std::vector<Joint>& joints, std::vector<Pose> poses, const std::vector<Component>& components);
// Moves a pose to another moment: the way to it takes longer or shorter, and with 'keepNext' the way
// from it makes up for it, so what follows stays where it is.
void movePose(std::vector<Pose>& poses, PoseId id, double time, bool keepNext);
// Puts a pose with the joints as the motion has them at 'time' in between, without changing how
// long the motion takes; past the end it is added there. Returns its place in the row.
std::size_t insertPose(std::vector<Pose>& poses, const std::vector<Joint>& joints, double time,
                       const std::vector<Component>* components = nullptr);

// What kind of file a component path names, by its extension.
// Mesh: triangles only (an STL file: a robot's link, a scanned part), shown and checked for collisions
// but not exported as a solid or drawn.
enum class ComponentKind { Part, Assembly, Solid, Mesh, Unknown };
ComponentKind componentKind(const std::string& path);

}  // namespace ctrl3d::core
