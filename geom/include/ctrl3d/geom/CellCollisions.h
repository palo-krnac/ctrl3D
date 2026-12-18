#pragma once

// A robot cell asked whether it is clear for given values of some of its joints (a robot's axes,
// its external axes): those joints set, everything they carry moved, and every moving component
// checked against the rest - components joined by a joint, and those already touching as the
// cell stands, left out. For the collision-free planner and for checking a run.

#include <functional>
#include <memory>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"

namespace ctrl3d::geom {

class CellCollisions {
public:
    // 'built' is the assembly as it stands; 'driven' the joints given values, in order.
    // 'clearance' mm: nearer than that counts as a collision (pairs already that near as the cell
    // stands are left out).
    // 'freeLinks': components no joint places, where they stand for the values (a delta's rods).
    using FreeLinks = std::function<std::vector<std::pair<core::ComponentId, core::Transform>>(const std::vector<double>&)>;
    // 'skip': pairs never checked (the cell's collision map).
    CellCollisions(const core::Document& assembly, const AssemblyResult& built, std::vector<core::JointId> driven, double clearance = 0.0,
                   FreeLinks freeLinks = {}, std::vector<CollisionPair> skip = {});
    ~CellCollisions();

    bool clear(const std::vector<double>& values);
    // The pairs that run into each other at those values.
    std::vector<CollisionPair> hits(const std::vector<double>& values);
    const std::vector<core::ComponentId>& movers() const { return m_movers; }
    // What moves and already runs into what stands, as the cell stands now (not left out).
    const std::vector<CollisionPair>& restHits() const { return m_restHits; }

private:
    std::vector<core::Component> placed(const std::vector<double>& values) const;

    const AssemblyResult& m_built;
    std::vector<core::Component> m_components;
    std::vector<core::Joint> m_joints;
    std::vector<core::JointId> m_driven;
    FreeLinks m_freeLinks;
    std::vector<core::ComponentId> m_movers;
    std::vector<CollisionPair> m_ignored;
    std::vector<CollisionPair> m_restHits;
    std::unique_ptr<CollisionChecker> m_checker;
    // With a clearance: kept between what moves and what stands (the robot's own links only must not cross).
    std::unique_ptr<CollisionChecker> m_gapChecker;
    std::vector<CollisionPair> m_gapIgnored;
};

}  // namespace ctrl3d::geom
