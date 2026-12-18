#pragma once

// A robot cell asked whether it is clear for given values of some of its joints (a robot's axes,
// its external axes): those joints set, everything they carry moved, and every moving component
// checked against the rest - components joined by a joint, and those already touching as the
// cell stands, left out. For the collision-free planner and for checking a run.

#include <memory>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"

namespace ctrl3d::geom {

class CellCollisions {
public:
    // 'built' is the assembly as it stands; 'driven' the joints given values, in order.
    CellCollisions(const core::Document& assembly, const AssemblyResult& built, std::vector<core::JointId> driven);
    ~CellCollisions();

    bool clear(const std::vector<double>& values);
    // The pairs that run into each other at those values.
    std::vector<CollisionPair> hits(const std::vector<double>& values);
    const std::vector<core::ComponentId>& movers() const { return m_movers; }

private:
    std::vector<core::Component> placed(const std::vector<double>& values) const;

    const AssemblyResult& m_built;
    std::vector<core::Component> m_components;
    std::vector<core::Joint> m_joints;
    std::vector<core::JointId> m_driven;
    std::vector<core::ComponentId> m_movers;
    std::vector<CollisionPair> m_ignored;
    std::unique_ptr<CollisionChecker> m_checker;
};

}  // namespace ctrl3d::geom
