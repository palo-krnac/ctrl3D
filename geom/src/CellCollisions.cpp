#include "ctrl3d/geom/CellCollisions.h"

#include <algorithm>

namespace ctrl3d::geom {

CellCollisions::CellCollisions(const core::Document& assembly, const AssemblyResult& built, std::vector<core::JointId> driven)
    : m_built(built),
      m_components(assembly.components()),
      m_joints(assembly.joints()),
      m_driven(std::move(driven)),
      m_checker(std::make_unique<CollisionChecker>()) {
    // What the driven joints move: every component that goes elsewhere when they all turn a little.
    std::vector<double> now;
    for (core::JointId id : m_driven) {
        double v = 0.0;
        for (const auto& j : m_joints) {
            if (j.id == id) v = j.value;
        }
        now.push_back(v);
    }
    std::vector<double> nudged = now;
    for (double& v : nudged) v += 7.0;
    const auto a = placed(now), b = placed(nudged);
    for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) {
        if (!(a[i].placement == b[i].placement)) m_movers.push_back(a[i].id);
    }
    // Touching as the cell stands is how it is meant to be (a tool on its flange); so is a joint's pair.
    m_ignored = m_checker->check(m_built.mesh, m_built.parts, m_components, m_components, m_movers, {});
    for (const auto& j : m_joints) m_ignored.push_back({std::min(j.base, j.moving), std::max(j.base, j.moving)});
}

CellCollisions::~CellCollisions() = default;

std::vector<core::Component> CellCollisions::placed(const std::vector<double>& values) const {
    std::vector<core::Joint> joints = m_joints;
    for (std::size_t k = 0; k < m_driven.size() && k < values.size(); ++k) core::driveJoint(joints, m_driven[k], values[k]);
    std::vector<core::Component> components = m_components;
    core::applyJoints(components, joints);
    return components;
}

std::vector<CollisionPair> CellCollisions::hits(const std::vector<double>& values) {
    if (m_movers.empty()) return {};
    return m_checker->check(m_built.mesh, m_built.parts, m_components, placed(values), m_movers, m_ignored);
}

bool CellCollisions::clear(const std::vector<double>& values) { return hits(values).empty(); }

}  // namespace ctrl3d::geom
