#include "ctrl3d/geom/CellCollisions.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::geom {

CellCollisions::CellCollisions(const core::Document& assembly, const AssemblyResult& built, std::vector<core::JointId> driven, double clearance,
                               FreeLinks freeLinks, std::vector<CollisionPair> skip)
    : m_built(built),
      m_components(assembly.components()),
      m_joints(assembly.joints()),
      m_driven(std::move(driven)),
      m_freeLinks(std::move(freeLinks)),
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
    // Touching as the cell stands is how it is meant to be when the two go together (a tool on its
    // flange); an arm standing in a wall is not. A joint's pair is left out too.
    const auto at = [](const std::vector<core::Component>& list, core::ComponentId id) -> const core::Transform* {
        for (const auto& c : list) {
            if (c.id == id) return &c.placement;
        }
        return nullptr;
    };
    const auto together = [&](core::ComponentId x, core::ComponentId y) {
        const auto *xa = at(a, x), *ya = at(a, y), *xb = at(b, x), *yb = at(b, y);
        if (!xa || !ya || !xb || !yb) return false;
        const auto ra = xa->inverse() * *ya, rb = xb->inverse() * *yb;
        for (int k = 0; k < 12; ++k) {
            if (std::abs(ra.m[k] - rb.m[k]) > 1e-6 * (k % 4 == 3 ? 1000.0 : 1.0)) return false;
        }
        return true;
    };
    for (const auto& pair : m_checker->check(m_built.mesh, m_built.parts, m_components, m_components, m_movers, {})) {
        // Two moving parts touching as the cell stands are made to (a tool on its flange, a delta's rod
        // in its ball joints); a moving part in something that stands is not.
        const bool bothMove = std::find(m_movers.begin(), m_movers.end(), pair.a) != m_movers.end() &&
                              std::find(m_movers.begin(), m_movers.end(), pair.b) != m_movers.end();
        if (together(pair.a, pair.b) || bothMove) m_ignored.push_back(pair);
        else m_restHits.push_back(pair);
    }
    for (const auto& j : m_joints) m_ignored.push_back({std::min(j.base, j.moving), std::max(j.base, j.moving)});
    m_ignored.insert(m_ignored.end(), skip.begin(), skip.end());
    if (clearance > 0.0) {
        m_gapChecker = std::make_unique<CollisionChecker>();
        m_gapChecker->setClearance(clearance);
        for (const auto& pair : m_gapChecker->check(m_built.mesh, m_built.parts, m_components, m_components, m_movers, {})) {
            const bool bothMove = std::find(m_movers.begin(), m_movers.end(), pair.a) != m_movers.end() &&
                                  std::find(m_movers.begin(), m_movers.end(), pair.b) != m_movers.end();
            if (together(pair.a, pair.b) || bothMove) m_gapIgnored.push_back(pair);
        }
        m_gapIgnored.insert(m_gapIgnored.end(), m_ignored.begin(), m_ignored.end());
        for (std::size_t i = 0; i < m_movers.size(); ++i) {
            for (std::size_t j = i + 1; j < m_movers.size(); ++j) m_gapIgnored.push_back({m_movers[i], m_movers[j]});
        }
    }
}

CellCollisions::~CellCollisions() = default;

std::vector<core::Component> CellCollisions::placed(const std::vector<double>& values) const {
    std::vector<core::Joint> joints = m_joints;
    for (std::size_t k = 0; k < m_driven.size() && k < values.size(); ++k) core::driveJoint(joints, m_driven[k], values[k]);
    std::vector<core::Component> components = m_components;
    if (m_freeLinks) {
        // Free links first: joints on them (a delta's flange) follow.
        for (const auto& [id, placement] : m_freeLinks(values)) {
            for (auto& c : components) {
                if (c.id == id) c.placement = placement;
            }
        }
    }
    core::applyJoints(components, joints);
    return components;
}

std::vector<CollisionPair> CellCollisions::hits(const std::vector<double>& values) {
    if (m_movers.empty()) return {};
    const auto now = placed(values);
    auto out = m_checker->check(m_built.mesh, m_built.parts, m_components, now, m_movers, m_ignored);
    if (out.empty() && m_gapChecker) out = m_gapChecker->check(m_built.mesh, m_built.parts, m_components, now, m_movers, m_gapIgnored);
    return out;
}

bool CellCollisions::clear(const std::vector<double>& values) { return hits(values).empty(); }

}  // namespace ctrl3d::geom
