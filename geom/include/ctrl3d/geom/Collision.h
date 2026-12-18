#pragma once

#include <memory>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Two components whose bodies run into each other.
struct CollisionPair {
    core::ComponentId a = 0;
    core::ComponentId b = 0;

    bool operator==(const CollisionPair&) const = default;
};

// Finds components of an assembly that run into each other, from the mesh
// the assembly is shown with. Each component's triangles are kept in its own
// coordinates with a tree of boxes over them, made the first time the
// component comes near another one and kept while its part of the mesh has
// the same size; so asking again with the components somewhere else (a
// joint moved, a frame of a motion) costs only the pairs that are close.
//
// Meshes are flat pieces laid over round surfaces, so a pin in its hole
// already cuts into the hole's facets a little. Two bodies count as
// colliding only when they go into each other deeper than the meshes can be
// off: faces that touch, and round faces that fit, do not.
class CollisionChecker {
public:
    CollisionChecker();
    ~CollisionChecker();
    CollisionChecker(const CollisionChecker&) = delete;
    CollisionChecker& operator=(const CollisionChecker&) = delete;

    // Forgets every component: for another assembly.
    void clear();
    // A gap to keep: components nearer than this count as colliding too (0: only going into each other).
    void setClearance(double mm);
    double clearance() const;

    // 'mesh' and 'parts' are the assembly with its components at 'shown';
    // the question is asked for the components at 'now'. Only pairs with at
    // least one of 'movers' are looked at (all pairs when it is empty), and
    // none of 'ignored' (in either order). 'relativeDeflection' is the mesh
    // quality the parts were meshed with.
    std::vector<CollisionPair> check(const Mesh& mesh, const std::vector<AssemblyPart>& parts,
                                     const std::vector<core::Component>& shown,
                                     const std::vector<core::Component>& now,
                                     const std::vector<core::ComponentId>& movers,
                                     const std::vector<CollisionPair>& ignored, double relativeDeflection = 0.001);

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

}  // namespace ctrl3d::geom
