#pragma once

// Spray painting simulated: a gun (a cone along its Z) moved over the work deposits paint on the
// faces it reaches - most on its axis, less towards the cone's edge (a Gaussian), less the farther
// off (the square of the distance) and the more slanted the face (its cosine). The work's surface
// is cut into small triangles, each with its film thickness, for the picture and the numbers.
// What hides a face from the gun is not taken into account.

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/geom/AssemblyModel.h"

namespace ctrl3d::geom {

struct PaintGun {
    double angle = 40.0;      // the cone's full angle, degrees
    double rate = 20.0;       // µm per second on a face square to the axis, 'distance' away
    double distance = 200.0;  // mm, the gun's working distance
    double range = 600.0;     // mm: beyond this nothing arrives
};

struct PaintResult {
    Mesh mesh;                       // the work cut into small triangles (assembly coordinates)
    std::vector<double> thickness;   // µm, per triangle of 'mesh'
    std::vector<double> area;        // mm2, per triangle
    double minimum = 0, mean = 0, maximum = 0;  // µm over the painted work (area-weighted mean)
    double covered = 0;              // share of the area with at least 'wanted' µm (0..1)
    double totalArea = 0;            // mm2
};

// 'targets': the components painted; 'gun': the gun's pose at each sample (its Z the spray's way),
// 'dt' s apart; 'cell': the largest triangle edge, mm.
// With 'facing', the numbers only over the faces turned within 60 degrees of it (the side painted).
PaintResult paintSimulation(const AssemblyResult& built, const std::vector<core::ComponentId>& targets, const std::vector<core::Transform>& gun,
                            double dt, const PaintGun& settings, double cell = 5.0, double wanted = 0.0,
                            const std::optional<std::array<double, 3>>& facing = std::nullopt);

// A colour for a thickness: blue (none) through green (wanted) to red (twice or more).
std::uint32_t paintColor(double thickness, double wanted);

}  // namespace ctrl3d::geom
