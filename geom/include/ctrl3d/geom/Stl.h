#pragma once

#include <string>

#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Writes a mesh as a binary STL file (UTF-8 path), in millimetres, for 3D
// printing. Facet normals come from the triangles, which the kernel orders
// to look outwards. Triangles without area are left out. False when the mesh
// is empty or the file cannot be written.
bool writeStl(const Mesh& mesh, const std::string& path);

// How finely a shape is split into triangles for printing: finer than any
// display quality, since the printer shows every facet.
MeshQuality printQuality();

}  // namespace ctrl3d::geom
