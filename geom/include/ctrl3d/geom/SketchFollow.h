#pragma once

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Whether a sketch is tied to the body: drawn on one of its faces, or
// dimensioned from its corners and edges.
bool followsModel(const core::Sketch& sketch);

// Brings a sketch up to date with the body it is tied to. 'body' is the body
// as it is just before the sketch, as a mesh.
//
// A sketch drawn on a face moves with that face as long as the face stays
// parallel to where it was. Fixed points and edges that its dimensions were
// taken from move to where those corners and edges are now, and the sketch
// is solved again so that its dimensions hold from the new places.
//
// Returns true when the sketch changed. A tie that can no longer be followed
// (the face or edge is gone, the face has tilted) is left as it is; when the
// dimensions cannot hold from the new places, 'error' says so and the
// geometry stays where it was.
bool followModel(const Mesh& body, core::Sketch& sketch, std::string* error = nullptr);

}  // namespace ctrl3d::geom
