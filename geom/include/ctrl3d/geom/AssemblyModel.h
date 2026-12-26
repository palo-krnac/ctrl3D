#pragma once

#include <array>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Sensor.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {

// Reads a ctrl3CAD part or assembly file into a document. Supplied by the
// caller so this layer does not depend on the file format.
using DocumentLoader =
    std::function<bool(const std::string& path, core::Document& document, std::string& error)>;

// Where one component lies in the mesh of the assembly: its run of vertices,
// triangles and edges. With it a moved component can be shown by changing
// its own part of the mesh instead of putting the assembly together again.
struct AssemblyPart {
    core::ComponentId component = 0;
    std::size_t firstVertex = 0, vertices = 0;
    std::size_t firstTriangle = 0, triangles = 0;
    std::size_t firstEdge = 0, edges = 0;
};

struct AssemblyResult {
    Mesh mesh;                                   // every visible component, placed
    std::vector<AssemblyPart> parts;             // of the visible top-level components
    std::vector<core::ComponentId> faceComponent; // per face of the mesh: the top-level component
    double volume = 0.0;                         // mm3, visible and hidden components alike
    double massGrams = 0.0;                      // of the parts that have a material
    std::map<core::ComponentId, double> componentGrams;  // each top-level component's mass
    std::vector<std::string> errors;
};

// What a mate can hold on to on a face of a mesh: the plane of a flat face
// (a point on it and its outward normal) or the axis of a round one (a point
// on the axis and its direction), in the coordinates of the mesh. The
// component is left unset. Nothing for other kinds of faces.
std::optional<core::MateAnchor> faceAnchor(const Mesh& mesh, int face);
// The same of an edge: a straight one is a line (its middle and direction), a
// circle or a part of one an axis through its centre, with its radius.
// Nothing for other curves.
std::optional<core::MateAnchor> edgeAnchor(const Mesh& mesh, int edge);

// Builds the picture of an assembly. Each file is loaded, built and meshed
// once and then placed for every component that uses it; the cache lives as
// long as the builder, and a file is read again when it changed on disk.
class AssemblyBuilder {
public:
    AssemblyBuilder(Kernel& kernel, DocumentLoader loader);

    AssemblyResult build(const core::Document& assembly, const MeshQuality& quality = {});
    // The visible components as exact solids, each in its place, kept side by
    // side as one shape for export. Null when there is nothing to export or
    // the kernel is not exact; 'errors' receives what could not be read.
    Shape solids(const core::Document& assembly, std::vector<std::string>& errors);
    // The visible components in a STEP file: every part once with its name, colour and places, the
    // sub-assemblies as such. False when nothing could be written.
    bool exportStep(const core::Document& assembly, const std::string& path, std::vector<std::string>& errors);
    // The same for a drawing: threads left out and noted (BuildOptions::cosmeticThreads), and the
    // parts a section does not cut (screws, pins, shafts: ISO 128-50) kept apart. No meshes.
    struct DrawingSolids {
        Shape cut;                // the parts a section cuts, side by side
        std::vector<std::string> cutMaterials;  // the material id of each solid of 'cut', in order
        std::vector<Shape> whole; // each part it leaves whole, in its place
        std::vector<BuildResult::ThreadMark> threads;  // placed
        // Each top-level component's solids in its place (a sub-assembly's together), for
        // pointing at it.
        std::map<core::ComponentId, Shape> components;
    };
    DrawingSolids drawingSolids(const core::Document& assembly, std::vector<std::string>& errors);
    // One file by itself, in coordinates of its own; valid until the next call that reads files.
    struct Piece {
        const Mesh* mesh = nullptr;
        double volume = 0.0, grams = 0.0;
        std::string error;
    };
    Piece piece(const std::string& path, const MeshQuality& quality = {});
    // The same of a part that is open, not read from a file.
    Kernel& kernel() { return m_kernel; }
    // Forgets every loaded file, for a full reload.
    void clear();
    // A folder where the mesh of every part and solid file is kept between
    // runs, so that opening a large assembly again need not read and mesh
    // every file anew. A file changed since is meshed again. Empty: no cache.
    void setMeshCache(std::string folder);

private:
    struct Source {
        Mesh mesh;
        std::size_t faces = 0;  // of the mesh
        Shape shape;  // the exact solid; a sub-assembly's solids side by side
        // The mesh is here but the solid was not needed yet: it is read when
        // an export asks for it.
        bool shapePending = false;
        double volume = 0.0;
        double massGrams = 0.0;
        std::string error;
        long long stamp = 0;  // modification time when it was read
        double chord = 0.0;   // mesh quality it was built with
    };
    const Source& source(const std::string& path, const MeshQuality& quality, int depth);
    void place(const core::Document& assembly, const core::Transform& parent,
               core::ComponentId topLevel, std::uint32_t inheritedColor,
               const MeshQuality& quality, int depth, AssemblyResult& result);

    Shape solidsOf(const core::Document& assembly, int depth, std::vector<std::string>* errors);
    struct DrawingPart {
        Shape shape;
        std::vector<BuildResult::ThreadMark> threads;
        bool whole = false;
        long long stamp = 0;
        std::string material;  // its material's id
        int solids = 1;        // how many solids its shape is
    };
    std::map<std::string, DrawingPart> m_drawingParts;
    void collectDrawing(const core::Document& assembly, const core::Transform& parent, int depth, std::vector<Shape>& cut,
                        DrawingSolids& out, std::vector<std::string>& errors, core::ComponentId top = 0,
                        std::map<core::ComponentId, std::vector<Shape>>* pieces = nullptr);
    Shape shapeOf(const std::string& path, int depth);

    MeshQuality m_quality;  // of the last build, so an export reuses its cache
    Kernel& m_kernel;
    DocumentLoader m_loader;
    std::map<std::string, Source> m_sources;
    std::string m_cacheFolder;
};

// The equipment the routes' lines end at, for their P&ID: for each run's open end (a branch's start
// sits on its tee) the smallest component, not laid by a route or a rack, whose box (25 mm wider)
// holds it; its kind from its name (piping::equipmentKind).
std::vector<core::piping::PidEquipment> pidEquipment(const core::Document& assembly, const AssemblyResult& built,
                                                     const std::vector<core::piping::PipeRoute>& routes);

// What a route to be found must go round: each component's box (a rack's members marked, the pipe
// may rest on them), but not those of the route 'except' (being laid again).
// The material take-off of routes: their bill (items, counts, pipe lengths) with each item's mass
// from its parts in the assembly (0 where a part has no material or no exact kernel).
using core::piping::MtoLine;
std::vector<MtoLine> materialTakeOff(const core::Document& assembly, const AssemblyResult& built,
                                     const std::vector<core::piping::PipeRoute>& routes);

// Clashes between the routes, ducts, trays, racks, platforms, panels and equipment of an assembly:
// components of different groups (a group: what a route, rack or panel laid, "<name>: ...", else
// the component alone) that run into each other ('gap' < 0, from the meshes, as Interference finds
// them), or stand closer than 'clearance' (mm, between their meshes' surfaces). Touching ones (a flange on its nozzle, a pipe on its
// rack, a tray on its support) are left out. Only the groups 'only' (all when empty); the closest first.
struct Clash {
    core::ComponentId a = 0, b = 0;
    std::string groupA, groupB, nameA, nameB;
    double gap = 0.0;  // mm; < 0: they run into each other
    std::array<double, 3> at{};  // between them
};
// What a layout drawing shows besides the routes: each piece of equipment (or other component not laid
// by a route), each rack and each panel as one box, from the meshes.
std::vector<core::piping::LayoutItem> layoutItems(const core::Document& assembly, const AssemblyResult& built);

std::vector<Clash> findClashes(const core::Document& assembly, const AssemblyResult& built, double clearance,
                               const std::vector<std::string>& only = {});

// What a sensor sees: from 'origin' along 'direction' (any length), within a beam of 'radius' (mm;
// its axis and six lines round it at 0.7 of it), up to 'range': the nearest surface of another
// component (not 'self') and how far it is. distance < 0: nothing within range.
struct Sensed {
    double distance = -1.0;
    core::ComponentId target = 0;
};
Sensed senseAlong(const AssemblyResult& built, const std::array<double, 3>& origin, const std::array<double, 3>& direction, double radius,
                  double range, core::ComponentId self);
// The same with components moved from where 'built' has them ('moved': component, the move).
Sensed senseAlong(const AssemblyResult& built, const std::array<double, 3>& origin, const std::array<double, 3>& direction, double radius,
                  double range, core::ComponentId self, const std::map<core::ComponentId, core::Transform>& moved);

// The sensors' states through a motion: at each frame ('frames': the components then, 'shown' as
// 'built' has them) what each sees - its switching with its hysteresis, the distance, the reading.
// A sensor on a moving component goes with it. 'materials': the targets' materials.
struct SensorTrack {
    std::vector<bool> on;
    std::vector<double> distance, value;
};
std::vector<SensorTrack> sensorTimeline(const AssemblyResult& built, const std::vector<core::Component>& shown,
                                        const std::vector<std::vector<core::Component>>& frames, const std::vector<core::sensor::PlacedSensor>& sensors,
                                        const std::map<core::ComponentId, std::string>& materials);

std::vector<core::piping::RouteBox> routeObstacles(const core::Document& assembly, const AssemblyResult& built, const std::string& except);
std::vector<core::piping::RouteBox> routeObstacles(const core::Document& assembly, const AssemblyResult& built,
                                                   const std::vector<std::string>& except);

}  // namespace ctrl3d::geom
