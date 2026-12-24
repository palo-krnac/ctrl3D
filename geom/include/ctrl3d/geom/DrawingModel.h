#pragma once

#include <array>
#include <memory>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Model.h"

// A sheet of a drawing as lines, arcs and lettering on the paper (mm, origin at its lower left
// corner, y up): what the drawing window shows and what PDF, DXF and SVG files are written from.
namespace ctrl3d::geom {

struct DrawingItem {
    enum class Kind { Line, Polyline, Arc, Circle, Text, Image };
    // What the item is drawn with; its width and dashes come from the sheet's standard.
    enum class Pen { Visible, Thin, Hidden, Centre, Frame, Text, Phantom };
    Kind kind = Kind::Line;
    Pen pen = Pen::Visible;
    // Line: two points; Polyline: the points in order; Text: where it stands.
    std::vector<std::array<double, 2>> points;
    // Arc and Circle.
    std::array<double, 2> centre{};
    double radius = 0.0, from = 0.0, to = 0.0;  // radians, counter-clockwise, 'to' past 'from'
    // Text: its height (mm), turn (degrees) and which way it stands from its point.
    std::string text;
    double height = 3.5, angle = 0.0;
    int align = 0;   // 0 left, 1 middle, 2 right
    int valign = 0;  // 0 on its baseline, 1 its middle on the point, 2 its top
    // The layer of a DXF file and the view the item belongs to (0: the sheet).
    std::string layer = "0";
    core::ViewId view = 0;
    // A closed polyline filled (arrowheads).
    bool filled = false;
    // Its own colour (0xRRGGBB, -1: black) and line width (mm, 0: by its pen); whether it goes
    // into what is printed and exported (a layer can be kept to the screen).
    int colour = -1;
    double width = 0.0;
    bool printed = true;
    bool lost = false;  // a dimension's that lost its edges: drawn in a warning colour on the screen
    // The dimension or note the item draws (0: none).
    core::AnnotationId annotation = 0;
    // Image: its lower left and upper right corners in 'points', the PNG (base64) in 'text', its
    // pixels as RGB rows (base64) in 'image' for PDF, and their number across and down.
    std::string image;
    std::array<int, 2> pixels{0, 0};
};

// Where a view's own plane (model mm) lies on the paper: paper = middle + (p - (cx, cy)) * scale.
// A broken view leaves stretches of its plane out: what lies past one is drawn 'gap' mm of paper
// after its start.
struct ViewFrame {
    double cx = 0.0, cy = 0.0, scale = 1.0;
    core::Point2 middle{};
    struct Break {
        int axis = 0;  // 0: a stretch of x left out, 1: of y
        double from = 0.0, to = 0.0;
    };
    std::vector<Break> breaks;  // in order along each axis
    double gap = 8.0;

    // How much of the plane before 'v' (on 'axis') is left out of the drawing.
    double removed(int axis, double v) const {
        double out = 0.0;
        for (const Break& cut : breaks) {
            if (cut.axis != axis || v <= cut.from) {
                continue;
            }
            out += v >= cut.to ? (cut.to - cut.from) - gap / scale : (v - cut.from) * (1.0 - (gap / scale) / (cut.to - cut.from));
        }
        return out;
    }
    std::array<double, 2> toPaper(const core::Point2& p) const {
        return {middle.x + (p.x - removed(0, p.x) - cx) * scale, middle.y + (p.y - removed(1, p.y) - cy) * scale};
    }
    core::Point2 fromPaper(double x, double y) const {
        core::Point2 out{(x - middle.x) / scale + cx, (y - middle.y) / scale + cy};
        for (int axis = 0; axis < 2; ++axis) {
            double& v = axis == 0 ? out.x : out.y;
            for (const Break& cut : breaks) {
                if (cut.axis != axis) {
                    continue;
                }
                const double shown = gap / scale;
                if (v >= cut.from + shown) {
                    v += (cut.to - cut.from) - shown;
                } else if (v > cut.from) {
                    v = cut.from + (v - cut.from) * (cut.to - cut.from) / shown;
                }
            }
        }
        return out;
    }
};

struct SheetPicture {
    double width = 0.0, height = 0.0;
    core::DrawingStyle style;
    std::vector<DrawingItem> items;
    // Where each view lies on the paper: x0, y0, x1, y1.
    std::map<core::ViewId, std::array<double, 4>> views;
    std::map<core::ViewId, ViewFrame> frames;
    // The centre lines drawn on the axes of holes and shafts seen from the side, per view: x0, y0, x1, y1.
    std::map<core::ViewId, std::vector<std::array<double, 4>>> centreLines;
    // Every automatic centre mark and line drawn: its view, its middle in the view's plane (what
    // hides it) and its box on the paper.
    struct Centre {
        core::ViewId view = 0;
        core::Point2 middle;
        std::array<double, 4> box{};
    };
    std::vector<Centre> centres;
    // Where each dimension and note lies: x0, y0, x1, y1.
    std::map<core::AnnotationId, std::array<double, 4>> annotations;
    // Where the parts list lies, when it is shown.
    std::optional<std::array<double, 4>> partsList;
    // The revision table's box, when the sheet has revisions.
    std::optional<std::array<double, 4>> revisionTable;
    std::optional<std::array<double, 4>> fitTable;  // the sheet's fit table, when it has one
    std::map<int, std::array<double, 4>> tables;     // each table of one's own, by its id
    std::vector<std::string> warnings;
    // Dimensions that lost the edges they were put on (the model changed), drawn so on the screen.
    std::vector<core::AnnotationId> lost;
};

// A dimension that has lost the geometry it was put on (the model changed): which of its points
// lie on nothing the view shows any more and, when the nearest geometry is near enough, the
// dimension put back on it.
struct LostAnnotation {
    core::AnnotationId id = 0;
    core::ViewId view = 0;
    std::vector<int> points;  // its points that lie on nothing; -1: its circle (centre and size)
    std::optional<core::Annotation> reattached;
    double moved = 0.0;  // how far its points move (model mm) when put back
};

// What can be dimensioned in a view, in its own plane: the ends of its straight edges and the
// circles and arcs it shows (visible ones, and hidden ones when the view shows those).
struct ViewGeometry {
    std::vector<core::Point2> vertices;
    struct Circle {
        core::Point2 centre;
        double radius = 0.0;
        bool whole = false;
        bool hidden = false;
    };
    std::vector<Circle> circles;
    std::vector<std::array<core::Point2, 2>> lines;
};
ViewGeometry viewGeometry(const ProjectedView& seen, bool hidden);

// Dimensions a view's model by itself: its overall width and height and the diameter of every
// different hole (one dimension each, "4× ⌀10" for four alike), laid round the view. Ids are left
// 0; 'frame' says where the view lies, to keep them clear of it on the paper.
// Those already there ('existing', same kind and value in the same view) are not made again.
std::vector<core::Annotation> autoDimensions(const ProjectedView& seen, const ViewFrame& frame, core::ViewId view,
                                             const std::vector<core::Annotation>& existing = {});
// Ordinate dimensions for a whole view (ISO 129-1 coordinate dimensioning): from its lower left
// corner the middles of its holes and its far edge, along x under the view and along y left of
// it. None when the view already has ordinates.
// 'corners': the ends of the straight edges seen count too, for a plate with slanting edges.
std::vector<core::Annotation> autoOrdinates(const ProjectedView& seen, const ViewFrame& frame, core::ViewId view,
                                            const std::vector<core::Annotation>& existing = {},
                                            bool corners = false);

// How wide a text of that height is written on the paper (mm), by the font's widths.
double textWidthOf(const std::string& text, double height);

// Draws the dimensions and notes of a sheet and the centre marks of its views onto 'picture',
// whose frames are already worked out; 'seen' are the views' projections (for centre marks and
// for following the circles a radius or diameter is on).
void drawAnnotations(SheetPicture& picture, const core::Sheet& sheet,
                     const std::map<core::ViewId, const ProjectedView*>& seen);

// A line of a parts list: what a model is made of (an assembly's parts, alike ones together,
// numbered in the order they come; a part on its own is its one line).
struct PartsRow {
    int item = 0;
    std::string name, file, material;
    int quantity = 0;
    std::map<std::string, std::string> properties;  // the part's own (part number, description...)
};

// Works out the views of a drawing from its models. Models and their projections are kept
// between calls and read again only when their files change, so redrawing is quick.
// A hole as a callout writes it (mm, degrees): the hole, its thread, its counterbore or
// countersink, how many alike.
struct HoleCallout {
    double diameter = 0.0, depth = 0.0;  // depth 0: through
    double thread = 0.0, threadDepth = 0.0;  // the thread's nominal diameter; depth 0: all the way
    double counterbore = 0.0, counterboreDepth = 0.0;
    double countersink = 0.0, countersinkAngle = 0.0;
    int count = 1;
};
// A hole's callout from its round faces along its axis, the entry first (the probe's steps from
// where the hole goes in); nothing when there is no hole (no wall round the axis, or no open end).
std::optional<HoleCallout> holeCalloutOf(const Kernel::HoleProbe& probe);
// Its lines: ISO "4× ⌀8 ↧12" / "⌴⌀14 ↧8"; ASME "4X ⌀8 THRU". The numbers with the decimal sign
// of 'numbers' (the standard's when not given).
std::string holeCalloutText(const HoleCallout& hole, core::DrawingStandard standard,
                            std::optional<core::DrawingStandard> numbers = std::nullopt);

class DrawingBuilder {
public:
    DrawingBuilder(Kernel& kernel, DocumentLoader loader);

    SheetPicture draw(const core::Drawing& drawing, std::size_t sheet);
    // A folder where the projections of the views stay between runs, so a drawing opens again at
    // once while its models are as they were. Empty: none.
    void setProjectionCache(std::string folder);
    // How many projections came from that folder.
    std::size_t projectionsFromCache() const { return m_fromCache; }
    // Works out the projections the views of a sheet need side by side, one thread each (as many
    // as the processor has), before they are drawn.
    void prefetchProjections(const core::Drawing& drawing, std::size_t sheet);
    // How big a view's model is on the paper, around the view's middle: its half width and
    // half height (mm). Nothing when the model cannot be read.
    std::optional<std::array<double, 2>> viewHalfSize(const core::Drawing& drawing, const core::DrawingView& view);
    // The size of a model seen from an orientation, in model mm: width and height.
    std::optional<std::array<double, 2>> modelSize(const std::string& source, const core::ViewOrientation& orientation);
    // What reading a model said when it failed; empty when it was read.
    std::string modelError(const std::string& source);
    // What the title block fills in by itself from a model: its material and mass (kg, 0 when
    // unknown).
    std::pair<std::string, double> modelMaterial(const std::string& source);
    // What a model's drawing can link in by $PRP:"Key": its own properties and Name, File,
    // Material, Mass and Size (its bounding box, the longest side first).
    std::map<std::string, std::string> modelProperties(const std::string& source);
    // Forgets every model, to read them all again.
    void clear();
    // What a view shows, in its own plane (model mm); null when its model cannot be shown.
    const ProjectedView* viewProjection(const core::Drawing& drawing, const core::DrawingView& view);
    // The parts of a model, for its parts list.
    std::vector<PartsRow> partsList(const std::string& source);
    // A sheet's parts list as shown: its columns and, from item 1 up, each line's cells (by the
    // columns), with the edits, lines of its own, sorting and numbering anew applied. Empty
    // without a parts list.
    struct PartsTable {
        std::vector<core::PartsColumn> columns;
        std::vector<std::vector<std::string>> rows;
        std::vector<std::string> files;  // each line's part (empty for a line of its own)
        std::map<int, int> renumbered;   // an item as the assembly numbers it -> as shown
    };
    PartsTable partsTable(const core::Drawing& drawing, const core::Sheet& sheet);
    // Balloons for every part of an assembly's view that has none there yet: each leader on an
    // edge of its part that the view shows, the balloons in rows and columns round the view in
    // the order of their leaders so that these do not cross. Empty for a part's view.
    std::vector<core::Annotation> autoBalloons(const core::Drawing& drawing, core::ViewId view,
                                               const std::function<bool(const PartsRow&)>& wanted = {});
    // The dimensions a part was modelled with, for a view of it: the driving dimensions of each
    // sketch seen square on (lengths, distances, diameters, radii, angles, where they were put
    // in the sketch) and the depths of extrusions and cuts seen from the side. Those the view
    // has already are left out. Empty for an assembly.
    std::vector<core::Annotation> modelDimensions(const core::Drawing& drawing, core::ViewId view);
    // The dimensions of a sheet whose points no longer lie on the edges of their view (the model
    // changed under them), each with where it would go back to.
    std::vector<LostAnnotation> lostAnnotations(const core::Drawing& drawing, std::size_t sheet);
    // Notes what each new dimension's points were put on (a corner, a circle's centre, an edge),
    // so a change of the model that moves them is found.
    void anchorAnnotations(core::Drawing& drawing);
    // The callout of the hole seen end on round a point of a view (in the view's plane, model
    // mm): its size and depth, thread, counterbore or countersink, and how many holes alike the
    // view shows ("4× M10 ↧15"); nothing when there is no hole there.
    std::optional<std::string> holeCallout(const core::Drawing& drawing, core::ViewId view, const std::array<double, 2>& centre);
    // An exploded view of an assembly: each top-level component moved away from the middle of
    // them all, along the line from that middle to its own, by 'factor' times that distance (with
    // at least 'least' mm); one that sits in the middle moves along the view's up. Empty for a part.
    std::vector<core::Explode> autoExplode(const core::Drawing& drawing, core::ViewId view, double factor, double least = 10.0);
    // A note with that callout, its leader's arrow on the hole's outermost circle towards 'place'
    // (both in the view's plane); nothing when there is no hole there.
    std::optional<core::Annotation> holeCalloutNote(const core::Drawing& drawing, core::ViewId view,
                                                    const std::array<double, 2>& centre, const core::Point2& place);

private:
    struct Model {
        Shape shape;
        std::string error;
        std::string material;
        double massKg = 0.0;
        long long stamp = -1;
        std::vector<PartsRow> parts;
        std::shared_ptr<core::Document> part;  // a part's document, for its flat sheet
        // Its threads, drawn by ISO 6410 (the shape has them left out); 'length' is how far each
        // really runs in the body.
        std::vector<BuildResult::ThreadMark> threads;
        // An assembly's parts not cut in a section (screws, pins, shafts: ISO 128-50), each in
        // its place; 'shape' has the others.
        std::vector<Shape> whole;
        Shape cutShape;  // an assembly's parts a section cuts (with 'whole': all of 'shape')
        std::vector<std::string> cutMaterials;  // the material id of each solid a section cuts, in order
        std::vector<std::array<core::Vec3d, 2>> trails;  // an exploded view's: each moved part's middle, from and to
        std::map<std::string, Shape> rowShapes;  // an assembly: the first component of each parts list row, placed
        mutable std::pair<std::shared_ptr<void>, std::optional<std::array<double, 6>>> box;  // of this shape
        mutable std::map<std::string, ProjectedView> alone;  // each of them seen by itself, for its balloon
        std::map<core::ComponentId, Shape> components;  // an assembly: each top-level component, placed
        std::map<std::string, std::string> properties;  // its document's own
        // What it was made from: its files and when each was written (empty: not known), so a
        // projection kept on disk is used only while they are as they were.
        std::string fingerprint;
    };
    // A section: the projection of what lies behind the cutting plane and the faces the cut makes.
    struct Cut {
        ProjectedView view;
        std::vector<std::vector<std::vector<std::array<double, 2>>>> faces;
        std::vector<double> steps;  // where an offset or half section's line steps, along the view's x
        std::vector<double> levels;  // a broken-out cut's bottom along the eye, one a cut (0 when it failed)
        ProjectedView profile;       // a section's cut faces alone (a removed section)
    };
    struct Flat {
        ProjectedView view;
        core::FlatDrawing drawing;
    };
    // A model view with broken-out sections: what is left, seen, and the faces cut.
    const Cut* brokenOutOf(const std::string& source, const core::ViewOrientation& orientation,
                           const std::vector<core::BrokenOut>& cuts);
    const Cut* sectionOf(const std::string& source, const core::ViewOrientation& orientation,
                         const core::ViewOrientation& parent, const std::vector<core::Vec3d>& path, bool aligned = false);
    const Flat* flatOf(const std::string& source);
    const ProjectedView* detailOf(const std::string& source, const core::ViewOrientation& orientation,
                                  const core::Point2& centre, double radius);
    // What a view shows, whatever its kind.
    const ProjectedView* seenOf(const core::Drawing& drawing, const core::DrawingView& view);
    std::map<std::string, Cut> m_cuts;
    std::map<std::string, Flat> m_flats;
    std::map<std::string, ProjectedView> m_details;
    const Model& model(const std::string& source);
    const ProjectedView* projection(const std::string& source, const core::ViewOrientation& orientation);

    Kernel& m_kernel;
    DocumentLoader m_loader;
    std::map<std::string, Model> m_models;
    std::map<std::string, ProjectedView> m_projections;
    std::string m_cacheFolder;
    // A section worked out (only through the kernel, so several can be at once) and its name.
    Cut computeSection(const Model& found, const core::ViewOrientation& orientation, const core::ViewOrientation& parent,
                       const std::vector<core::Vec3d>& path, bool aligned) const;
    std::string sectionKey(const std::string& source, const core::ViewOrientation& orientation,
                           const core::ViewOrientation& parent, const std::vector<core::Vec3d>& path, bool aligned) const;
    std::size_t m_fromCache = 0;
    std::string cacheFile(const Model& model, const std::string& key, double tolerance) const;
};

// The standard views of a model on a sheet that has none yet: the front view, the views from
// above and from the side where the sheet's projection puts them, and an isometric view, at a
// standard scale that fits them all beside the title block. 'front' names the orientation of
// the front view. Returns the ids of the views made (none when the model cannot be read).
std::vector<core::ViewId> layoutStandardViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheet,
                                              const std::string& source, bool isometric = true,
                                              const std::string& front = "front");

// Lays a sheet's views out anew: each view with the views projected from it kept together, the
// others (sections, details, flat patterns) beside them, in rows above the title block, at the
// largest standard scale at which all fit. Views with a scale of their own keep it. False when
// the sheet has no views or they cannot be drawn.
bool arrangeViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheet);

// The default captions of the title block, in English, by key.
const std::map<std::string, std::string>& titleBlockCaptions();

}  // namespace ctrl3d::geom
