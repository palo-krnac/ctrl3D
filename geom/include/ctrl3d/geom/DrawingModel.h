#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Kernel.h"

// A sheet of a drawing as lines, arcs and lettering on the paper (mm, origin at its lower left
// corner, y up): what the drawing window shows and what PDF, DXF and SVG files are written from.
namespace ctrl3d::geom {

struct DrawingItem {
    enum class Kind { Line, Polyline, Arc, Circle, Text };
    // What the item is drawn with; its width and dashes come from the sheet's standard.
    enum class Pen { Visible, Thin, Hidden, Centre, Frame, Text };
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
};

struct SheetPicture {
    double width = 0.0, height = 0.0;
    core::DrawingStyle style;
    std::vector<DrawingItem> items;
    // Where each view lies on the paper: x0, y0, x1, y1.
    std::map<core::ViewId, std::array<double, 4>> views;
    std::vector<std::string> warnings;
};

// Works out the views of a drawing from its models. Models and their projections are kept
// between calls and read again only when their files change, so redrawing is quick.
class DrawingBuilder {
public:
    DrawingBuilder(Kernel& kernel, DocumentLoader loader);

    SheetPicture draw(const core::Drawing& drawing, std::size_t sheet);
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
    // Forgets every model, to read them all again.
    void clear();

private:
    struct Model {
        Shape shape;
        std::string error;
        std::string material;
        double massKg = 0.0;
        long long stamp = -1;
    };
    const Model& model(const std::string& source);
    const ProjectedView* projection(const std::string& source, const core::ViewOrientation& orientation);

    Kernel& m_kernel;
    DocumentLoader m_loader;
    std::map<std::string, Model> m_models;
    std::map<std::string, ProjectedView> m_projections;
};

// The standard views of a model on a sheet that has none yet: the front view, the views from
// above and from the side where the sheet's projection puts them, and an isometric view, at a
// standard scale that fits them all beside the title block. 'front' names the orientation of
// the front view. Returns the ids of the views made (none when the model cannot be read).
std::vector<core::ViewId> layoutStandardViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheet,
                                              const std::string& source, bool isometric = true,
                                              const std::string& front = "front");

// The default captions of the title block, in English, by key.
const std::map<std::string, std::string>& titleBlockCaptions();

}  // namespace ctrl3d::geom
