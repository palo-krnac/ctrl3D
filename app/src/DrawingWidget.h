#pragma once

#include <QImage>
#include <QPointF>
#include <QTimer>
#include <QWidget>

#include <functional>

#include <optional>

#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/geom/DrawingModel.h"

class QPainter;
class QTabBar;

// A sheet of a drawing on the screen: the paper on a grey desk, zoomed with the wheel and moved
// with the right or middle button. Views are picked and dragged with the left button; a
// projected view slides only along its line with its parent. While a view is being placed a
// box of its size follows the mouse until a click puts it down.
class DrawingWidget : public QWidget {
    Q_OBJECT

public:
    explicit DrawingWidget(QWidget* parent = nullptr);

    // What to show: the sheet as drawn, and the drawing it belongs to (for how views move).
    void setSheet(const ctrl3d::geom::SheetPicture& picture, const ctrl3d::core::Drawing& drawing, int sheet);
    // The names of the sheets, for the tabs under the paper.
    void setSheetNames(const QStringList& names, int current, bool canAdd = true);
    void setSelectedView(ctrl3d::core::ViewId id);
    ctrl3d::core::ViewId selectedView() const { return m_selected; }
    // Shows the whole sheet.
    void fit();

    // Placing a new view: a box 'halfSize' (mm on the paper) follows the mouse. With a parent,
    // it slides round that view and stays in line with it, on the side the mouse is.
    void startPlacing(std::array<double, 2> halfSize, ctrl3d::core::ViewId parent = 0);
    void stopPlacing();
    bool placing() const { return m_placing; }

    // Draws a sheet onto any painter, 'scale' pixels (or printer dots) per mm, the paper's lower
    // left corner at 'origin'.
    static void paintSheet(QPainter& painter, const ctrl3d::geom::SheetPicture& picture, double scale,
                           const QPointF& origin, ctrl3d::core::ViewId moving = 0, QPointF shift = {},
                           const std::vector<ctrl3d::core::ViewId>& movingToo = {},
                           ctrl3d::core::AnnotationId hidden = 0, ctrl3d::core::AnnotationId chosen = 0,
                           const std::function<bool(const ctrl3d::geom::DrawingItem&)>& keep = {});

    // Dimensioning: edges, circles and corners of the views are picked with the mouse (one for its
    // length or size, two for the distance or the angle between them) and the dimension follows
    // the mouse until a click puts it down. A note: a click on what it points at, then one where
    // its text goes.
    enum class Tool { None, Dimension, Note, Surface, Balloon, Section, Detail, Auxiliary, Break, HoleTable, OffsetSection, HalfSection,
                      Baseline, Chain, Ordinate, Geometric, Datum, AlignedSection, Weld, RevisionMark, HoleCallout, Chamfer,
                      BrokenOut, CentreLine, HideCentre, CropView, WeldBead, WeldSection,
                      SketchLine, SketchPolyline, SketchRectangle, SketchCircle, SketchArc, SketchText };
    void setTool(Tool tool);
    Tool tool() const { return m_tool; }
    const ctrl3d::geom::SheetPicture& picture() const { return m_picture; }
    void setSelectedAnnotation(ctrl3d::core::AnnotationId id);
    ctrl3d::core::AnnotationId selectedAnnotation() const { return m_selectedAnnotation; }

signals:
    void viewSelected(ctrl3d::core::ViewId id);
    // A base view dragged to a new middle; a projected one to a new distance from its parent.
    void viewMoved(ctrl3d::core::ViewId id, ctrl3d::core::Point2 position);
    void viewOffsetChanged(ctrl3d::core::ViewId id, double offset);
    // Where the box being placed was put down: its middle, and for a projected view the side
    // of its parent and its distance.
    void placed(ctrl3d::core::Point2 middle, ctrl3d::core::ViewSide side, double offset);
    void placingCancelled();
    void contextMenuRequested(ctrl3d::core::ViewId id, const QPoint& globalPosition);
    void viewDoubleClicked(ctrl3d::core::ViewId id);
    void deleteRequested(ctrl3d::core::ViewId id);
    void sheetChosen(int index);
    void addSheetRequested();
    void cursorMoved(double x, double y);
    void annotationPlaced(const ctrl3d::core::Annotation& annotation);
    void annotationSelected(ctrl3d::core::AnnotationId id);
    // Several dimensions made at once (a baseline or a chain, ordinates), named for the undo list.
    void annotationsPlaced(const std::vector<ctrl3d::core::Annotation>& annotations, const QString& name);
    void annotationMoved(ctrl3d::core::AnnotationId id, ctrl3d::core::Point2 place);
    void annotationDeleteRequested(ctrl3d::core::AnnotationId id);
    void annotationDoubleClicked(ctrl3d::core::AnnotationId id);
    // A note's leader points at 'at' (when 'leader') and its text goes to 'place', in the view's plane.
    // A surface symbol stands at 'place' (no leader); a balloon goes like a note.
    void symbolRequested(DrawingWidget::Tool tool, ctrl3d::core::ViewId view, bool leader, ctrl3d::core::Point2 at,
                         ctrl3d::core::Point2 place);
    void toolFinished();
    // A section's line drawn on a view (in its plane), looked at to the left of a→b unless 'flip'.
    void sectionRequested(ctrl3d::core::ViewId parent, ctrl3d::core::Point2 a, ctrl3d::core::Point2 b, bool flip);
    // An offset or a half section's line drawn on a view (in its plane): its corners in order.
    void sectionPathRequested(ctrl3d::core::ViewId parent, std::vector<ctrl3d::core::Point2> points, bool flip, bool half,
                              bool aligned);
    // A detail's circle drawn on a view (in its plane).
    void detailRequested(ctrl3d::core::ViewId parent, ctrl3d::core::Point2 centre, double radius);
    // An auxiliary view square to the edge a→b of a view (in its plane), looking to its left unless 'flip'.
    void auxiliaryRequested(ctrl3d::core::ViewId parent, ctrl3d::core::Point2 a, ctrl3d::core::Point2 b, bool flip);
    // A stretch of a view to leave out, in its plane.
    void breakRequested(ctrl3d::core::ViewId view, bool alongY, double from, double to);
    // A broken-out section's outline drawn on a view (in its plane).
    void brokenOutRequested(ctrl3d::core::ViewId view, std::vector<ctrl3d::core::Point2> outline);
    // A weld bead along 'path' (in the view's plane), or one seen cut: the outline filled.
    void weldBeadRequested(ctrl3d::core::ViewId view, std::vector<ctrl3d::core::Point2> path, bool section);
    // An automatic centre mark or line clicked to be taken away (its middle in the view's plane).
    void hideCentreRequested(ctrl3d::core::ViewId view, ctrl3d::core::Point2 middle);
    // A view's crop outline drawn (in its plane).
    void cropRequested(ctrl3d::core::ViewId view, std::vector<ctrl3d::core::Point2> outline);
    // A shape drawn by hand: its points on the paper - a line's or a polyline's (closed when the
    // last is the first again), a rectangle's corners, a circle's middle and a point on it, an
    // arc's middle, start and end, where text goes - and the view it was begun in (0: the sheet).
    void sketchRequested(ctrl3d::core::SketchShape shape, ctrl3d::core::ViewId view, std::vector<ctrl3d::core::Point2> points,
                         bool closed);
    void hint(const QString& text);

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    QPointF toScreen(double x, double y) const;
    ctrl3d::core::Point2 toPaper(const QPointF& point) const;
    ctrl3d::core::ViewId viewAt(const QPointF& point) const;
    // The views that move with one: those projected from it, however far down.
    std::vector<ctrl3d::core::ViewId> followers(ctrl3d::core::ViewId id) const;
    // Where the box being placed goes for the mouse at 'paper'.
    void placeAt(const ctrl3d::core::Point2& paper);
    int paperHeightOnScreen() const;

    // Something of a view under the mouse to dimension (paper mm).
    struct Pick {
        enum class Kind { None, Vertex, Line, Circle } kind = Kind::None;
        ctrl3d::core::ViewId view = 0;
        std::array<double, 2> a{}, b{};  // a vertex: a; a line: a to b
        std::array<double, 2> centre{};
        double radius = 0.0;
        bool whole = false;
        bool operator==(const Pick& other) const;
    };
    Pick pickAt(const QPointF& point) const;
    bool sketching() const { return m_tool >= Tool::SketchLine && m_tool <= Tool::SketchText; }
    // Where a sketch's next point goes for the mouse: a corner of a view or an end of a shape
    // drawn before snaps; with Shift, level or plumb from the last point.
    ctrl3d::core::Point2 sketchPoint(const QPointF& point, Qt::KeyboardModifiers modifiers) const;
    void finishSketch(bool closed);
    std::vector<ctrl3d::core::Point2> m_sketch;
    ctrl3d::core::ViewId m_sketchView = 0;
    ctrl3d::core::Point2 m_sketchMouse{};
    bool outlining() const {
        return m_tool == Tool::BrokenOut || m_tool == Tool::CropView || m_tool == Tool::WeldBead || m_tool == Tool::WeldSection;
    }
    ctrl3d::core::AnnotationId annotationAt(const QPointF& point) const;
    // The dimension the picks make with the mouse at 'paper'.
    std::optional<ctrl3d::core::Annotation> dimensionFor(const std::vector<Pick>& picks, const ctrl3d::core::Point2& paper) const;
    // The picture of one annotation alone, drawn as the sheet would.
    ctrl3d::geom::SheetPicture previewOf(const ctrl3d::core::Annotation& annotation) const;
    ctrl3d::geom::SheetPicture previewOf(const std::vector<ctrl3d::core::Annotation>& annotations) const;
    // Baseline, chain and ordinate dimensions: the points picked (paper) in one view, and whether
    // they are all in and the dimensions follow the mouse to where they go.
    std::vector<ctrl3d::core::Point2> m_setPoints;
    ctrl3d::core::ViewId m_setView = 0;
    bool m_setDone = false;
    std::vector<ctrl3d::core::Annotation> setFor(const ctrl3d::core::Point2& paper) const;
    void finishSet();
    bool makingSet() const { return m_tool == Tool::Baseline || m_tool == Tool::Chain || m_tool == Tool::Ordinate; }
    void paintPick(QPainter& painter, const Pick& pick, const QColor& colour) const;

    ctrl3d::geom::SheetPicture m_picture;
    ctrl3d::core::Drawing m_drawing;
    int m_sheetIndex = 0;
    QTabBar* m_sheets = nullptr;
    double m_zoom = 2.0;        // pixels per mm
    QPointF m_origin{40, 600};  // where the paper's lower left corner is on the screen
    bool m_fitted = false;
    ctrl3d::core::ViewId m_selected = 0;
    ctrl3d::core::ViewId m_hovered = 0;
    // Dragging a view.
    ctrl3d::core::ViewId m_dragging = 0;
    QPointF m_dragStart;
    QPointF m_dragShift;  // mm
    bool m_dragMoved = false;
    // Moving the paper.
    bool m_panning = false;
    QPointF m_panStart;
    QPointF m_pressAt;
    // Placing a view.
    bool m_placing = false;
    std::array<double, 2> m_placeHalf{0, 0};
    ctrl3d::core::ViewId m_placeParent = 0;
    ctrl3d::core::Point2 m_placeMiddle{};
    ctrl3d::core::ViewSide m_placeSide = ctrl3d::core::ViewSide::Right;
    double m_placeOffset = 0.0;
    // Dimensioning and notes.
    Tool m_tool = Tool::None;
    bool m_canAdd = true;
    // Drawing a section's line or a detail's circle: the view and the first point (paper).
    ctrl3d::core::ViewId m_shapeView = 0;
    bool m_shapeStarted = false;
    QPointF m_shapeStart;
    QPointF m_shapeMouse;
    QPointF m_shapeEnd;  // an auxiliary view's edge: from m_shapeStart to here
    // The line a section would take with the mouse at m_shapeMouse: its ends on the paper and the arrows' side.
    bool sectionLine(std::array<double, 2>& a, std::array<double, 2>& b, bool& flip) const;
    // An offset section: the points clicked so far (paper), and whether they are all in and the
    // side to look from is being chosen.
    std::vector<QPointF> m_stepPoints;
    // A broken-out section's outline being drawn (paper), on its view.
    std::vector<QPointF> m_outline;
    ctrl3d::core::ViewId m_outlineView = 0;
    void finishOutline();
    bool m_stepsDone = false;
    // The line of an offset or a half section with the mouse at m_shapeMouse, on the paper; for a
    // half section the last point is where it turns at the axis (the line goes on to the tails).
    bool sectionPath(std::vector<std::array<double, 2>>& path, bool& flip) const;
    void finishSteps();
    std::vector<Pick> m_picks;
    Pick m_hoverPick;
    std::optional<ctrl3d::core::Annotation> m_preview;
    bool m_noteHasTip = false;
    ctrl3d::core::ViewId m_noteView = 0;
    ctrl3d::core::Point2 m_noteTip{};
    // Choosing and moving dimensions.
    ctrl3d::core::AnnotationId m_selectedAnnotation = 0;
    ctrl3d::core::AnnotationId m_draggingAnnotation = 0;
    ctrl3d::core::AnnotationId m_hoveredAnnotation = 0;
    // The sheet as last drawn, kept as a picture: zooming and moving shift and stretch it at
    // once and it is drawn anew once the mouse rests, so a large assembly stays smooth.
    QImage m_cache;
    double m_cacheZoom = 0.0;
    QPointF m_cacheOrigin;      // m_origin when it was drawn
    QPointF m_cacheCorner;      // the widget point its top left corner was at
    std::vector<ctrl3d::core::ViewId> m_cacheWithout;  // views left out (being dragged)
    ctrl3d::core::AnnotationId m_cacheWithoutNote = 0;
    bool m_cacheStale = true;
    QTimer m_cacheTimer;
    void redrawCache(const std::vector<ctrl3d::core::ViewId>& without, ctrl3d::core::AnnotationId withoutNote);
    void invalidateCache() { m_cacheStale = true; }
};
