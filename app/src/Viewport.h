#pragma once

#include <functional>
#include <optional>
#include <vector>

#include <QImage>
#include <QPointF>
#include <QQuaternion>
#include <QRectF>
#include <QString>
#include <QElapsedTimer>
#include <QTimer>
#include <QVector3D>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>

#include <memory>

#include "Settings.h"
#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/view/Raster.h"

class QToolButton;

// The 3D view. It shows the body with hidden surfaces removed and crisp
// edges, lets the user pick faces, edges and sketches, and hosts sketching
// and dimensioning on a plane. Drawing goes through the software renderer in
// ctrl3d::view; the rendered picture is cached and only the light overlays
// (sketch, preview, dimensions) are repainted while the mouse moves.
//
// Navigation:
//   middle button drag          rotate
//   Ctrl + middle button drag   pan
//   Shift + middle button drag  zoom
//   wheel                       zoom at the cursor
//   middle button double click  zoom to fit
// Inside a sketch with the Select tool:
//   left click selects a line, circle or dimension; Shift or Ctrl adds a
//   second one; dragging a point, a line or a circle moves or resizes it
// Selection outside a sketch:
//   left click on an edge, a face or a sketch selects it;
//   Shift or Ctrl adds to the selection; a click on nothing clears it
// Measuring (the dimension tool outside a sketch):
//   a click on an edge shows its length, diameter or radius, on a face its
//   area; a second click on a corner, an edge or a face shows the distance
//   or the angle between the two
class Viewport : public QOpenGLWidget, protected QOpenGLFunctions {
    Q_OBJECT

public:
    enum class StandardView { Front, Back, Left, Right, Top, Bottom, Isometric };
    enum class SketchTool { None, Line, Rectangle, Circle, Arc, Dimension, Trim, Slot };

    // What is selected inside the sketch being edited.
    struct Entity {
        enum class Kind { None, Line, Circle, Arc, Dimension };
        Kind kind = Kind::None;
        int index = -1;
    };

    explicit Viewport(QWidget* parent = nullptr);

    void setMesh(ctrl3d::geom::Mesh mesh, bool fit);
    // The camera that frames the model as this window does, for a picture
    // of another size.
    ctrl3d::view::Camera cameraFor(int pictureWidth, int pictureHeight) const;
    // Sketches to draw; activeIndex is the one being edited, or -1.
    // highlighted lists sketches selected in the feature tree.
    void setSketches(std::vector<ctrl3d::core::Sketch> sketches, int activeIndex,
                     std::vector<int> highlighted);
    // Reference planes to draw beside the three base planes.
    void setReferencePlanes(std::vector<ctrl3d::core::SketchFrame> planes);
    // The body a sketch about to be edited was drawn on: the body as it is
    // just before that sketch, which later features may have changed. Its
    // corners and edges are what the sketch snaps to and is dimensioned
    // from. Call before beginSketch; an empty mesh means the body on show.
    void setSketchBody(ctrl3d::geom::Mesh body);
    // Whether the three base planes are drawn.
    void setBasePlanesVisible(bool visible);
    // The green tick at the top right of the picture.
    void setConfirmVisible(bool visible);
    // Measuring on the model: clicks read dimensions off it instead of
    // selecting. The readings stay on screen until measuring ends.
    void setMeasuring(bool on);
    bool measuring() const { return m_measuring; }
    // Picking points on the model (for a pipe route): a click on a corner gives the corner, on a
    // round edge its centre, on another edge its nearest point, on a face the point under the
    // cursor. Enter or Esc ends it.
    void setPointPicking(bool on);
    bool pointPicking() const { return m_pointPicking; }
    // Polylines drawn over the model (a pipe route being laid out), each with its points marked.
    void setRoutePreview(std::vector<std::vector<QVector3D>> runs);
    // A deformed shape drawn over the model (a route's FE analysis, its movements magnified), with
    // a caption saying by how much.
    void setDeformedShape(std::vector<std::vector<QVector3D>> lines, QString caption);
    void setOptions(bool smoothing, bool gridSnap);
    // Which mouse buttons and keys turn, move and zoom the view, and how fast.
    void setNavigation(const Settings& settings);
    const ctrl3d::geom::Mesh& mesh() const { return m_mesh; }
    // In which corner of the view the view cube stands (see Settings::cubeCorner).
    void setCubeCorner(int corner) {
        m_cubeCorner = corner;
        placeOverlay();
        update();
    }
    // The bar of view buttons: 0 at the top, 1 at the bottom, 2 not shown.
    void setViewBar(int where) {
        m_viewBar = where;
        placeOverlay();
    }
    int selectedFace() const { return m_selectedFace; }  // -1 for none; of several, the last one picked
    // Every selected face: Shift or Ctrl with a click adds one, or takes it out again.
    std::vector<int> selectedFaces() const {
        std::vector<int> all = m_moreFaces;
        if (m_selectedFace >= 0) {
            all.push_back(m_selectedFace);
        }
        return all;
    }
    // The point of the model that the last click on a face hit, and the
    // direction from the model towards the eye.
    QVector3D pickedPoint() const { return m_pickedPoint; }
    QVector3D viewDirection() const;
    // Replaces the mesh with one of the same faces, moved: the selection and
    // the view stay. Used while components of an assembly are dragged.
    void updateMesh(ctrl3d::geom::Mesh mesh);
    // Whether a click may choose an edge. Off in an assembly, where a click
    // chooses the component under it and an edge would only be in the way.
    void setEdgePicking(std::function<bool()> wanted) { m_edgePicking = std::move(wanted); }
    // Moves one run of the mesh (a component of an assembly) by a placement,
    // twelve numbers [R | t] row by row. Only that run is sent to the
    // graphics card again, so dragging a component of a very large assembly
    // costs what the component costs.
    struct MeshRange {
        std::size_t firstVertex = 0, vertices = 0;
        std::size_t firstTriangle = 0, triangles = 0;
        std::size_t firstEdge = 0, edges = 0;
    };
    void transformMeshRange(const MeshRange& range, const std::array<double, 12>& placement);
    // Faces to tint, for the feature chosen in the tree.
    void setMarkedFaces(std::vector<int> faces);
    // The colour the marked faces are tinted with; an invalid colour is the
    // usual one, that of the selection.
    void setMarkColor(const QColor& color);
    void refreshIcons();

    void setStandardView(StandardView view);
    // The camera, to put a document back the way it was left.
    struct ViewState {
        QQuaternion rotation;
        QPointF pan;
        float scale = 2.0f;
    };
    ViewState viewState() const { return {m_rotation, m_pan, m_scale}; }
    void setViewState(const ViewState& state);
    void zoomToFit();
    // The way the view looks at the model (world to view, row by row), for pictures made elsewhere.
    std::array<float, 9> viewRotation() const { return camera(1.0f).rotation; }

    // Enters sketch mode on the plane described by planeInfo (its plane,
    // offset and flipped fields) and turns the view to face that plane.
    void beginSketch(const ctrl3d::core::Sketch& planeInfo);
    void endSketch();
    bool inSketch() const { return m_inSketch; }
    void setSketchTool(SketchTool tool);
    SketchTool sketchTool() const { return m_tool; }
    Entity selectedEntity() const { return m_entity; }
    // How far the sketch being edited is pinned down; nothing outside a sketch.
    std::optional<ctrl3d::core::SketchState> sketchState() const {
        return m_inSketch && activeSketch() != nullptr ? std::optional(m_sketchState) : std::nullopt;
    }
    // The entity added to the selection with Shift or Ctrl, for relations
    // between two entities.
    Entity secondEntity() const { return m_entity2; }
    void clearEntity();

    const std::vector<int>& selectedEdges() const { return m_selectedEdges; }
    // The corner at the end of the edge selected last, when the click was right on it.
    std::optional<QVector3D> selectedCorner() const { return m_selectedCorner; }
    bool hasSelectedFace() const { return m_selectedFace >= 0; }
    // Plane of the selected face as sketch plane data, when the face is
    // planar and parallel to a base plane.
    std::optional<ctrl3d::core::Sketch> selectedFacePlane() const;
    void clearSelection();

signals:
    // The left button went down and came up in one place: a click, not a drag.
    void clicked(const QPointF& position);
    // Any button went down in the view.
    void pressed();
    // New geometry drawn in the sketch. Constraint indices in the fragment
    // count from its own first line and circle.
    void fragmentDrawn(const ctrl3d::core::Sketch& fragment);
    // A dimension was placed; its value is the current measurement.
    void dimensionPlaced(const ctrl3d::core::SketchConstraint& dimension);
    void dimensionEditRequested(int constraintIndex);
    void entitySelected();
    // Geometry of the edited sketch was dragged; the sketch is already solved.
    void sketchEdited(const ctrl3d::core::Sketch& sketch);
    void deleteEntityRequested();
    // A sketch was clicked outside sketch mode.
    void sketchPicked(int sketchIndex, bool add);
    void sketchToolChanged();
    void selectionChanged();
    // A click outside a sketch that hit neither the model nor a sketch.
    void emptyClicked();
    // The green tick was clicked, or Enter pressed.
    void confirmRequested();
    void measuringChanged();
    // A point picked on the model while picking points; picking ended.
    void pointPicked(const QVector3D& point);
    void pointPickingFinished();
    // While picking points: a point of the route drawn over the model dragged elsewhere, one put
    // on a straight with Ctrl and a click, one taken away with Shift and a click on it.
    void routePointMoved(int run, int index, const QVector3D& point);
    void routePointInserted(int run, int index, const QVector3D& point);
    void routePointRemoved(int run, int index);
    // What was just measured, as a line of text.
    void measured(const QString& text);
    // The left button is dragged over the model, outside a sketch: how far,
    // in model millimetres across the screen, since the button went down.
    void modelDragged(const QVector3D& offset);
    void modelDragFinished();
    void statusMessage(const QString& text);
    // What draws the model: the graphics card and its load, or the processor.
    void renderInfoChanged(const QString& text);

protected:
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    struct PlaneFrame {
        QVector3D x, y, normal;
        QVector3D base;       // where the sketch origin sits in the model
        float offset = 0.0f;  // distance of the plane from the model origin
        QVector3D origin() const { return base; }
    };
    static PlaneFrame frameOf(const ctrl3d::core::Sketch& sketch);

    const ctrl3d::core::Sketch* activeSketch() const;
    void invalidate();  // the 3D picture must be rendered again
    // Drawing with the graphics card. The software renderer stays for
    // picking, and for drawing when OpenGL cannot be used.
    void uploadMesh();
    void drawWithGpu();
    void renderFrame();
    ctrl3d::view::Camera camera(float factor) const;
    QPointF project(const QVector3D& point) const;
    QPointF projectSketch(const PlaneFrame& frame, const ctrl3d::core::Point2& p) const;
    std::optional<ctrl3d::core::Point2> screenToSketch(const QPointF& pos) const;

    // Sketching.
    ctrl3d::core::Point2 snap(const ctrl3d::core::Point2& p, const QPointF& pos);
    void sketchClick(const QPointF& pos);
    void dimensionClick(const QPointF& pos);
    // What the dimension tool was pointed at.
    struct DimensionPick {
        // Edge is a straight edge of the model, as it falls on the sketch plane.
        enum class Kind { Point, Line, Circle, Arc, Edge };
        Kind kind = Kind::Point;
        ctrl3d::core::PointRef point;  // Point only
        int index = -1;                // line, circle or arc
        ctrl3d::core::SketchLine edge; // Edge only, sketch coordinates
        int modelEdge = -1;            // Edge only: its id on the body
    };
    int modelLineAt(const QPointF& pos) const;
    std::optional<DimensionPick> dimensionPickAt(const QPointF& pos) const;
    // The dimension of one thing (length, diameter, radius), or of two
    // (distance, distance from a line, angle). Nothing when there is none.
    static std::optional<ctrl3d::core::SketchConstraint> dimensionOf(const DimensionPick& pick);
    static std::optional<ctrl3d::core::SketchConstraint> dimensionBetween(
        const ctrl3d::core::Sketch& sketch, const DimensionPick& first,
        const DimensionPick& second);
    // Puts the text of a dimension at 'label' and lets its place decide what
    // is measured: across, up and down or straight between two points, and
    // which of the angles between two lines.
    static void settleDimension(const ctrl3d::core::Sketch& sketch,
                                ctrl3d::core::SketchConstraint& dimension,
                                const ctrl3d::core::Point2& label);

    // Measuring on the model.
    std::optional<ctrl3d::geom::MeasureTarget> measureTargetAt(const QPointF& pos);
    void measureClick(const QPointF& pos);
    void drawMeasurements(QPainter& painter) const;
    void drawMeasureTarget(QPainter& painter, const ctrl3d::geom::MeasureTarget& target) const;
    void drawReading(QPainter& painter, const ctrl3d::geom::Reading& reading) const;
    static QString readingText(const ctrl3d::geom::Reading& reading, bool detailed);
    void selectEntityAt(const QPointF& pos, bool add);
    void beginDrag(const QPointF& pos);
    void continueDrag(const QPointF& pos);
    void drawRelations(QPainter& painter, const PlaneFrame& frame,
                       const ctrl3d::core::Sketch& sketch) const;
    std::optional<ctrl3d::core::PointRef> pointAt(const QPointF& pos) const;
    void trimClick(const QPointF& pos);
    int lineAt(const ctrl3d::core::Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const;
    int circleAt(const ctrl3d::core::Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const;
    int arcAt(const ctrl3d::core::Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const;
    int dimensionAt(const QPointF& pos) const;
    void finishPendingDimension(const ctrl3d::core::Point2& label);

    // Corners of the model that lie in the sketch plane, and centres of its
    // round edges there: points to snap to and to dimension from.
    void collectModelPoints();
    void beginFastView();
    void buildOverlay();
    void placeOverlay();
    void pick(const QPointF& pos, bool add);

    void drawPlanes(QPainter& painter) const;
    void drawSketches(QPainter& painter);
    void drawDimension(QPainter& painter, const PlaneFrame& frame,
                       const ctrl3d::core::Sketch& sketch,
                       const ctrl3d::core::SketchConstraint& dimension, bool highlighted,
                       QRectF* textRect) const;
    void drawPreview(QPainter& painter);
    void drawSelectedEdges(QPainter& painter) const;
    void drawTriad(QPainter& painter) const;
    QPolygonF cubeSide(int side) const;
    int cubeSideAt(const QPointF& pos) const;
    QPointF cubeBase() const;
    std::optional<QPointF> cubeCorner(int corner) const;
    int cubeCornerAt(const QPointF& pos) const;

    ctrl3d::geom::Mesh m_mesh;
    ctrl3d::view::Frame m_frame;
    QImage m_image;            // the rendered 3D picture at widget size
    std::vector<float> m_edgeLines;  // visible model edges, widget pixels, x1 y1 x2 y2
    std::vector<int> m_markedFaces;
    quint32 m_markColor = 0;  // 0xFFRRGGBB, or 0 for the selection colour
    std::vector<ctrl3d::core::Point2> m_modelPoints;
    // Straight edges of the model as they fall on the sketch plane: the
    // dimension tool measures from them.
    std::vector<ctrl3d::core::SketchLine> m_modelLines;
    // Where on the body each of those points and lines comes from, so that
    // dimensions taken from them can follow the body.
    std::vector<ctrl3d::core::ModelRef> m_modelPointRefs;
    std::vector<int> m_modelLineEdges;
    ctrl3d::geom::Mesh m_sketchBody;  // see setSketchBody
    int m_hoverModelLine = -1;  // under the cursor of the dimension tool
    ctrl3d::core::SketchState m_sketchState;  // of the sketch being edited
    bool m_frameDirty = true;
    int m_factor = 2;          // render scale: 2 smooths edges, 1 is faster
    float m_frameFactor = 2.0f;  // scale the current picture was rendered at
    bool m_fast = false;       // a coarse picture while a big model is turned
    QTimer m_settle;           // brings the full quality picture back
    QVector3D m_pickedPoint;
    bool m_modelDrag = false;  // the left button went down on the model
    bool m_modelDragMoved = false;
    QPointF m_modelDragStart;

    bool m_gpu = false;        // OpenGL is set up and used for the model
    QString m_gpuName;         // the card OpenGL reports
    QString m_renderInfo;      // last text sent with renderInfoChanged
    QElapsedTimer m_infoClock; // limits how often that text changes
    void reportRenderInfo(double frameMs);
    std::unique_ptr<QOpenGLShaderProgram> m_faceProgram;
    std::unique_ptr<QOpenGLShaderProgram> m_lineProgram;
    QOpenGLBuffer m_faceBuffer{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_lineBuffer{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_tintBuffer{QOpenGLBuffer::VertexBuffer};  // the selected and marked faces
    QOpenGLVertexArrayObject m_vertexArray;
    int m_faceVertices = 0;
    int m_lineVertices = 0;
    int m_tintVertices = 0;
    bool m_seeThrough = false;  // some faces are see-through: a second, blended pass
    std::function<bool()> m_edgePicking;  // none: always
    std::vector<int> m_lineStart;         // first line vertex of every edge in the line buffer
    std::vector<MeshRange> m_movedRanges;  // changed in the mesh, not yet on the card
    QVector3D m_meshLow, m_meshHigh;       // the box round the mesh on the card
    QVector3D m_meshCenter;
    float m_meshRadius = 1.0f;
    quint64 m_meshVersion = 1;  // goes up whenever the mesh is replaced
    // What the buffers on the card were built from.
    struct Uploaded {
        quint64 meshVersion = 0;
        int selectedFace = -2;
        std::vector<int> moreFaces;
        std::vector<int> markedFaces;
        quint32 markColor = 0;
        bool dark = false;
    };
    Uploaded m_uploaded;

    // What a pick reads: a frame of depths and face ids, the camera that
    // drew it and the cursor in its pixels.
    struct PickView {
        const ctrl3d::view::Frame* frame = nullptr;
        ctrl3d::view::Camera camera;
        float factor = 1.0f;
        float x = 0.0f, y = 0.0f;
        float shiftX = 0.0f, shiftY = 0.0f;
    };
    PickView pickView(const QPointF& pos);
    ctrl3d::view::Frame m_pickFrame;  // the square round the cursor, when the card draws
    bool m_gridSnap = false;
    // Mouse navigation; see Settings.
    enum class Drag3D { None, Rotate, Pan, Zoom };
    Drag3D navigationFor(Qt::MouseButtons buttons, Qt::KeyboardModifiers modifiers) const;
    MouseBinding m_rotateBinding{Qt::MiddleButton, Qt::NoModifier};
    MouseBinding m_panBinding{Qt::MiddleButton, Qt::ControlModifier};
    MouseBinding m_zoomBinding{Qt::MiddleButton, Qt::ShiftModifier};
    float m_rotateSpeed = 0.5f;
    float m_wheelFactor = 1.15f;
    bool m_invertWheel = false;
    bool m_zoomToCursor = true;
    bool m_rightDragged = false;
    QPointF m_rightPress;
    QPointF m_pressPosition;  // where the left button went down  // the right button moved the view since it went down

    std::vector<ctrl3d::core::Sketch> m_sketches;
    std::vector<ctrl3d::core::SketchFrame> m_referencePlanes;
    std::vector<int> m_highlighted;
    int m_activeSketch = -1;

    QQuaternion m_rotation;
    QPointF m_pan;            // screen pixels
    float m_scale = 2.0f;     // pixels per millimetre
    QPointF m_lastMouse;
    bool m_fitPending = true;

    bool m_inSketch = false;
    PlaneFrame m_sketchFrame;
    SketchTool m_tool = SketchTool::None;
    std::optional<ctrl3d::core::Point2> m_anchor;      // first point of the shape being drawn
    std::optional<ctrl3d::core::Point2> m_chainStart;  // where the current line chain began
    std::optional<ctrl3d::core::Point2> m_cursor;      // snapped cursor position in the sketch
    std::optional<ctrl3d::core::Point2> m_rawCursor;   // cursor position without snapping
    // Arc tool: the centre is m_anchor, then the start point; the sweep
    // follows the cursor round the centre so that arcs over 180° work.
    std::optional<ctrl3d::core::Point2> m_arcStart;
    double m_arcSweep = 0.0;      // radians, positive counter-clockwise
    double m_arcLastAngle = 0.0;
    int m_inference = 0;      // line tool: 1 horizontal, 2 vertical, 0 none
    bool m_snappedToPoint = false;
    // Points the cursor is level with while drawing: one straight above or
    // below it, one straight beside it. A faint line is drawn to each.
    std::optional<ctrl3d::core::Point2> m_guideAbove;
    std::optional<ctrl3d::core::Point2> m_guideBeside;

    std::optional<DimensionPick> m_dimensionFirst;  // what the dimension tool picked first
    bool m_dimensionPaired = false;  // the dimension being placed already has its second pick
    std::optional<ctrl3d::core::SketchConstraint> m_pendingDimension;  // waiting for placement
    Entity m_entity;
    Entity m_entity2;

    // Geometry being dragged with the Select tool.
    struct Drag {
        enum class Kind { None, Point, Line, Circle, Label };  // Label: the text of a dimension
        Kind kind = Kind::None;
        ctrl3d::core::PointRef point;
        int index = -1;
        ctrl3d::core::Sketch start;   // the sketch when the button went down
        ctrl3d::core::Point2 from;    // where the drag started, sketch coordinates
        QPointF pressed;
        bool moved = false;
    };
    Drag m_drag;
    std::vector<QRectF> m_dimensionRects;  // text boxes of the active sketch's constraints

    int m_cubeCorner = 0;  // where the view cube stands: 0 bottom left, 1 bottom right, 2 top left, 3 top right, 4 nowhere
    int m_viewBar = 0;
    int m_cubeHover = -1;  // the side of the view cube under the cursor (0-5), or 6 + its corner
    int m_selectedFace = -1;
    std::vector<int> m_moreFaces;  // the faces selected before it, with Shift or Ctrl
    std::vector<int> m_selectedEdges;
    std::optional<QVector3D> m_selectedCorner;

    bool m_planesVisible = true;
    bool m_measuring = false;
    bool m_pointPicking = false;
    std::vector<std::vector<QVector3D>> m_routePreview;
    std::vector<std::vector<QVector3D>> m_deformed;
    QString m_deformedCaption;
    int m_routeDragRun = -1, m_routeDragIndex = -1;
    bool m_routeDragMoved = false;
    // The route's point under the cursor, and the straight: run and index (of its first point).
    std::optional<std::pair<int, int>> routeHandleAt(const QPointF& pos) const;
    std::optional<std::pair<int, int>> routeSegmentAt(const QPointF& pos, QVector3D& on) const;
    // Where the cursor is on the plane through 'through' square to the view.
    QVector3D onViewPlane(const QPointF& pos, const QVector3D& through) const;
    std::optional<QVector3D> modelPointAt(const QPointF& pos);
    void drawRoutePreview(QPainter& painter) const;
    void drawDeformedShape(QPainter& painter) const;
    std::optional<ctrl3d::geom::MeasureTarget> m_measureFirst;  // waiting for a second pick
    std::optional<ctrl3d::geom::MeasureTarget> m_measureHover;  // under the cursor
    std::optional<ctrl3d::geom::Reading> m_measureCurrent;      // of the pick in progress
    std::vector<ctrl3d::geom::Reading> m_readings;              // finished ones, kept on screen
    QToolButton* m_confirm = nullptr;

    QWidget* m_overlay = nullptr;  // view buttons floating at the top of the picture
    struct OverlayButton {
        QToolButton* button;
        QString icon;
    };
    std::vector<OverlayButton> m_overlayButtons;
};
