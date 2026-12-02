#pragma once

#include <optional>
#include <vector>

#include <QPointF>
#include <QQuaternion>
#include <QString>
#include <QVector3D>
#include <QWidget>

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/view/Raster.h"

// The 3D view. It shows the body with hidden surfaces removed and crisp
// edges, lets the user pick faces and edges, and hosts sketching on a plane.
// Drawing goes through the software renderer in ctrl3d::view; it will be
// replaced by the Filament PBR view, keeping this class's interface.
//
// Navigation:
//   middle button drag          rotate
//   Ctrl + middle button drag   pan
//   Shift + middle button drag  zoom
//   wheel                       zoom at the cursor
//   middle button double click  zoom to fit
// Selection (outside a sketch):
//   left click on an edge or a face selects it, Ctrl adds edges
class Viewport : public QWidget {
    Q_OBJECT

public:
    enum class StandardView { Front, Back, Left, Right, Top, Bottom, Isometric };
    enum class SketchTool { None, Line, Rectangle, Circle };

    explicit Viewport(QWidget* parent = nullptr);

    void setMesh(const ctrl3d::geom::Mesh& mesh, bool fit);
    // Sketches to draw; activeIndex is the one being edited, or -1.
    void setSketches(std::vector<ctrl3d::core::Sketch> sketches, int activeIndex);

    void setStandardView(StandardView view);
    void zoomToFit();

    // Enters sketch mode on the plane described by planeInfo (its plane,
    // offset and flipped fields) and turns the view to face that plane.
    void beginSketch(const ctrl3d::core::Sketch& planeInfo);
    void endSketch();
    bool inSketch() const { return m_inSketch; }
    void setSketchTool(SketchTool tool);
    SketchTool sketchTool() const { return m_tool; }

    const std::vector<int>& selectedEdges() const { return m_selectedEdges; }
    bool hasSelectedFace() const { return m_selectedFace >= 0; }
    // Plane of the selected face as sketch plane data, when the face is
    // planar and parallel to a base plane.
    std::optional<ctrl3d::core::Sketch> selectedFacePlane() const;
    void clearSelection();

signals:
    void linesDrawn(const std::vector<ctrl3d::core::SketchLine>& lines);
    void circleDrawn(const ctrl3d::core::SketchCircle& circle);
    void sketchToolChanged();
    void selectionChanged();
    void statusMessage(const QString& text);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    struct PlaneFrame {
        QVector3D x, y, normal;
        float offset = 0.0f;
        QVector3D origin() const { return normal * offset; }
    };
    static PlaneFrame frameOf(const ctrl3d::core::Sketch& sketch);

    ctrl3d::view::Camera camera() const;
    QPointF project(const QVector3D& point) const;
    QPointF projectSketch(const PlaneFrame& frame, const ctrl3d::core::Point2& p) const;
    std::optional<ctrl3d::core::Point2> screenToSketch(const QPointF& pos) const;
    ctrl3d::core::Point2 snap(const ctrl3d::core::Point2& p, const QPointF& pos) const;

    void buildOverlay();
    void placeOverlay();
    void sketchClick(const QPointF& pos);
    void pick(const QPointF& pos, bool add);

    void drawPlanes(QPainter& painter) const;
    void drawSketches(QPainter& painter) const;
    void drawPreview(QPainter& painter) const;
    void drawSelectedEdges(QPainter& painter) const;
    void drawTriad(QPainter& painter) const;

    ctrl3d::geom::Mesh m_mesh;
    ctrl3d::view::Frame m_frame;
    std::vector<ctrl3d::core::Sketch> m_sketches;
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

    int m_selectedFace = -1;
    std::vector<int> m_selectedEdges;

    QWidget* m_overlay = nullptr;  // view buttons floating in the corner
};
