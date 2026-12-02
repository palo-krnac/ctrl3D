#pragma once

#include <QPointF>
#include <QQuaternion>
#include <QVector3D>
#include <QWidget>

#include "ctrl3d/geom/Kernel.h"

// Temporary 3D view for milestone M0. It draws the base planes, the origin
// and a flat-shaded mesh with QPainter so that navigation can be used and
// tested now. It will be replaced by the Filament PBR view; the public
// interface (setMesh, setStandardView, zoomToFit) is meant to stay.
//
// Navigation follows the usual mechanical CAD convention:
//   middle button drag          rotate
//   Ctrl + middle button drag   pan
//   Shift + middle button drag  zoom
//   wheel                       zoom at the cursor
//   middle button double click  zoom to fit
class Viewport : public QWidget {
    Q_OBJECT

public:
    enum class StandardView { Front, Back, Left, Right, Top, Bottom, Isometric };

    explicit Viewport(QWidget* parent = nullptr);

    void setMesh(const ctrl3d::geom::Mesh& mesh);
    void setStandardView(StandardView view);
    void zoomToFit();

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    QVector3D toView(const QVector3D& point) const;
    QPointF toScreen(const QVector3D& viewPoint) const;
    QPointF project(const QVector3D& point) const { return toScreen(toView(point)); }

    void drawPlanes(QPainter& painter) const;
    void drawMesh(QPainter& painter) const;
    void drawTriad(QPainter& painter) const;

    ctrl3d::geom::Mesh m_mesh;
    QQuaternion m_rotation;
    QPointF m_pan;            // screen pixels
    float m_scale = 2.0f;     // pixels per millimetre
    QPointF m_lastMouse;
    bool m_fitPending = true;
};
