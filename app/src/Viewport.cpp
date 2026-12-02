#include "Viewport.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QWheelEvent>

#include "Theme.h"

namespace {

constexpr float kPlaneSize = 60.0f;  // half side of a base plane, mm

QVector3D vertex(const ctrl3d::geom::Mesh& mesh, std::uint32_t index) {
    const std::size_t i = static_cast<std::size_t>(index) * 3;
    return {mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]};
}

QColor mix(const QColor& a, const QColor& b, float t) {
    return QColor::fromRgbF(a.redF() + (b.redF() - a.redF()) * t,
                            a.greenF() + (b.greenF() - a.greenF()) * t,
                            a.blueF() + (b.blueF() - a.blueF()) * t);
}

}  // namespace

Viewport::Viewport(QWidget* parent) : QWidget(parent) {
    setMinimumSize(320, 240);
    setFocusPolicy(Qt::StrongFocus);
    setStandardView(StandardView::Isometric);
}

void Viewport::setMesh(const ctrl3d::geom::Mesh& mesh) {
    m_mesh = mesh;
    zoomToFit();
}

void Viewport::setStandardView(StandardView view) {
    const auto aboutX = [](float deg) { return QQuaternion::fromAxisAndAngle(1, 0, 0, deg); };
    const auto aboutY = [](float deg) { return QQuaternion::fromAxisAndAngle(0, 1, 0, deg); };

    // The front plane is XY and the viewer looks along -Z, the usual mechanical CAD convention.
    switch (view) {
        case StandardView::Front:     m_rotation = QQuaternion(); break;
        case StandardView::Back:      m_rotation = aboutY(180.0f); break;
        case StandardView::Left:      m_rotation = aboutY(90.0f); break;
        case StandardView::Right:     m_rotation = aboutY(-90.0f); break;
        case StandardView::Top:       m_rotation = aboutX(90.0f); break;
        case StandardView::Bottom:    m_rotation = aboutX(-90.0f); break;
        case StandardView::Isometric: m_rotation = aboutX(35.264f) * aboutY(-45.0f); break;
    }
    update();
}

void Viewport::zoomToFit() {
    if (width() <= 0 || height() <= 0) {
        m_fitPending = true;
        return;
    }
    m_fitPending = false;

    // Fit a sphere around the planes and the mesh, so the fit does not
    // depend on the current rotation.
    float radius = kPlaneSize * 1.5f;
    for (std::size_t i = 0; i + 2 < m_mesh.positions.size(); i += 3) {
        const QVector3D p(m_mesh.positions[i], m_mesh.positions[i + 1], m_mesh.positions[i + 2]);
        radius = std::max(radius, p.length());
    }
    m_scale = 0.45f * static_cast<float>(std::min(width(), height())) / radius;
    m_pan = QPointF(0, 0);
    update();
}

QVector3D Viewport::toView(const QVector3D& point) const {
    return m_rotation.rotatedVector(point);
}

QPointF Viewport::toScreen(const QVector3D& v) const {
    return QPointF(width() / 2.0 + m_pan.x() + v.x() * m_scale,
                   height() / 2.0 + m_pan.y() - v.y() * m_scale);
}

void Viewport::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), Theme::background());

    drawPlanes(painter);
    drawMesh(painter);
    drawTriad(painter);
}

void Viewport::drawPlanes(QPainter& painter) const {
    struct Plane {
        QVector3D u, v;
        QString label;
    };
    const Plane planes[] = {
        {{1, 0, 0}, {0, 1, 0}, tr("Predná rovina")},
        {{1, 0, 0}, {0, 0, 1}, tr("Horná rovina")},
        {{0, 0, 1}, {0, 1, 0}, tr("Pravá rovina")},
    };

    QPen pen(Theme::disabled());
    pen.setWidthF(1.0);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);

    for (const Plane& plane : planes) {
        const QVector3D a = (-plane.u - plane.v) * kPlaneSize;
        const QVector3D b = (plane.u - plane.v) * kPlaneSize;
        const QVector3D c = (plane.u + plane.v) * kPlaneSize;
        const QVector3D d = (-plane.u + plane.v) * kPlaneSize;
        QPolygonF outline;
        outline << project(a) << project(b) << project(c) << project(d);
        painter.drawPolygon(outline);
        painter.drawText(project(d) + QPointF(4, -4), plane.label);
    }

    // Origin.
    painter.setPen(QPen(Theme::foreground(), 1.5));
    const QPointF origin = project({0, 0, 0});
    painter.drawLine(origin - QPointF(6, 0), origin + QPointF(6, 0));
    painter.drawLine(origin - QPointF(0, 6), origin + QPointF(0, 6));
}

void Viewport::drawMesh(QPainter& painter) const {
    if (m_mesh.empty()) {
        return;
    }

    struct Triangle {
        QPointF points[3];
        float depth;
        float shade;
    };
    std::vector<Triangle> triangles;
    triangles.reserve(m_mesh.triangleCount());

    const QVector3D light = QVector3D(0.35f, 0.5f, 0.8f).normalized();
    for (std::size_t i = 0; i + 2 < m_mesh.indices.size(); i += 3) {
        const QVector3D a = toView(vertex(m_mesh, m_mesh.indices[i]));
        const QVector3D b = toView(vertex(m_mesh, m_mesh.indices[i + 1]));
        const QVector3D c = toView(vertex(m_mesh, m_mesh.indices[i + 2]));
        const QVector3D normal = QVector3D::crossProduct(b - a, c - a).normalized();
        Triangle triangle;
        triangle.points[0] = toScreen(a);
        triangle.points[1] = toScreen(b);
        triangle.points[2] = toScreen(c);
        triangle.depth = (a.z() + b.z() + c.z()) / 3.0f;
        triangle.shade = std::abs(QVector3D::dotProduct(normal, light));
        triangles.push_back(triangle);
    }

    // Painter's algorithm: far triangles first. Good enough for M0.
    std::sort(triangles.begin(), triangles.end(),
              [](const Triangle& l, const Triangle& r) { return l.depth < r.depth; });

    const QColor dark = mix(Theme::background(), Theme::foreground(), 0.55f);
    const QColor bright = mix(Theme::background(), Theme::foreground(), 0.12f);
    for (const Triangle& triangle : triangles) {
        const QColor color = mix(dark, bright, triangle.shade);
        painter.setPen(QPen(color, 1.0));
        painter.setBrush(color);
        painter.drawPolygon(triangle.points, 3);
    }
}

void Viewport::drawTriad(QPainter& painter) const {
    const QPointF base(48, height() - 48);
    const float length = 30.0f;
    const struct {
        QVector3D axis;
        const char* label;
    } axes[] = {{{1, 0, 0}, "X"}, {{0, 1, 0}, "Y"}, {{0, 0, 1}, "Z"}};

    painter.setPen(QPen(Theme::foreground(), 1.5));
    for (const auto& item : axes) {
        const QVector3D v = toView(item.axis);
        const QPointF tip = base + QPointF(v.x() * length, -v.y() * length);
        painter.drawLine(base, tip);
        painter.drawText(tip + QPointF(v.x() * 8 - 4, -v.y() * 8 + 4), QString::fromLatin1(item.label));
    }
}

void Viewport::mousePressEvent(QMouseEvent* event) {
    m_lastMouse = event->position();
    setFocus();
}

void Viewport::mouseMoveEvent(QMouseEvent* event) {
    const QPointF delta = event->position() - m_lastMouse;
    m_lastMouse = event->position();

    if (!(event->buttons() & Qt::MiddleButton)) {
        return;
    }
    if (event->modifiers() & Qt::ControlModifier) {
        m_pan += delta;
    } else if (event->modifiers() & Qt::ShiftModifier) {
        m_scale *= std::pow(1.01f, static_cast<float>(-delta.y()));
    } else {
        const QQuaternion yaw = QQuaternion::fromAxisAndAngle(0, 1, 0, static_cast<float>(delta.x()) * 0.5f);
        const QQuaternion pitch = QQuaternion::fromAxisAndAngle(1, 0, 0, static_cast<float>(delta.y()) * 0.5f);
        m_rotation = (yaw * pitch * m_rotation).normalized();
    }
    update();
}

void Viewport::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton) {
        zoomToFit();
    }
}

void Viewport::wheelEvent(QWheelEvent* event) {
    const float steps = static_cast<float>(event->angleDelta().y()) / 120.0f;
    const float factor = std::pow(1.15f, steps);

    // Keep the point under the cursor fixed while zooming.
    const QPointF center(width() / 2.0, height() / 2.0);
    const QPointF cursor = event->position() - center;
    m_pan = cursor - (cursor - m_pan) * factor;
    m_scale *= factor;
    update();
}

void Viewport::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (m_fitPending) {
        zoomToFit();
    }
}
