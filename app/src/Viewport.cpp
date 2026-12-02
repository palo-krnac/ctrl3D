#include "Viewport.h"

#include <algorithm>
#include <cmath>

#include <QGridLayout>
#include <QImage>
#include <QKeyEvent>
#include <QMatrix3x3>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QToolButton>
#include <QWheelEvent>

#include "Theme.h"

using ctrl3d::core::Point2;
using ctrl3d::core::Sketch;
using ctrl3d::core::SketchCircle;
using ctrl3d::core::SketchLine;
using ctrl3d::core::SketchPlane;

namespace {

constexpr float kPlaneSize = 60.0f;   // half side of a base plane, mm
constexpr double kSnapPixels = 10.0;  // endpoint snap distance on screen
constexpr float kPickPixels = 6.0f;   // edge pick distance on screen

const QColor kSketchColor(0x15, 0x65, 0xC0);     // geometry of the sketch being edited
const QColor kSelectionColor(0x1E, 0x88, 0xE5);  // selected edges

std::uint32_t argb(const QColor& color) { return color.rgb(); }

}  // namespace

Viewport::Viewport(QWidget* parent) : QWidget(parent) {
    setMinimumSize(320, 240);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setStandardView(StandardView::Isometric);
    buildOverlay();
}

// ---------------------------------------------------------------------------
// View buttons floating in the top right corner of the picture.

void Viewport::buildOverlay() {
    m_overlay = new QWidget(this);
    m_overlay->setObjectName("viewOverlay");
    m_overlay->setStyleSheet(
        "#viewOverlay { background: rgba(127, 127, 127, 40); border-radius: 6px; }"
        "#viewOverlay QToolButton { padding: 3px 6px; }");
    auto* grid = new QGridLayout(m_overlay);
    grid->setContentsMargins(4, 4, 4, 4);
    grid->setSpacing(2);

    const struct {
        const char* text;
        StandardView view;
        int row, column;
        Qt::Key key;
    } buttons[] = {
        {QT_TR_NOOP("Spredu"), StandardView::Front, 0, 0, Qt::Key_1},
        {QT_TR_NOOP("Zozadu"), StandardView::Back, 0, 1, Qt::Key_2},
        {QT_TR_NOOP("Zľava"), StandardView::Left, 1, 0, Qt::Key_3},
        {QT_TR_NOOP("Sprava"), StandardView::Right, 1, 1, Qt::Key_4},
        {QT_TR_NOOP("Zhora"), StandardView::Top, 2, 0, Qt::Key_5},
        {QT_TR_NOOP("Zdola"), StandardView::Bottom, 2, 1, Qt::Key_6},
        {QT_TR_NOOP("Izometria"), StandardView::Isometric, 3, 0, Qt::Key_7},
    };
    for (const auto& item : buttons) {
        auto* button = new QToolButton(m_overlay);
        button->setText(tr(item.text));
        button->setAutoRaise(true);
        button->setFocusPolicy(Qt::NoFocus);
        button->setShortcut(QKeySequence(Qt::CTRL | item.key));
        button->setToolTip(tr(item.text) + QStringLiteral(" (Ctrl+%1)").arg(item.key - Qt::Key_0));
        const StandardView view = item.view;
        connect(button, &QToolButton::clicked, this, [this, view] { setStandardView(view); });
        grid->addWidget(button, item.row, item.column);
    }
    auto* fit = new QToolButton(m_overlay);
    fit->setText(tr("Všetko"));
    fit->setAutoRaise(true);
    fit->setFocusPolicy(Qt::NoFocus);
    fit->setShortcut(QKeySequence(Qt::Key_F));
    fit->setToolTip(tr("Zobraziť všetko (F)"));
    connect(fit, &QToolButton::clicked, this, [this] { zoomToFit(); });
    grid->addWidget(fit, 3, 1);

    m_overlay->adjustSize();
    placeOverlay();
}

void Viewport::placeOverlay() {
    if (m_overlay != nullptr) {
        m_overlay->move(width() - m_overlay->width() - 10, 10);
    }
}

// ---------------------------------------------------------------------------
// Data

void Viewport::setMesh(const ctrl3d::geom::Mesh& mesh, bool fit) {
    m_mesh = mesh;
    m_selectedFace = -1;
    m_selectedEdges.clear();
    if (fit) {
        zoomToFit();
    }
    update();
}

void Viewport::setSketches(std::vector<Sketch> sketches, int activeIndex) {
    m_sketches = std::move(sketches);
    m_activeSketch = activeIndex;
    update();
}

void Viewport::setStandardView(StandardView view) {
    const auto aboutX = [](float deg) { return QQuaternion::fromAxisAndAngle(1, 0, 0, deg); };
    const auto aboutY = [](float deg) { return QQuaternion::fromAxisAndAngle(0, 1, 0, deg); };

    // The front plane is XY and the viewer looks along -Z.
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

    // Fit a sphere around everything, so the fit does not depend on rotation.
    float radius = m_mesh.empty() ? kPlaneSize * 1.5f : 1.0f;
    for (std::size_t i = 0; i + 2 < m_mesh.positions.size(); i += 3) {
        radius = std::max(radius, QVector3D(m_mesh.positions[i], m_mesh.positions[i + 1],
                                            m_mesh.positions[i + 2]).length());
    }
    for (const Sketch& sketch : m_sketches) {
        const PlaneFrame frame = frameOf(sketch);
        const auto grow = [&](const Point2& p, double extra) {
            const QVector3D world = frame.origin() + frame.x * static_cast<float>(p.x) +
                                    frame.y * static_cast<float>(p.y);
            radius = std::max(radius, world.length() + static_cast<float>(extra));
        };
        for (const SketchLine& line : sketch.lines) {
            grow(line.a, 0.0);
            grow(line.b, 0.0);
        }
        for (const SketchCircle& circle : sketch.circles) {
            grow(circle.center, circle.radius);
        }
    }
    m_scale = 0.42f * static_cast<float>(std::min(width(), height())) / radius;
    m_pan = QPointF(0, 0);
    update();
}

// ---------------------------------------------------------------------------
// Sketch mode

Viewport::PlaneFrame Viewport::frameOf(const Sketch& sketch) {
    PlaneFrame frame;
    switch (sketch.plane) {
        case SketchPlane::Front: frame = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, 0.0f}; break;
        case SketchPlane::Top:   frame = {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, 0.0f}; break;
        case SketchPlane::Right: frame = {{0, 0, -1}, {0, 1, 0}, {1, 0, 0}, 0.0f}; break;
    }
    frame.offset = static_cast<float>(sketch.offset);
    return frame;
}

void Viewport::beginSketch(const Sketch& planeInfo) {
    m_inSketch = true;
    m_sketchFrame = frameOf(planeInfo);
    m_anchor.reset();
    m_chainStart.reset();
    m_cursor.reset();
    clearSelection();

    // Turn the view to face the plane, from the side the face looks to.
    StandardView view = StandardView::Front;
    switch (planeInfo.plane) {
        case SketchPlane::Front:
            view = planeInfo.flipped ? StandardView::Back : StandardView::Front;
            break;
        case SketchPlane::Top:
            view = planeInfo.flipped ? StandardView::Bottom : StandardView::Top;
            break;
        case SketchPlane::Right:
            view = planeInfo.flipped ? StandardView::Left : StandardView::Right;
            break;
    }
    setStandardView(view);
    setFocus();
}

void Viewport::endSketch() {
    m_inSketch = false;
    m_tool = SketchTool::None;
    m_anchor.reset();
    m_chainStart.reset();
    m_cursor.reset();
    setCursor(Qt::ArrowCursor);
    update();
}

void Viewport::setSketchTool(SketchTool tool) {
    m_tool = tool;
    m_anchor.reset();
    m_chainStart.reset();
    setCursor(m_inSketch && tool != SketchTool::None ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

std::optional<Point2> Viewport::screenToSketch(const QPointF& pos) const {
    // A screen point is a line through the model along the view direction.
    const float vx = static_cast<float>(pos.x() - width() / 2.0 - m_pan.x()) / m_scale;
    const float vy = -static_cast<float>(pos.y() - height() / 2.0 - m_pan.y()) / m_scale;
    const QQuaternion inverse = m_rotation.conjugated();
    const QVector3D start = inverse.rotatedVector(QVector3D(vx, vy, 0.0f));
    const QVector3D direction = inverse.rotatedVector(QVector3D(0.0f, 0.0f, 1.0f));

    const float along = QVector3D::dotProduct(m_sketchFrame.normal, direction);
    if (std::abs(along) < 1e-4f) {
        return std::nullopt;  // the plane is seen edge-on
    }
    const float t =
        (m_sketchFrame.offset - QVector3D::dotProduct(m_sketchFrame.normal, start)) / along;
    const QVector3D hit = start + direction * t - m_sketchFrame.origin();
    return Point2{QVector3D::dotProduct(hit, m_sketchFrame.x),
                  QVector3D::dotProduct(hit, m_sketchFrame.y)};
}

Point2 Viewport::snap(const Point2& p, const QPointF& pos) const {
    // 1. Existing points of the sketch being edited, and the origin.
    std::vector<Point2> targets = {{0.0, 0.0}};
    if (m_activeSketch >= 0 && m_activeSketch < static_cast<int>(m_sketches.size())) {
        const Sketch& sketch = m_sketches[static_cast<std::size_t>(m_activeSketch)];
        for (const SketchLine& line : sketch.lines) {
            targets.push_back(line.a);
            targets.push_back(line.b);
        }
        for (const SketchCircle& circle : sketch.circles) {
            targets.push_back(circle.center);
        }
    }
    if (m_chainStart) {
        targets.push_back(*m_chainStart);
    }
    double best = kSnapPixels;
    std::optional<Point2> found;
    for (const Point2& target : targets) {
        const QPointF screen = projectSketch(m_sketchFrame, target);
        const double distance = std::hypot(screen.x() - pos.x(), screen.y() - pos.y());
        if (distance < best) {
            best = distance;
            found = target;
        }
    }
    if (found) {
        return *found;
    }

    // 2. A grid whose step is at least a few pixels: 1, 5, 10, 50, 100 mm...
    double step = 1.0;
    for (const double candidate : {1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0}) {
        step = candidate;
        if (candidate * m_scale >= 6.0) {
            break;
        }
    }
    return {std::round(p.x / step) * step, std::round(p.y / step) * step};
}

void Viewport::sketchClick(const QPointF& pos) {
    const auto raw = screenToSketch(pos);
    if (!raw) {
        return;
    }
    const Point2 p = snap(*raw, pos);
    const auto same = [](const Point2& a, const Point2& b) {
        return std::hypot(a.x - b.x, a.y - b.y) < 1e-9;
    };

    switch (m_tool) {
        case SketchTool::Line:
            if (!m_anchor) {
                m_anchor = p;
                m_chainStart = p;
            } else if (!same(*m_anchor, p)) {
                emit linesDrawn({SketchLine{*m_anchor, p}});
                if (m_chainStart && same(*m_chainStart, p)) {
                    m_anchor.reset();  // the chain closed into a profile
                    m_chainStart.reset();
                } else {
                    m_anchor = p;
                }
            }
            break;
        case SketchTool::Rectangle:
            if (!m_anchor) {
                m_anchor = p;
            } else if (std::abs(p.x - m_anchor->x) > 1e-9 && std::abs(p.y - m_anchor->y) > 1e-9) {
                const Point2 a = *m_anchor;
                emit linesDrawn({SketchLine{{a.x, a.y}, {p.x, a.y}}, SketchLine{{p.x, a.y}, {p.x, p.y}},
                                 SketchLine{{p.x, p.y}, {a.x, p.y}}, SketchLine{{a.x, p.y}, {a.x, a.y}}});
                m_anchor.reset();
            }
            break;
        case SketchTool::Circle:
            if (!m_anchor) {
                m_anchor = p;
            } else {
                const double radius = std::hypot(p.x - m_anchor->x, p.y - m_anchor->y);
                if (radius > 1e-9) {
                    emit circleDrawn(SketchCircle{*m_anchor, radius});
                    m_anchor.reset();
                }
            }
            break;
        case SketchTool::None:
            break;
    }
    update();
}

// ---------------------------------------------------------------------------
// Selection

void Viewport::pick(const QPointF& pos, bool add) {
    const ctrl3d::view::Camera cam = camera();
    const int edge = ctrl3d::view::pickEdge(m_mesh, cam, m_frame, static_cast<float>(pos.x()),
                                            static_cast<float>(pos.y()), kPickPixels);
    if (edge >= 0) {
        const auto it = std::find(m_selectedEdges.begin(), m_selectedEdges.end(), edge);
        if (!add) {
            m_selectedEdges.assign(1, edge);
        } else if (it == m_selectedEdges.end()) {
            m_selectedEdges.push_back(edge);
        } else {
            m_selectedEdges.erase(it);
        }
        m_selectedFace = -1;
    } else {
        m_selectedFace = ctrl3d::view::pickFace(m_frame, static_cast<int>(pos.x()),
                                                static_cast<int>(pos.y()));
        if (!add) {
            m_selectedEdges.clear();
        }
    }
    emit selectionChanged();
    update();
}

void Viewport::clearSelection() {
    if (m_selectedFace >= 0 || !m_selectedEdges.empty()) {
        m_selectedFace = -1;
        m_selectedEdges.clear();
        emit selectionChanged();
        update();
    }
}

std::optional<Sketch> Viewport::selectedFacePlane() const {
    ctrl3d::view::Vec3 point, normal;
    if (m_selectedFace < 0 || !ctrl3d::view::facePlane(m_mesh, m_selectedFace, point, normal)) {
        return std::nullopt;
    }
    Sketch info;
    const float limit = 0.9999f;
    if (std::abs(normal.z) > limit) {
        info.plane = SketchPlane::Front;
        info.offset = point.z;
        info.flipped = normal.z < 0.0f;
    } else if (std::abs(normal.y) > limit) {
        info.plane = SketchPlane::Top;
        info.offset = point.y;
        info.flipped = normal.y < 0.0f;
    } else if (std::abs(normal.x) > limit) {
        info.plane = SketchPlane::Right;
        info.offset = point.x;
        info.flipped = normal.x < 0.0f;
    } else {
        return std::nullopt;  // an inclined face; not supported yet
    }
    // Avoid noise such as 39.999998 from the single precision display mesh.
    info.offset = std::round(info.offset * 1e4) / 1e4;
    return info;
}

// ---------------------------------------------------------------------------
// Projection

ctrl3d::view::Camera Viewport::camera() const {
    ctrl3d::view::Camera cam;
    const QMatrix3x3 m = m_rotation.toRotationMatrix();
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            cam.rotation[static_cast<std::size_t>(row * 3 + column)] = m(row, column);
        }
    }
    cam.scale = m_scale;
    cam.cx = static_cast<float>(width() / 2.0 + m_pan.x());
    cam.cy = static_cast<float>(height() / 2.0 + m_pan.y());
    return cam;
}

QPointF Viewport::project(const QVector3D& point) const {
    const QVector3D v = m_rotation.rotatedVector(point);
    return QPointF(width() / 2.0 + m_pan.x() + v.x() * m_scale,
                   height() / 2.0 + m_pan.y() - v.y() * m_scale);
}

QPointF Viewport::projectSketch(const PlaneFrame& frame, const Point2& p) const {
    return project(frame.origin() + frame.x * static_cast<float>(p.x) +
                   frame.y * static_cast<float>(p.y));
}

// ---------------------------------------------------------------------------
// Painting

void Viewport::paintEvent(QPaintEvent*) {
    ctrl3d::view::Style style;
    style.background = argb(Theme::background());
    style.selectedFace = argb(kSelectionColor);
    const bool dark = Theme::mode() == Theme::Mode::Dark;
    style.solidDark = dark ? 0xFF4A4A4A : 0xFF7A7A7A;
    style.solidLight = dark ? 0xFFC8C8C8 : 0xFFEDEDED;
    style.edge = dark ? 0xFF000000 : 0xFF151515;

    m_frame.reset(width(), height(), style.background);
    const ctrl3d::view::Camera cam = camera();
    ctrl3d::view::renderMesh(m_mesh, cam, style, m_selectedFace, m_frame);
    ctrl3d::view::renderEdges(m_mesh, cam, style, m_frame);

    QPainter painter(this);
    if (m_frame.width > 0 && m_frame.height > 0) {
        const QImage image(reinterpret_cast<const uchar*>(m_frame.color.data()), m_frame.width,
                           m_frame.height, m_frame.width * 4, QImage::Format_RGB32);
        painter.drawImage(0, 0, image);
    }
    painter.setRenderHint(QPainter::Antialiasing);

    drawPlanes(painter);
    drawSelectedEdges(painter);
    drawSketches(painter);
    drawPreview(painter);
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

    // With a body on screen the planes step back; they stay as thin outlines.
    QColor color = Theme::disabled();
    color.setAlpha(m_mesh.empty() ? 255 : 110);
    painter.setPen(QPen(color, 1.0));
    painter.setBrush(Qt::NoBrush);

    for (const Plane& plane : planes) {
        const QVector3D a = (-plane.u - plane.v) * kPlaneSize;
        const QVector3D b = (plane.u - plane.v) * kPlaneSize;
        const QVector3D c = (plane.u + plane.v) * kPlaneSize;
        const QVector3D d = (-plane.u + plane.v) * kPlaneSize;
        QPolygonF outline;
        outline << project(a) << project(b) << project(c) << project(d);
        painter.drawPolygon(outline);
        if (m_mesh.empty()) {
            painter.drawText(project(d) + QPointF(4, -4), plane.label);
        }
    }

    painter.setPen(QPen(Theme::foreground(), 1.5));
    const QPointF origin = project({0, 0, 0});
    painter.drawLine(origin - QPointF(6, 0), origin + QPointF(6, 0));
    painter.drawLine(origin - QPointF(0, 6), origin + QPointF(0, 6));
}

void Viewport::drawSketches(QPainter& painter) const {
    painter.setBrush(Qt::NoBrush);
    for (std::size_t i = 0; i < m_sketches.size(); ++i) {
        const Sketch& sketch = m_sketches[i];
        const bool active = static_cast<int>(i) == m_activeSketch;
        if (!active && m_inSketch) {
            continue;  // while sketching, only the edited sketch is shown
        }
        painter.setPen(active ? QPen(kSketchColor, 2.0) : QPen(Theme::disabled(), 1.0));
        const PlaneFrame frame = frameOf(sketch);

        for (const SketchLine& line : sketch.lines) {
            painter.drawLine(projectSketch(frame, line.a), projectSketch(frame, line.b));
        }
        for (const SketchCircle& circle : sketch.circles) {
            QPolygonF polygon;
            for (int step = 0; step < 72; ++step) {
                const double angle = step * 2.0 * 3.14159265358979323846 / 72.0;
                polygon << projectSketch(frame,
                                         {circle.center.x + circle.radius * std::cos(angle),
                                          circle.center.y + circle.radius * std::sin(angle)});
            }
            painter.drawPolygon(polygon);
        }
        if (active) {
            painter.setBrush(kSketchColor);
            for (const SketchLine& line : sketch.lines) {
                painter.drawEllipse(projectSketch(frame, line.a), 2.5, 2.5);
                painter.drawEllipse(projectSketch(frame, line.b), 2.5, 2.5);
            }
            painter.setBrush(Qt::NoBrush);
        }
    }
}

void Viewport::drawPreview(QPainter& painter) const {
    if (!m_inSketch || !m_cursor) {
        return;
    }
    const QPointF cursor = projectSketch(m_sketchFrame, *m_cursor);

    if (m_anchor) {
        QPen pen(kSketchColor, 1.5, Qt::DashLine);
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        const QPointF anchor = projectSketch(m_sketchFrame, *m_anchor);
        QString size;
        switch (m_tool) {
            case SketchTool::Line:
                painter.drawLine(anchor, cursor);
                size = QString::number(
                    std::hypot(m_cursor->x - m_anchor->x, m_cursor->y - m_anchor->y), 'f', 2);
                break;
            case SketchTool::Rectangle: {
                QPolygonF polygon;
                polygon << anchor << projectSketch(m_sketchFrame, {m_cursor->x, m_anchor->y})
                        << cursor << projectSketch(m_sketchFrame, {m_anchor->x, m_cursor->y});
                painter.drawPolygon(polygon);
                size = QStringLiteral("%1 × %2")
                           .arg(std::abs(m_cursor->x - m_anchor->x), 0, 'f', 2)
                           .arg(std::abs(m_cursor->y - m_anchor->y), 0, 'f', 2);
                break;
            }
            case SketchTool::Circle: {
                const double radius =
                    std::hypot(m_cursor->x - m_anchor->x, m_cursor->y - m_anchor->y);
                const double pixels = radius * m_scale;
                painter.drawEllipse(anchor, pixels, pixels);
                size = QStringLiteral("R %1").arg(radius, 0, 'f', 2);
                break;
            }
            case SketchTool::None:
                break;
        }
        if (!size.isEmpty()) {
            painter.setPen(Theme::foreground());
            painter.drawText(cursor + QPointF(14, -10), size + QStringLiteral(" mm"));
        }
    }

    if (m_tool != SketchTool::None) {
        painter.setPen(QPen(kSketchColor, 1.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(cursor, 4.0, 4.0);
    }
}

void Viewport::drawSelectedEdges(QPainter& painter) const {
    painter.setPen(QPen(kSelectionColor, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (const int edge : m_selectedEdges) {
        if (edge < 0 || edge >= static_cast<int>(m_mesh.edges.size())) {
            continue;
        }
        const std::vector<float>& line = m_mesh.edges[static_cast<std::size_t>(edge)];
        QPolygonF polyline;
        for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
            polyline << project({line[i], line[i + 1], line[i + 2]});
        }
        painter.drawPolyline(polyline);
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
        const QVector3D v = m_rotation.rotatedVector(item.axis);
        const QPointF tip = base + QPointF(v.x() * length, -v.y() * length);
        painter.drawLine(base, tip);
        painter.drawText(tip + QPointF(v.x() * 8 - 4, -v.y() * 8 + 4),
                         QString::fromLatin1(item.label));
    }
}

// ---------------------------------------------------------------------------
// Input

void Viewport::mousePressEvent(QMouseEvent* event) {
    m_lastMouse = event->position();
    setFocus();

    if (event->button() == Qt::LeftButton) {
        if (m_inSketch) {
            if (m_tool != SketchTool::None) {
                sketchClick(event->position());
            }
        } else {
            pick(event->position(), event->modifiers().testFlag(Qt::ControlModifier));
        }
    } else if (event->button() == Qt::RightButton && m_inSketch && m_anchor) {
        m_anchor.reset();  // end the line chain or cancel the shape
        m_chainStart.reset();
        update();
    }
}

void Viewport::mouseMoveEvent(QMouseEvent* event) {
    const QPointF delta = event->position() - m_lastMouse;
    m_lastMouse = event->position();

    if (event->buttons() & Qt::MiddleButton) {
        if (event->modifiers() & Qt::ControlModifier) {
            m_pan += delta;
        } else if (event->modifiers() & Qt::ShiftModifier) {
            m_scale *= std::pow(1.01f, static_cast<float>(-delta.y()));
        } else {
            const QQuaternion yaw =
                QQuaternion::fromAxisAndAngle(0, 1, 0, static_cast<float>(delta.x()) * 0.5f);
            const QQuaternion pitch =
                QQuaternion::fromAxisAndAngle(1, 0, 0, static_cast<float>(delta.y()) * 0.5f);
            m_rotation = (yaw * pitch * m_rotation).normalized();
        }
        update();
    }

    if (m_inSketch) {
        const auto raw = screenToSketch(event->position());
        if (raw) {
            m_cursor = snap(*raw, event->position());
            emit statusMessage(tr("X %1   Y %2 mm")
                                   .arg(m_cursor->x, 0, 'f', 2)
                                   .arg(m_cursor->y, 0, 'f', 2));
        } else {
            m_cursor.reset();
        }
        update();
    }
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

void Viewport::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape) {
        if (m_anchor) {
            m_anchor.reset();
            m_chainStart.reset();
        } else if (m_inSketch && m_tool != SketchTool::None) {
            setSketchTool(SketchTool::None);
            emit sketchToolChanged();
        } else {
            clearSelection();
        }
        update();
        return;
    }
    QWidget::keyPressEvent(event);
}

void Viewport::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    placeOverlay();
    if (m_fitPending) {
        zoomToFit();
    }
}
