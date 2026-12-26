#include "Viewport.h"

#include "Units.h"

#include <array>
#include <algorithm>
#include <cstring>
#include <thread>
#include <limits>
#include <cmath>

#include <QHBoxLayout>
#include <QKeyEvent>
#include <cstddef>

#include <QLineF>
#include <QMatrix4x4>
#include <QMatrix3x3>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QToolButton>
#include <QWheelEvent>

#include "Icons.h"
#include "Theme.h"

using ctrl3d::core::ConstraintType;
using ctrl3d::core::Point2;
using ctrl3d::core::PointKind;
using ctrl3d::core::PointRef;
using ctrl3d::core::Sketch;
using ctrl3d::core::SketchArc;
using ctrl3d::core::SketchCircle;
using ctrl3d::core::SketchConstraint;
using ctrl3d::core::SketchLine;
using ctrl3d::core::SketchPlane;

namespace {

constexpr float kPlaneSize = 60.0f;    // half side of a base plane, mm
constexpr double kSnapPixels = 9.0;    // point snap distance on screen
constexpr double kHitPixels = 6.0;     // line, circle and edge pick distance
constexpr double kPi = 3.14159265358979323846;

const QColor kSketchColor(0x15, 0x65, 0xC0);     // geometry of the sketch being edited
const QColor kSelectionColor(0x1E, 0x88, 0xE5);  // selected edges, entities and sketches
const QColor kDimensionColor(0x55, 0x55, 0x55);
const QColor kRelationColor(0x2E, 0x7D, 0x32);   // marks of sketch relations
const QColor kConfirmColor(0x2E, 0x9E, 0x44);    // the green tick
const QColor kMeasureColor(0xC2, 0x41, 0x0C);    // dimensions read off the model

double distanceToSegment(const QPointF& p, const QPointF& a, const QPointF& b) {
    const double dx = b.x() - a.x(), dy = b.y() - a.y();
    const double lengthSquared = dx * dx + dy * dy;
    double t = lengthSquared > 0.0 ? ((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / lengthSquared : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(p.x() - (a.x() + t * dx), p.y() - (a.y() + t * dy));
}

// A length in the unit of the settings: 12.5 -> "12.5", 40.0 -> "40".
QString formatValue(double value) {
    return Units::format(value);
}

// Points along an arc from angle 'start' over 'sweep' radians (signed).
std::vector<ctrl3d::core::Point2> arcPoints(const ctrl3d::core::Point2& center, double radius,
                                            double start, double sweep) {
    const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(sweep) / 0.07)));
    std::vector<ctrl3d::core::Point2> points;
    points.reserve(static_cast<std::size_t>(steps) + 1);
    for (int i = 0; i <= steps; ++i) {
        const double angle = start + sweep * i / steps;
        points.push_back({center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)});
    }
    return points;
}

// The points of a sketch arc, which runs counter-clockwise from a to b.
std::vector<ctrl3d::core::Point2> arcPoints(const ctrl3d::core::SketchArc& arc) {
    const double start = std::atan2(arc.a.y - arc.center.y, arc.a.x - arc.center.x);
    double sweep = std::atan2(arc.b.y - arc.center.y, arc.b.x - arc.center.x) - start;
    while (sweep <= 0.0) {
        sweep += 2.0 * kPi;
    }
    return arcPoints(arc.center, ctrl3d::core::radiusOf(arc), start, sweep);
}

void drawArrow(QPainter& painter, const QPointF& tip, const QPointF& from) {
    const double dx = tip.x() - from.x(), dy = tip.y() - from.y();
    const double length = std::hypot(dx, dy);
    if (length < 1.0) {
        return;
    }
    const double ux = dx / length, uy = dy / length;
    QPolygonF head;
    head << tip << QPointF(tip.x() - ux * 9 - uy * 3, tip.y() - uy * 9 + ux * 3)
         << QPointF(tip.x() - ux * 9 + uy * 3, tip.y() - uy * 9 - ux * 3);
    painter.drawPolygon(head);
}

bool sameRef(const PointRef& a, const PointRef& b) {
    if (a.kind != b.kind) {
        return false;
    }
    if (a.kind == PointKind::Fixed) {
        return a.at.x == b.at.x && a.at.y == b.at.y;
    }
    return a.kind == PointKind::Origin || a.index == b.index;
}

}  // namespace

Viewport::Viewport(QWidget* parent) : QOpenGLWidget(parent) {
    m_settle.setSingleShot(true);
    m_settle.setInterval(180);
    connect(&m_settle, &QTimer::timeout, this, [this] {
        m_fast = false;
        invalidate();
    });
    setMinimumSize(320, 240);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setStandardView(StandardView::Isometric);
    buildOverlay();
}

// ---------------------------------------------------------------------------
// View buttons: pictograms floating at the top centre of the picture.

void Viewport::buildOverlay() {
    m_overlay = new QWidget(this);
    m_overlay->setObjectName("viewOverlay");
    m_overlay->setStyleSheet(
        "#viewOverlay { background: rgba(127, 127, 127, 36); border-radius: 6px; }"
        "#viewOverlay QToolButton { padding: 3px; }");
    auto* row = new QHBoxLayout(m_overlay);
    row->setContentsMargins(4, 3, 4, 3);
    row->setSpacing(1);

    const struct {
        const char* icon;
        const char* tip;
        StandardView view;
        Qt::Key key;
    } buttons[] = {
        {"view-front", QT_TR_NOOP("Front"), StandardView::Front, Qt::Key_1},
        {"view-back", QT_TR_NOOP("Back"), StandardView::Back, Qt::Key_2},
        {"view-left", QT_TR_NOOP("Left"), StandardView::Left, Qt::Key_3},
        {"view-right", QT_TR_NOOP("Right"), StandardView::Right, Qt::Key_4},
        {"view-top", QT_TR_NOOP("Top"), StandardView::Top, Qt::Key_5},
        {"view-bottom", QT_TR_NOOP("Bottom"), StandardView::Bottom, Qt::Key_6},
        {"view-iso", QT_TR_NOOP("Isometric"), StandardView::Isometric, Qt::Key_7},
    };
    const auto addButton = [&](const char* icon, const QString& tip) {
        auto* button = new QToolButton(m_overlay);
        button->setIcon(Icons::get(QString::fromLatin1(icon)));
        button->setIconSize(QSize(22, 22));
        button->setAutoRaise(true);
        button->setFocusPolicy(Qt::NoFocus);
        button->setToolTip(tip);
        row->addWidget(button);
        m_overlayButtons.push_back({button, QString::fromLatin1(icon)});
        return button;
    };
    for (const auto& item : buttons) {
        QToolButton* button = addButton(
            item.icon, tr(item.tip) + QStringLiteral(" (Ctrl+%1)").arg(item.key - Qt::Key_0));
        button->setShortcut(QKeySequence(Qt::CTRL | item.key));
        const StandardView view = item.view;
        connect(button, &QToolButton::clicked, this, [this, view] { setStandardView(view); });
    }
    QToolButton* fit = addButton("maximize", tr("Show all (F)"));
    fit->setShortcut(QKeySequence(Qt::Key_F));
    connect(fit, &QToolButton::clicked, this, [this] { zoomToFit(); });

    m_overlay->adjustSize();

    // The green tick: accepts what is being done and clears the selection.
    m_confirm = new QToolButton(this);
    m_confirm->setObjectName("viewConfirm");
    m_confirm->setStyleSheet(
        "#viewConfirm { background: rgba(46, 158, 68, 40); border: 1px solid rgba(46, 158, 68, 150);"
        " border-radius: 6px; padding: 3px; }"
        "#viewConfirm:hover { background: rgba(46, 158, 68, 90); }");
    m_confirm->setIcon(Icons::get(QStringLiteral("check"), kConfirmColor));
    m_confirm->setIconSize(QSize(30, 30));
    m_confirm->setFocusPolicy(Qt::NoFocus);
    m_confirm->setCursor(Qt::ArrowCursor);
    m_confirm->setToolTip(tr("Confirm and show the model without a selection (Enter)"));
    m_confirm->adjustSize();
    m_confirm->hide();
    connect(m_confirm, &QToolButton::clicked, this, [this] { emit confirmRequested(); });
    placeOverlay();
}

void Viewport::placeOverlay() {
    if (m_overlay != nullptr) {
        // Hidden, it stands outside the picture: its buttons keep their shortcuts that way.
        const int y = m_viewBar == 2 ? -200 : m_viewBar == 1 ? height() - m_overlay->height() - 8 : 8;
        m_overlay->move((width() - m_overlay->width()) / 2, y);
    }
    if (m_confirm != nullptr) {
        // With the view cube in the top right corner the tick stands beside it.
        m_confirm->move(width() - m_confirm->width() - (m_cubeCorner == 3 ? 150 : 10), 8);
    }
}

void Viewport::refreshIcons() {
    for (const OverlayButton& entry : m_overlayButtons) {
        entry.button->setIcon(Icons::get(entry.icon));
    }
    if (m_confirm != nullptr) {
        m_confirm->setIcon(Icons::get(QStringLiteral("check"), kConfirmColor));
    }
    invalidate();
}

// ---------------------------------------------------------------------------
// Data

void Viewport::invalidate() {
    m_frameDirty = true;
    update();
}

void Viewport::setMesh(ctrl3d::geom::Mesh mesh, bool fit) {
    m_mesh = std::move(mesh);
    ++m_meshVersion;
    m_selectedFace = -1;
    m_moreFaces.clear();
    m_selectedCorner.reset();
    m_selectedEdges.clear();
    // What was measured belonged to the old body.
    m_measureFirst.reset();
    m_measureHover.reset();
    m_measureCurrent.reset();
    m_readings.clear();
    if (fit) {
        zoomToFit();
    }
    invalidate();
    if (m_inSketch) {
        collectModelPoints();
    }
}

void Viewport::updateMesh(ctrl3d::geom::Mesh mesh) {
    m_mesh = std::move(mesh);
    ++m_meshVersion;
    invalidate();
}

void Viewport::transformMeshRange(const MeshRange& range, const std::array<double, 12>& m) {
    const auto move = [&](float* p) {
        const double x = p[0], y = p[1], z = p[2];
        p[0] = static_cast<float>(m[0] * x + m[1] * y + m[2] * z + m[3]);
        p[1] = static_cast<float>(m[4] * x + m[5] * y + m[6] * z + m[7]);
        p[2] = static_cast<float>(m[8] * x + m[9] * y + m[10] * z + m[11]);
    };
    const std::size_t lastVertex = std::min(range.firstVertex + range.vertices, m_mesh.positions.size() / 3);
    for (std::size_t v = range.firstVertex; v < lastVertex; ++v) {
        move(&m_mesh.positions[v * 3]);
    }
    const std::size_t lastEdge = std::min(range.firstEdge + range.edges, m_mesh.edges.size());
    for (std::size_t e = range.firstEdge; e < lastEdge; ++e) {
        std::vector<float>& line = m_mesh.edges[e];
        for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
            move(&line[i]);
        }
    }
    m_movedRanges.push_back(range);
    invalidate();
}

void Viewport::beginFastView() {
    if (m_gpu || m_mesh.indices.size() / 3 < 40000) {
        return;  // small models render at full quality fast enough
    }
    m_fast = true;
    m_settle.start();
}

void Viewport::setMarkedFaces(std::vector<int> faces) {
    if (faces != m_markedFaces) {
        m_markedFaces = std::move(faces);
        invalidate();
    }
}

void Viewport::setMarkColor(const QColor& color) {
    const quint32 value = color.isValid() ? (color.rgb() | 0xFF000000u) : 0;
    if (value != m_markColor) {
        m_markColor = value;
        invalidate();
    }
}

void Viewport::setSketchBody(ctrl3d::geom::Mesh body) {
    m_sketchBody = std::move(body);
}

void Viewport::collectModelPoints() {
    using ctrl3d::core::ModelRef;
    m_modelPoints.clear();
    m_modelLines.clear();
    m_modelPointRefs.clear();
    m_modelLineEdges.clear();
    m_hoverModelLine = -1;
    const PlaneFrame& frame = m_sketchFrame;
    const auto add = [&](const Point2& p, ModelRef::Part part, int edge) {
        for (const Point2& other : m_modelPoints) {
            if (std::hypot(other.x - p.x, other.y - p.y) < 1e-6) {
                return;
            }
        }
        if (std::hypot(p.x, p.y) > 1e-6) {  // the origin is a point already
            m_modelPoints.push_back(p);
            m_modelPointRefs.push_back({part, edge});
        }
    };
    // The body the sketch was drawn on, when it is not the one on show.
    const ctrl3d::geom::Mesh& body = m_sketchBody.empty() ? m_mesh : m_sketchBody;
    for (std::size_t edgeIndex = 0; edgeIndex < body.edges.size(); ++edgeIndex) {
        const std::vector<float>& line = body.edges[edgeIndex];
        const int edge = static_cast<int>(edgeIndex);
        if (line.size() < 6 || m_modelPoints.size() > 2000) {
            continue;
        }
        const std::size_t count = line.size() / 3;
        const auto at = [&](std::size_t k) {
            return QVector3D(line[k * 3], line[k * 3 + 1], line[k * 3 + 2]);
        };
        const auto inPlane = [&](const QVector3D& p) {
            return std::abs(QVector3D::dotProduct(p, frame.normal) - frame.offset) < 1e-3f;
        };
        const auto toSketch = [&](const QVector3D& p) {
            return Point2{QVector3D::dotProduct(p - frame.origin(), frame.x),
                          QVector3D::dotProduct(p - frame.origin(), frame.y)};
        };
        const QVector3D first = at(0), last = at(count - 1);
        // A straight edge, wherever it lies: what the sketch sees of it is
        // its fall on the plane. Edges that run square to the plane fall to
        // a point and are left out.
        bool straight = true;
        const QVector3D along = last - first;
        for (std::size_t k = 1; k + 1 < count && straight; ++k) {
            straight = QVector3D::crossProduct(at(k) - first, along).length() <=
                       1e-4f * std::max(along.lengthSquared(), 1e-6f);
        }
        if (straight && m_modelLines.size() < 2000) {
            const SketchLine fallen{toSketch(first), toSketch(last)};
            const double size = std::hypot(fallen.b.x - fallen.a.x, fallen.b.y - fallen.a.y);
            bool known = size < 1e-4;
            const auto same = [](const Point2& p, const Point2& q) {
                return std::hypot(p.x - q.x, p.y - q.y) < 1e-5;
            };
            for (const SketchLine& other : m_modelLines) {
                known = known || (same(other.a, fallen.a) && same(other.b, fallen.b)) ||
                        (same(other.a, fallen.b) && same(other.b, fallen.a));
            }
            if (!known) {
                m_modelLines.push_back(fallen);
                m_modelLineEdges.push_back(edge);
            }
        }
        if (inPlane(first)) {
            add(toSketch(first), ModelRef::Part::Start, edge);
        }
        if (inPlane(last)) {
            add(toSketch(last), ModelRef::Part::End, edge);
        }
        // A closed round edge in the plane: its centre.
        if (count >= 8 && (first - last).length() < 1e-4f) {
            bool flat = true;
            QVector3D sum;
            for (std::size_t k = 0; k + 1 < count; ++k) {
                flat = flat && inPlane(at(k));
                sum += at(k);
            }
            if (flat) {
                add(toSketch(sum / static_cast<float>(count - 1)), ModelRef::Part::Centre, edge);
            }
        }
    }
}

void Viewport::setBasePlanesVisible(bool visible) {
    if (m_planesVisible != visible) {
        m_planesVisible = visible;
        update();
    }
}

void Viewport::setConfirmVisible(bool visible) {
    if (m_confirm != nullptr && m_confirm->isVisible() != visible) {
        m_confirm->setVisible(visible);
        if (visible) {
            m_confirm->raise();
        }
    }
}

void Viewport::setReferencePlanes(std::vector<ctrl3d::core::SketchFrame> planes) {
    m_referencePlanes = std::move(planes);
    update();
}

void Viewport::setSketches(std::vector<Sketch> sketches, int activeIndex,
                           std::vector<int> highlighted) {
    m_sketches = std::move(sketches);
    m_activeSketch = activeIndex;
    m_highlighted = std::move(highlighted);
    m_drag = {};
    const Sketch* sketch = activeSketch();
    // Drop a selection that no longer exists (after undo or delete).
    const auto validate = [&](Entity& entity) {
        int count = 0;
        if (sketch != nullptr) {
            switch (entity.kind) {
                case Entity::Kind::Line:      count = static_cast<int>(sketch->lines.size()); break;
                case Entity::Kind::Circle:    count = static_cast<int>(sketch->circles.size()); break;
                case Entity::Kind::Arc:       count = static_cast<int>(sketch->arcs.size()); break;
                case Entity::Kind::Dimension: count = static_cast<int>(sketch->constraints.size()); break;
                case Entity::Kind::None:      break;
            }
        }
        if (entity.index >= count) {
            entity = {};
        }
    };
    validate(m_entity);
    validate(m_entity2);
    m_sketchState = sketch != nullptr ? ctrl3d::core::analyze(*sketch) : ctrl3d::core::SketchState{};
    update();
}

void Viewport::setViewState(const ViewState& state) {
    m_rotation = state.rotation;
    m_pan = state.pan;
    m_scale = state.scale;
    invalidate();
}

void Viewport::setOptions(bool smoothing, bool gridSnap) {
    m_factor = smoothing ? 2 : 1;
    m_gridSnap = gridSnap;
    invalidate();
}

void Viewport::setNavigation(const Settings& settings) {
    m_rotateBinding = settings.rotate;
    m_panBinding = settings.pan;
    m_zoomBinding = settings.zoom;
    m_rotateSpeed = static_cast<float>(settings.rotateSpeed);
    m_wheelFactor = 1.0f + static_cast<float>(settings.wheelStep) / 100.0f;
    m_invertWheel = settings.invertWheel;
    m_zoomToCursor = settings.zoomToCursor;
}

// What dragging with these buttons and keys does to the view. The binding
// must match exactly: Ctrl + middle is not also plain middle.
Viewport::Drag3D Viewport::navigationFor(Qt::MouseButtons buttons,
                                         Qt::KeyboardModifiers modifiers) const {
    const Qt::KeyboardModifiers held =
        modifiers & (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier);
    const auto matches = [&](const MouseBinding& binding) {
        return buttons.testFlag(binding.button) && held == Qt::KeyboardModifiers(binding.modifier);
    };
    if (matches(m_rotateBinding)) {
        return Drag3D::Rotate;
    }
    if (matches(m_panBinding)) {
        return Drag3D::Pan;
    }
    if (matches(m_zoomBinding)) {
        return Drag3D::Zoom;
    }
    // Holding the right button alone slides the picture across the screen,
    // unless the settings gave that button another job.
    if (buttons == Qt::RightButton && held == Qt::NoModifier) {
        return Drag3D::Pan;
    }
    return Drag3D::None;
}

const Sketch* Viewport::activeSketch() const {
    if (m_activeSketch < 0 || m_activeSketch >= static_cast<int>(m_sketches.size())) {
        return nullptr;
    }
    return &m_sketches[static_cast<std::size_t>(m_activeSketch)];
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
    invalidate();
}

void Viewport::zoomToFit() {
    if (width() <= 0 || height() <= 0) {
        m_fitPending = true;
        return;
    }
    m_fitPending = false;

    // The box of everything on show, as the camera sees it, is centred and
    // fills the view. While a sketch with something in it is edited, the
    // other sketches do not count.
    float low[2] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    float high[2] = {std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
    bool anything = false;
    const auto grow = [&](const QVector3D& world, float extra) {
        const QVector3D v = m_rotation.rotatedVector(world);
        low[0] = std::min(low[0], v.x() - extra);
        high[0] = std::max(high[0], v.x() + extra);
        low[1] = std::min(low[1], v.y() - extra);
        high[1] = std::max(high[1], v.y() + extra);
        anything = true;
    };
    const Sketch* edited = m_inSketch ? activeSketch() : nullptr;
    const bool sketchOnly = edited != nullptr && !edited->empty();
    // A sketch drawn on a body is shown with the body, so that it is plain
    // where on it the sketch lies.
    if (!sketchOnly || !m_mesh.empty()) {
        for (std::size_t i = 0; i + 2 < m_mesh.positions.size(); i += 3) {
            grow({m_mesh.positions[i], m_mesh.positions[i + 1], m_mesh.positions[i + 2]}, 0.0f);
        }
    }
    for (const Sketch& sketch : m_sketches) {
        if (sketchOnly && &sketch != edited) {
            continue;
        }
        const PlaneFrame frame = frameOf(sketch);
        const auto point = [&](const Point2& p, double extra) {
            grow(frame.origin() + frame.x * static_cast<float>(p.x) + frame.y * static_cast<float>(p.y),
                 static_cast<float>(extra));
        };
        for (const SketchLine& line : sketch.lines) {
            point(line.a, 0.0);
            point(line.b, 0.0);
        }
        for (const SketchCircle& circle : sketch.circles) {
            point(circle.center, circle.radius);
        }
        for (const SketchArc& arc : sketch.arcs) {
            point(arc.center, ctrl3d::core::radiusOf(arc));
        }
        if (sketchOnly) {
            for (const SketchConstraint& constraint : sketch.constraints) {
                if (constraint.isDimension()) {
                    point(constraint.label, 0.0);
                }
            }
        }
    }
    if (!anything || (high[0] - low[0] < 1e-4f && high[1] - low[1] < 1e-4f)) {
        // Nothing yet, or a single point: the base planes.
        const float radius = kPlaneSize * 1.5f;
        m_scale = 0.40f * static_cast<float>(std::min(width(), height())) / radius;
        m_pan = QPointF(0, 0);
        invalidate();
        return;
    }
    // A margin all round, and room for the buttons at the top.
    const float roomX = static_cast<float>(width()) * 0.84f;
    const float roomY = std::max(static_cast<float>(height()) * 0.84f - 40.0f, 40.0f);
    const float sizeX = std::max(high[0] - low[0], 1e-4f);
    const float sizeY = std::max(high[1] - low[1], 1e-4f);
    m_scale = std::min(roomX / sizeX, roomY / sizeY);
    m_pan = QPointF(-0.5 * (low[0] + high[0]) * m_scale, 0.5 * (low[1] + high[1]) * m_scale + 14.0);
    invalidate();
}

// ---------------------------------------------------------------------------
// Sketch mode

Viewport::PlaneFrame Viewport::frameOf(const Sketch& sketch) {
    const ctrl3d::core::SketchFrame source = ctrl3d::core::frameOf(sketch);
    const auto vector = [](const std::array<double, 3>& v) {
        return QVector3D(static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]));
    };
    PlaneFrame frame;
    frame.x = vector(source.x);
    frame.y = vector(source.y);
    frame.normal = vector(source.normal);
    frame.base = vector(source.origin);
    frame.offset = QVector3D::dotProduct(frame.base, frame.normal);
    return frame;
}

void Viewport::beginSketch(const Sketch& planeInfo) {
    m_inSketch = true;
    m_sketchFrame = frameOf(planeInfo);
    collectModelPoints();
    m_anchor.reset();
    m_arcStart.reset();
    m_chainStart.reset();
    m_cursor.reset();
    m_dimensionFirst.reset();
    m_dimensionPaired = false;
    m_pendingDimension.reset();
    m_entity = {};
    m_entity2 = {};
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
    if (planeInfo.frame) {
        // An inclined plane: its x to the right, its y up, its normal to the viewer.
        const PlaneFrame& f = m_sketchFrame;
        const float rows[9] = {f.x.x(), f.x.y(), f.x.z(), f.y.x(), f.y.y(), f.y.z(),
                               f.normal.x(), f.normal.y(), f.normal.z()};
        m_rotation = QQuaternion::fromRotationMatrix(QMatrix3x3(rows));
        invalidate();
    }
    setFocus();
}

void Viewport::endSketch() {
    m_inSketch = false;
    m_sketchBody = {};
    m_tool = SketchTool::None;
    m_anchor.reset();
    m_arcStart.reset();
    m_chainStart.reset();
    m_cursor.reset();
    m_dimensionFirst.reset();
    m_dimensionPaired = false;
    m_pendingDimension.reset();
    m_entity = {};
    m_entity2 = {};
    setCursor(Qt::ArrowCursor);
    update();
}

void Viewport::setSketchTool(SketchTool tool) {
    m_tool = tool;
    m_anchor.reset();
    m_arcStart.reset();
    m_chainStart.reset();
    m_dimensionFirst.reset();
    m_dimensionPaired = false;
    m_pendingDimension.reset();
    m_inference = 0;
    m_guideAbove.reset();
    m_guideBeside.reset();
    setCursor(m_inSketch && tool != SketchTool::None ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

void Viewport::clearEntity() {
    m_drag = {};
    if (m_entity.kind != Entity::Kind::None || m_entity2.kind != Entity::Kind::None) {
        m_entity = {};
    m_entity2 = {};
        m_entity2 = {};
        emit entitySelected();
        update();
    }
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

Point2 Viewport::snap(const Point2& p, const QPointF& pos) {
    m_inference = 0;
    m_snappedToPoint = false;
    m_guideAbove.reset();
    m_guideBeside.reset();

    // 1. Existing points of the sketch being edited, and the origin.
    std::vector<Point2> targets = {{0.0, 0.0}};
    if (const Sketch* sketch = activeSketch()) {
        for (const SketchLine& line : sketch->lines) {
            targets.push_back(line.a);
            targets.push_back(line.b);
        }
        for (const SketchCircle& circle : sketch->circles) {
            targets.push_back(circle.center);
        }
        for (const SketchArc& arc : sketch->arcs) {
            targets.push_back(arc.center);
            targets.push_back(arc.a);
            targets.push_back(arc.b);
        }
    }
    if (m_chainStart) {
        targets.push_back(*m_chainStart);
    }
    targets.insert(targets.end(), m_modelPoints.begin(), m_modelPoints.end());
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
        m_snappedToPoint = true;
        return *found;
    }

    Point2 result = p;

    // 2. Optional grid with a step of at least a few pixels: 1, 5, 10, 50 mm...
    if (m_gridSnap) {
        double step = 1.0;
        for (const double candidate : {1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0}) {
            step = candidate;
            if (candidate * m_scale >= 6.0) {
                break;
            }
        }
        result = {std::round(p.x / step) * step, std::round(p.y / step) * step};
    }

    // 3. A line that is almost horizontal or vertical becomes exactly so.
    if (m_tool == SketchTool::Line && m_anchor) {
        const double dx = result.x - m_anchor->x, dy = result.y - m_anchor->y;
        const double limit = std::tan(3.0 * kPi / 180.0);
        if (std::abs(dx) > 1e-9 && std::abs(dy) <= std::abs(dx) * limit) {
            result.y = m_anchor->y;
            m_inference = 1;
        } else if (std::abs(dy) > 1e-9 && std::abs(dx) <= std::abs(dy) * limit) {
            result.x = m_anchor->x;
            m_inference = 2;
        }
    }

    // 4. Level with an existing point: straight above or below it, or
    // straight beside it. The cursor takes that coordinate and a faint line
    // shows which point it lines up with. The nearest such point wins.
    const bool drawing = m_tool != SketchTool::None && m_tool != SketchTool::Dimension &&
                         m_tool != SketchTool::Trim;
    if (drawing && m_scale > 0.0f) {
        const double reach = 6.0 / m_scale;        // how close counts as level, mm
        const double apart = kSnapPixels / m_scale;  // nearer than this is the point itself
        double bestAbove = std::numeric_limits<double>::max();
        double bestBeside = std::numeric_limits<double>::max();
        for (const Point2& target : targets) {
            const double dx = std::abs(target.x - result.x), dy = std::abs(target.y - result.y);
            if (dx <= reach && dy > apart && dy < bestAbove) {
                bestAbove = dy;
                m_guideAbove = target;
            }
            if (dy <= reach && dx > apart && dx < bestBeside) {
                bestBeside = dx;
                m_guideBeside = target;
            }
        }
        // A line already held level or upright keeps that; the other
        // coordinate may still line up with something.
        if (m_guideAbove && m_inference != 2) {
            result.x = m_guideAbove->x;
        }
        if (m_guideBeside && m_inference != 1) {
            result.y = m_guideBeside->y;
        }
    }
    return result;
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
    const auto relation = [](ConstraintType type, int line) {
        SketchConstraint constraint;
        constraint.type = type;
        constraint.entity = line;
        return constraint;
    };

    switch (m_tool) {
        case SketchTool::Line:
            if (!m_anchor) {
                m_anchor = p;
                m_chainStart = p;
            } else if (!same(*m_anchor, p)) {
                Sketch fragment;
                fragment.lines.push_back(SketchLine{*m_anchor, p});
                if (m_inference == 1) {
                    fragment.constraints.push_back(relation(ConstraintType::Horizontal, 0));
                } else if (m_inference == 2) {
                    fragment.constraints.push_back(relation(ConstraintType::Vertical, 0));
                }
                const bool closes = m_chainStart && same(*m_chainStart, p);
                if (closes) {
                    m_anchor.reset();  // the chain closed into a profile
                    m_chainStart.reset();
                } else {
                    m_anchor = p;
                }
                emit fragmentDrawn(fragment);
            }
            break;
        case SketchTool::Rectangle:
            if (!m_anchor) {
                m_anchor = p;
            } else if (std::abs(p.x - m_anchor->x) > 1e-9 && std::abs(p.y - m_anchor->y) > 1e-9) {
                const Point2 a = *m_anchor;
                Sketch fragment;
                fragment.lines.push_back(SketchLine{{a.x, a.y}, {p.x, a.y}});
                fragment.lines.push_back(SketchLine{{p.x, a.y}, {p.x, p.y}});
                fragment.lines.push_back(SketchLine{{p.x, p.y}, {a.x, p.y}});
                fragment.lines.push_back(SketchLine{{a.x, p.y}, {a.x, a.y}});
                fragment.constraints.push_back(relation(ConstraintType::Horizontal, 0));
                fragment.constraints.push_back(relation(ConstraintType::Vertical, 1));
                fragment.constraints.push_back(relation(ConstraintType::Horizontal, 2));
                fragment.constraints.push_back(relation(ConstraintType::Vertical, 3));
                m_anchor.reset();
                emit fragmentDrawn(fragment);
            }
            break;
        case SketchTool::Circle:
            if (!m_anchor) {
                m_anchor = p;
            } else {
                const double radius = std::hypot(p.x - m_anchor->x, p.y - m_anchor->y);
                if (radius > 1e-9) {
                    Sketch fragment;
                    fragment.circles.push_back(SketchCircle{*m_anchor, radius});
                    m_anchor.reset();
                    emit fragmentDrawn(fragment);
                }
            }
            break;
        case SketchTool::Arc:
            if (!m_anchor) {
                m_anchor = p;  // the centre
                m_arcStart.reset();
            } else if (!m_arcStart) {
                if (!same(*m_anchor, p)) {
                    m_arcStart = p;
                    m_arcSweep = 0.0;
                    m_arcLastAngle = std::atan2(p.y - m_anchor->y, p.x - m_anchor->x);
                }
            } else {
                const Point2 center = *m_anchor;
                const double radius =
                    std::hypot(m_arcStart->x - center.x, m_arcStart->y - center.y);
                const double startAngle =
                    std::atan2(m_arcStart->y - center.y, m_arcStart->x - center.x);
                const double endAngle = startAngle + m_arcSweep;
                if (std::abs(m_arcSweep) > 0.02 && radius > 1e-9) {
                    const Point2 end{center.x + radius * std::cos(endAngle),
                                     center.y + radius * std::sin(endAngle)};
                    Sketch fragment;
                    // Stored arcs run counter-clockwise from a to b.
                    fragment.arcs.push_back(m_arcSweep > 0.0 ? SketchArc{center, *m_arcStart, end}
                                                             : SketchArc{center, end, *m_arcStart});
                    m_anchor.reset();
                    m_arcStart.reset();
                    emit fragmentDrawn(fragment);
                }
            }
            break;
        case SketchTool::Slot:
            // The two centres, then a point that gives the half width.
            if (!m_anchor) {
                m_anchor = p;
                m_arcStart.reset();
            } else if (!m_arcStart) {
                if (!same(*m_anchor, p)) {
                    m_arcStart = p;
                }
            } else {
                const double ux = m_arcStart->x - m_anchor->x, uy = m_arcStart->y - m_anchor->y;
                const double radius =
                    std::abs((p.x - m_anchor->x) * -uy + (p.y - m_anchor->y) * ux) / std::hypot(ux, uy);
                const Sketch fragment = ctrl3d::core::makeSlot(*m_anchor, *m_arcStart, radius);
                if (!fragment.empty()) {
                    m_anchor.reset();
                    m_arcStart.reset();
                    emit fragmentDrawn(fragment);
                }
            }
            break;
        case SketchTool::Dimension:
        case SketchTool::Trim:
        case SketchTool::None:
            break;
    }
    update();
}

// Trim: the piece of the line, arc or circle under the cursor goes, up to
// where other geometry crosses it.
void Viewport::trimClick(const QPointF& pos) {
    const Sketch* sketch = activeSketch();
    const auto raw = screenToSketch(pos);
    if (sketch == nullptr || !raw) {
        return;
    }
    Sketch result = *sketch;
    bool trimmed = false;
    if (const int line = lineAt(*sketch, m_sketchFrame, pos); line >= 0) {
        trimmed = ctrl3d::core::trimLine(result, line, *raw);
    } else if (const int arc = arcAt(*sketch, m_sketchFrame, pos); arc >= 0) {
        trimmed = ctrl3d::core::trimArc(result, arc, *raw);
    } else if (const int circle = circleAt(*sketch, m_sketchFrame, pos); circle >= 0) {
        trimmed = ctrl3d::core::trimCircle(result, circle, *raw);
    }
    if (trimmed) {
        m_entity = {};
        m_entity2 = {};
        emit sketchEdited(result);
    }
}

// ---------------------------------------------------------------------------
// Hit testing inside a sketch

std::optional<PointRef> Viewport::pointAt(const QPointF& pos) const {
    const Sketch* sketch = activeSketch();
    if (sketch == nullptr) {
        return std::nullopt;
    }
    std::optional<PointRef> found;
    double best = kSnapPixels;
    const auto consider = [&](PointKind kind, int index) {
        PointRef ref;
        ref.kind = kind;
        ref.index = index;
        const QPointF screen = projectSketch(m_sketchFrame, ctrl3d::core::pointOf(*sketch, ref));
        const double distance = std::hypot(screen.x() - pos.x(), screen.y() - pos.y());
        if (distance < best) {
            best = distance;
            found = ref;
        }
    };
    consider(PointKind::Origin, -1);
    for (int i = 0; i < static_cast<int>(sketch->lines.size()); ++i) {
        consider(PointKind::LineStart, i);
        consider(PointKind::LineEnd, i);
    }
    for (int i = 0; i < static_cast<int>(sketch->circles.size()); ++i) {
        consider(PointKind::CircleCenter, i);
    }
    for (int i = 0; i < static_cast<int>(sketch->arcs.size()); ++i) {
        consider(PointKind::ArcStart, i);
        consider(PointKind::ArcEnd, i);
        consider(PointKind::ArcCenter, i);
    }
    if (found) {
        return found;  // the sketch's own points win
    }
    for (std::size_t i = 0; i < m_modelPoints.size(); ++i) {
        const Point2& p = m_modelPoints[i];
        const QPointF screen = projectSketch(m_sketchFrame, p);
        const double distance = std::hypot(screen.x() - pos.x(), screen.y() - pos.y());
        if (distance < best) {
            best = distance;
            PointRef ref;
            ref.kind = PointKind::Fixed;
            ref.at = p;
            if (i < m_modelPointRefs.size()) {
                ref.model = m_modelPointRefs[i];  // so the point follows the body
            }
            found = ref;
        }
    }
    return found;
}

int Viewport::lineAt(const Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const {
    int found = -1;
    double best = kHitPixels;
    for (int i = 0; i < static_cast<int>(sketch.lines.size()); ++i) {
        const SketchLine& line = sketch.lines[static_cast<std::size_t>(i)];
        const double distance =
            distanceToSegment(pos, projectSketch(frame, line.a), projectSketch(frame, line.b));
        if (distance < best) {
            best = distance;
            found = i;
        }
    }
    return found;
}

int Viewport::circleAt(const Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const {
    int found = -1;
    double best = kHitPixels;
    for (int i = 0; i < static_cast<int>(sketch.circles.size()); ++i) {
        const SketchCircle& circle = sketch.circles[static_cast<std::size_t>(i)];
        // Walk the circle as a polygon so that it works in any view direction.
        QPointF previous = projectSketch(frame, {circle.center.x + circle.radius, circle.center.y});
        for (int step = 1; step <= 48; ++step) {
            const double angle = step * 2.0 * kPi / 48.0;
            const QPointF next =
                projectSketch(frame, {circle.center.x + circle.radius * std::cos(angle),
                                      circle.center.y + circle.radius * std::sin(angle)});
            const double distance = distanceToSegment(pos, previous, next);
            if (distance < best) {
                best = distance;
                found = i;
            }
            previous = next;
        }
    }
    return found;
}

int Viewport::arcAt(const Sketch& sketch, const PlaneFrame& frame, const QPointF& pos) const {
    int found = -1;
    double best = kHitPixels;
    for (int i = 0; i < static_cast<int>(sketch.arcs.size()); ++i) {
        const std::vector<Point2> points = arcPoints(sketch.arcs[static_cast<std::size_t>(i)]);
        for (std::size_t k = 1; k < points.size(); ++k) {
            const double distance = distanceToSegment(pos, projectSketch(frame, points[k - 1]),
                                                      projectSketch(frame, points[k]));
            if (distance < best) {
                best = distance;
                found = i;
            }
        }
    }
    return found;
}

int Viewport::dimensionAt(const QPointF& pos) const {
    for (std::size_t i = 0; i < m_dimensionRects.size(); ++i) {
        if (m_dimensionRects[i].isValid() && m_dimensionRects[i].adjusted(-3, -3, 3, 3).contains(pos)) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void Viewport::selectEntityAt(const QPointF& pos, bool add) {
    const Sketch* sketch = activeSketch();
    Entity entity;
    if (sketch != nullptr) {
        const int dimension = dimensionAt(pos);
        const int circle = circleAt(*sketch, m_sketchFrame, pos);
        const int line = lineAt(*sketch, m_sketchFrame, pos);
        const int arc = arcAt(*sketch, m_sketchFrame, pos);
        if (dimension >= 0) {
            entity.kind = Entity::Kind::Dimension;
            entity.index = dimension;
        } else if (arc >= 0) {
            entity.kind = Entity::Kind::Arc;
            entity.index = arc;
        } else if (circle >= 0) {
            entity.kind = Entity::Kind::Circle;
            entity.index = circle;
        } else if (line >= 0) {
            entity.kind = Entity::Kind::Line;
            entity.index = line;
        }
    }
    const bool same = entity.kind == m_entity.kind && entity.index == m_entity.index;
    if (add && m_entity.kind != Entity::Kind::None && entity.kind != Entity::Kind::None) {
        if (!same) {
            m_entity2 = entity;
        }
    } else {
        m_entity = entity;
        m_entity2 = {};
    }
    emit entitySelected();
    update();
}

// ---------------------------------------------------------------------------
// Dragging geometry

void Viewport::beginDrag(const QPointF& pos) {
    m_drag = {};
    const Sketch* sketch = activeSketch();
    const auto raw = screenToSketch(pos);
    if (sketch == nullptr || !raw) {
        return;
    }
    const auto point = pointAt(pos);
    if (const int label = dimensionAt(pos); label >= 0) {
        // The text of a dimension goes where it is dragged; nothing else moves.
        m_drag.kind = Drag::Kind::Label;
        m_drag.index = label;
    } else if (point && point->kind != PointKind::Origin && point->kind != PointKind::Fixed) {
        m_drag.kind = Drag::Kind::Point;
        m_drag.point = *point;
    } else if (!point && m_entity.kind == Entity::Kind::Line) {
        m_drag.kind = Drag::Kind::Line;
        m_drag.index = m_entity.index;
    } else if (!point && m_entity.kind == Entity::Kind::Circle) {
        m_drag.kind = Drag::Kind::Circle;
        m_drag.index = m_entity.index;
    } else {
        return;
    }
    m_drag.start = *sketch;
    m_drag.from = *raw;
    m_drag.pressed = pos;
}

void Viewport::continueDrag(const QPointF& pos) {
    if (m_drag.kind == Drag::Kind::None || m_activeSketch < 0 ||
        m_activeSketch >= static_cast<int>(m_sketches.size())) {
        return;
    }
    if (!m_drag.moved &&
        std::hypot(pos.x() - m_drag.pressed.x(), pos.y() - m_drag.pressed.y()) < 4.0) {
        return;  // a click, not a drag
    }
    const auto raw = screenToSketch(pos);
    if (!raw) {
        return;
    }
    // Always start from the sketch as it was, so the result depends only on
    // where the cursor is now.
    Sketch work = m_drag.start;
    bool moved = false;
    switch (m_drag.kind) {
        case Drag::Kind::Point:
            moved = ctrl3d::core::dragPoint(work, m_drag.point, *raw);
            break;
        case Drag::Kind::Line:
            moved = ctrl3d::core::dragLine(work, m_drag.index,
                                           {raw->x - m_drag.from.x, raw->y - m_drag.from.y});
            break;
        case Drag::Kind::Label:
            if (m_drag.index < static_cast<int>(work.constraints.size())) {
                SketchConstraint& dimension = work.constraints[static_cast<std::size_t>(m_drag.index)];
                dimension.label = *raw;
                if (dimension.type == ConstraintType::Angle || dimension.type == ConstraintType::EdgeAngle) {
                    // The text stays in the angle it was put in: across the
                    // lines it would name another angle with the same value.
                    SketchLine first, second;
                    if (ctrl3d::core::angleLines(work, dimension, first, second) &&
                        ctrl3d::core::angleSector(first, second, *raw) != dimension.sector) {
                        dimension.label = m_sketches[static_cast<std::size_t>(m_activeSketch)]
                                              .constraints[static_cast<std::size_t>(m_drag.index)].label;
                    }
                }
                moved = true;
            }
            break;
        case Drag::Kind::Circle:
            if (m_drag.index < static_cast<int>(work.circles.size())) {
                const Point2 center = work.circles[static_cast<std::size_t>(m_drag.index)].center;
                moved = ctrl3d::core::dragCircle(
                    work, m_drag.index, std::hypot(raw->x - center.x, raw->y - center.y));
            }
            break;
        case Drag::Kind::None:
            break;
    }
    if (moved) {
        m_sketches[static_cast<std::size_t>(m_activeSketch)] = std::move(work);
        m_drag.moved = true;
    }
}

// ---------------------------------------------------------------------------
// Dimensioning

int Viewport::modelLineAt(const QPointF& pos) const {
    int found = -1;
    double best = kHitPixels;
    for (std::size_t i = 0; i < m_modelLines.size(); ++i) {
        const double distance = distanceToSegment(pos, projectSketch(m_sketchFrame, m_modelLines[i].a),
                                                  projectSketch(m_sketchFrame, m_modelLines[i].b));
        if (distance < best) {
            best = distance;
            found = static_cast<int>(i);
        }
    }
    return found;
}

std::optional<Viewport::DimensionPick> Viewport::dimensionPickAt(const QPointF& pos) const {
    const Sketch* sketch = activeSketch();
    if (sketch == nullptr) {
        return std::nullopt;
    }
    DimensionPick pick;
    if (const auto point = pointAt(pos)) {
        pick.kind = DimensionPick::Kind::Point;
        pick.point = *point;
        return pick;
    }
    if (const int arc = arcAt(*sketch, m_sketchFrame, pos); arc >= 0) {
        pick.kind = DimensionPick::Kind::Arc;
        pick.index = arc;
        return pick;
    }
    if (const int circle = circleAt(*sketch, m_sketchFrame, pos); circle >= 0) {
        pick.kind = DimensionPick::Kind::Circle;
        pick.index = circle;
        return pick;
    }
    if (const int line = lineAt(*sketch, m_sketchFrame, pos); line >= 0) {
        pick.kind = DimensionPick::Kind::Line;
        pick.index = line;
        return pick;
    }
    // Nothing of the sketch: an edge of the model under it.
    if (const int edge = modelLineAt(pos); edge >= 0) {
        pick.kind = DimensionPick::Kind::Edge;
        pick.edge = m_modelLines[static_cast<std::size_t>(edge)];
        if (static_cast<std::size_t>(edge) < m_modelLineEdges.size()) {
            pick.modelEdge = m_modelLineEdges[static_cast<std::size_t>(edge)];
        }
        return pick;
    }
    return std::nullopt;
}

std::optional<SketchConstraint> Viewport::dimensionOf(const DimensionPick& pick) {
    SketchConstraint dimension;
    dimension.entity = pick.index;
    switch (pick.kind) {
        case DimensionPick::Kind::Line:   dimension.type = ConstraintType::Length; break;
        case DimensionPick::Kind::Circle: dimension.type = ConstraintType::Diameter; break;
        case DimensionPick::Kind::Arc:    dimension.type = ConstraintType::Radius; break;
        case DimensionPick::Kind::Point:  return std::nullopt;  // a point needs a partner
        case DimensionPick::Kind::Edge:   return std::nullopt;  // so does an edge of the model
    }
    return dimension;
}

std::optional<SketchConstraint> Viewport::dimensionBetween(const Sketch& sketch,
                                                           const DimensionPick& first,
                                                           const DimensionPick& second) {
    using Kind = DimensionPick::Kind;
    // The point a pick stands for: itself, or the centre of a circle or arc.
    const auto pointOf = [](const DimensionPick& pick) {
        PointRef ref = pick.point;
        if (pick.kind == Kind::Circle) {
            ref = {PointKind::CircleCenter, pick.index, {}};
        } else if (pick.kind == Kind::Arc) {
            ref = {PointKind::ArcCenter, pick.index, {}};
        }
        return ref;
    };
    SketchConstraint dimension;
    if (first.kind == Kind::Edge || second.kind == Kind::Edge) {
        // From an edge of the model, which stays where it is: the sketch
        // thing is what the dimension moves.
        const DimensionPick& edge = first.kind == Kind::Edge ? first : second;
        const DimensionPick& other = first.kind == Kind::Edge ? second : first;
        if (other.kind == Kind::Edge) {
            return std::nullopt;  // nothing of the sketch to dimension
        }
        dimension.b = {PointKind::Fixed, -1, edge.edge.a, {}};
        if (edge.modelEdge >= 0) {
            dimension.b.model = {ctrl3d::core::ModelRef::Part::Edge, edge.modelEdge};
        }
        dimension.axis = {edge.edge.b.x - edge.edge.a.x, edge.edge.b.y - edge.edge.a.y};
        if (other.kind == Kind::Line) {
            const int count = static_cast<int>(sketch.lines.size());
            if (other.index < 0 || other.index >= count) {
                return std::nullopt;
            }
            if (ctrl3d::core::lineIntersection(sketch.lines[static_cast<std::size_t>(other.index)],
                                               edge.edge)) {
                dimension.type = ConstraintType::EdgeAngle;
                dimension.entity = other.index;
            } else {
                dimension.type = ConstraintType::EdgeDistance;
                dimension.a = {PointKind::LineStart, other.index, {}};
            }
        } else {
            dimension.type = ConstraintType::EdgeDistance;
            dimension.a = pointOf(other);
            if (dimension.a.kind == PointKind::Fixed || dimension.a.kind == PointKind::Origin) {
                return std::nullopt;  // neither of them could move
            }
        }
    } else if (first.kind == Kind::Line && second.kind == Kind::Line) {
        if (first.index == second.index) {
            return std::nullopt;
        }
        dimension.entity = first.index;
        if (ctrl3d::core::lineIntersection(sketch, first.index, second.index)) {
            dimension.type = ConstraintType::Angle;
            dimension.entity2 = second.index;
        } else {
            // Parallel lines: how far apart they are.
            dimension.type = ConstraintType::LineDistance;
            dimension.a = {PointKind::LineStart, second.index, {}};
        }
    } else if (first.kind == Kind::Line || second.kind == Kind::Line) {
        const DimensionPick& line = first.kind == Kind::Line ? first : second;
        const DimensionPick& other = first.kind == Kind::Line ? second : first;
        dimension.type = ConstraintType::LineDistance;
        dimension.entity = line.index;
        dimension.a = pointOf(other);
    } else {
        dimension.type = ConstraintType::Distance;  // settled by where the text goes
        dimension.a = pointOf(first);
        dimension.b = pointOf(second);
        if (sameRef(dimension.a, dimension.b)) {
            return std::nullopt;
        }
    }
    if (ctrl3d::core::measure(sketch, dimension) <= 1e-9) {
        return std::nullopt;  // a point on the line it is measured from, and the like
    }
    return dimension;
}

void Viewport::settleDimension(const Sketch& sketch, SketchConstraint& dimension, const Point2& label) {
    dimension.label = label;
    if (dimension.type == ConstraintType::Angle || dimension.type == ConstraintType::EdgeAngle) {
        SketchLine first, second;
        if (ctrl3d::core::angleLines(sketch, dimension, first, second)) {
            dimension.sector = ctrl3d::core::angleSector(first, second, label);
        }
        return;
    }
    if (dimension.type == ConstraintType::Length && dimension.entity >= 0 &&
        dimension.entity < static_cast<int>(sketch.lines.size())) {
        // A slanted line: text beside it gives its length; text above or
        // below its span gives how far it reaches across, text level with it
        // and to one side how far it reaches up.
        const SketchLine& line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
        const double dx = std::abs(line.b.x - line.a.x), dy = std::abs(line.b.y - line.a.y);
        const bool betweenX = label.x >= std::min(line.a.x, line.b.x) && label.x <= std::max(line.a.x, line.b.x);
        const bool betweenY = label.y >= std::min(line.a.y, line.b.y) && label.y <= std::max(line.a.y, line.b.y);
        const bool slanted = dx > 1e-9 && dy > 1e-9;
        if (slanted && betweenX != betweenY) {
            dimension.type = betweenX ? ConstraintType::DistanceX : ConstraintType::DistanceY;
            dimension.a = {PointKind::LineStart, dimension.entity, {}};
            dimension.b = {PointKind::LineEnd, dimension.entity, {}};
            dimension.entity = -1;
        }
        return;
    }
    if (dimension.type != ConstraintType::DistanceX && dimension.type != ConstraintType::DistanceY &&
        dimension.type != ConstraintType::Distance) {
        return;
    }
    // Text above or below the two points measures across, text beside them
    // measures up and down, text between them measures straight from one to
    // the other.
    const Point2 a = ctrl3d::core::pointOf(sketch, dimension.a);
    const Point2 b = ctrl3d::core::pointOf(sketch, dimension.b);
    const double dx = std::abs(b.x - a.x), dy = std::abs(b.y - a.y);
    const bool betweenX = label.x >= std::min(a.x, b.x) && label.x <= std::max(a.x, b.x);
    const bool betweenY = label.y >= std::min(a.y, b.y) && label.y <= std::max(a.y, b.y);
    if (dy < 1e-9) {
        dimension.type = ConstraintType::DistanceX;
    } else if (dx < 1e-9) {
        dimension.type = ConstraintType::DistanceY;
    } else if (betweenX && betweenY) {
        dimension.type = ConstraintType::Distance;
    } else if (betweenX != betweenY) {
        dimension.type = betweenX ? ConstraintType::DistanceX : ConstraintType::DistanceY;
    } else {
        const bool across =
            std::abs(label.y - (a.y + b.y) / 2.0) > std::abs(label.x - (a.x + b.x) / 2.0);
        dimension.type = across ? ConstraintType::DistanceX : ConstraintType::DistanceY;
    }
}

void Viewport::dimensionClick(const QPointF& pos) {
    const Sketch* sketch = activeSketch();
    const auto raw = screenToSketch(pos);
    if (sketch == nullptr || !raw) {
        return;
    }
    const auto same = [](const DimensionPick& a, const DimensionPick& b) {
        if (a.kind != b.kind) {
            return false;
        }
        if (a.kind == DimensionPick::Kind::Edge) {
            return a.edge.a.x == b.edge.a.x && a.edge.a.y == b.edge.a.y && a.edge.b.x == b.edge.b.x &&
                   a.edge.b.y == b.edge.b.y;
        }
        return a.kind == DimensionPick::Kind::Point ? sameRef(a.point, b.point) : a.index == b.index;
    };
    const auto hit = dimensionPickAt(pos);

    // A second thing clicked: the dimension runs between the two.
    if (hit && m_dimensionFirst && !m_dimensionPaired && !same(*hit, *m_dimensionFirst)) {
        if (const auto pair = dimensionBetween(*sketch, *m_dimensionFirst, *hit)) {
            m_pendingDimension = pair;
            m_dimensionPaired = true;
            emit statusMessage(tr("Dimension: click where the text should be."));
            update();
            return;
        }
    }
    // A click with a dimension in hand places its text.
    if (m_pendingDimension) {
        finishPendingDimension(*raw);
        return;
    }
    if (!hit) {
        m_dimensionFirst.reset();
        update();
        return;
    }
    m_dimensionFirst = hit;
    m_dimensionPaired = false;
    m_pendingDimension = dimensionOf(*hit);
    emit statusMessage(m_pendingDimension
                           ? tr("Dimension: click where the text should be, or click a second "
                                "line, point or circle to dimension between the two.")
                           : tr("Dimension: click a second point, a line or a circle."));
    if (hit->kind == DimensionPick::Kind::Edge) {
        emit statusMessage(tr("Dimension from an edge of the model: click a point, a line or a "
                              "circle of the sketch."));
    }
    update();
}

void Viewport::finishPendingDimension(const Point2& label) {
    const Sketch* sketch = activeSketch();
    if (sketch == nullptr || !m_pendingDimension) {
        return;
    }
    SketchConstraint dimension = *m_pendingDimension;
    settleDimension(*sketch, dimension, label);
    dimension.value = ctrl3d::core::measure(*sketch, dimension);
    m_pendingDimension.reset();
    m_dimensionFirst.reset();
    m_dimensionPaired = false;
    update();
    // The prompt first: placing the dimension may have something to say.
    emit statusMessage(tr("Dimension: click a line, a circle, an arc or a point."));
    if (dimension.value > 1e-9) {
        emit dimensionPlaced(dimension);
    }
}

// ---------------------------------------------------------------------------
// Measuring on the model

void Viewport::setMeasuring(bool on) {
    if (m_measuring == on) {
        return;
    }
    m_measuring = on;
    m_measureFirst.reset();
    m_measureHover.reset();
    m_measureCurrent.reset();
    m_readings.clear();
    if (!m_inSketch) {
        setCursor(on ? Qt::CrossCursor : Qt::ArrowCursor);
    }
    emit measuringChanged();
    update();
}

void Viewport::setPointPicking(bool on) {
    if (m_pointPicking == on) {
        return;
    }
    m_pointPicking = on;
    m_measureHover.reset();
    if (!m_inSketch) {
        setCursor(on ? Qt::CrossCursor : Qt::ArrowCursor);
    }
    emit statusMessage(on ? tr("Pick the route's points: a corner, a round edge (its centre), an edge or a face. Drag a "
                               "point to move it, Ctrl and a click on a straight adds one, Shift and a click takes one "
                               "away. Enter or Esc when done.")
                          : QString());
    update();
}

void Viewport::setRoutePreview(std::vector<std::vector<QVector3D>> runs) {
    m_routePreview = std::move(runs);
    update();
}

std::optional<std::pair<int, int>> Viewport::routeHandleAt(const QPointF& pos) const {
    for (int r = 0; r < static_cast<int>(m_routePreview.size()); ++r) {
        const auto& run = m_routePreview[static_cast<std::size_t>(r)];
        for (int i = 0; i < static_cast<int>(run.size()); ++i) {
            const QPointF at = project(run[static_cast<std::size_t>(i)]);
            if (std::hypot(at.x() - pos.x(), at.y() - pos.y()) <= 7.0) return std::pair{r, i};
        }
    }
    return std::nullopt;
}

std::optional<std::pair<int, int>> Viewport::routeSegmentAt(const QPointF& pos, QVector3D& on) const {
    double best = 7.0;
    std::optional<std::pair<int, int>> found;
    for (int r = 0; r < static_cast<int>(m_routePreview.size()); ++r) {
        const auto& run = m_routePreview[static_cast<std::size_t>(r)];
        for (int i = 0; i + 1 < static_cast<int>(run.size()); ++i) {
            const QVector3D a = run[static_cast<std::size_t>(i)], b = run[static_cast<std::size_t>(i) + 1];
            const QPointF sa = project(a), sb = project(b), ab = sb - sa;
            const double l2 = ab.x() * ab.x() + ab.y() * ab.y();
            if (l2 < 1e-9) continue;
            const double t = std::clamp(((pos.x() - sa.x()) * ab.x() + (pos.y() - sa.y()) * ab.y()) / l2, 0.0, 1.0);
            const QPointF p = sa + ab * t;
            const double d = std::hypot(p.x() - pos.x(), p.y() - pos.y());
            if (d < best && t > 0.02 && t < 0.98) {
                best = d;
                found = std::pair{r, i};
                on = a + (b - a) * static_cast<float>(t);
            }
        }
    }
    return found;
}

QVector3D Viewport::onViewPlane(const QPointF& pos, const QVector3D& through) const {
    const ctrl3d::view::Camera cam = camera(1.0f);
    const auto& r = cam.rotation;
    const float vx = (static_cast<float>(pos.x()) - cam.cx) / cam.scale;
    const float vy = -(static_cast<float>(pos.y()) - cam.cy) / cam.scale;
    const float vz = r[6] * through.x() + r[7] * through.y() + r[8] * through.z();
    return QVector3D(r[0] * vx + r[3] * vy + r[6] * vz, r[1] * vx + r[4] * vy + r[7] * vz, r[2] * vx + r[5] * vy + r[8] * vz);
}

std::optional<QVector3D> Viewport::modelPointAt(const QPointF& pos) {
    using Kind = ctrl3d::geom::MeasureTarget::Kind;
    const auto target = measureTargetAt(pos);
    if (!target) {
        return std::nullopt;
    }
    if (target->kind == Kind::Vertex) {
        return QVector3D(static_cast<float>(target->point[0]), static_cast<float>(target->point[1]),
                         static_cast<float>(target->point[2]));
    }
    if (target->kind == Kind::Edge && target->index >= 0 && target->index < static_cast<int>(m_mesh.edges.size())) {
        const std::vector<float>& line = m_mesh.edges[static_cast<std::size_t>(target->index)];
        if (line.size() < 6) {
            return std::nullopt;
        }
        const std::size_t last = line.size() - 3;
        const QVector3D first(line[0], line[1], line[2]), end(line[last], line[last + 1], line[last + 2]);
        if ((first - end).length() < 1e-4f) {
            // A closed edge, a circle: its centre.
            QVector3D sum;
            int count = 0;
            for (std::size_t i = 0; i + 2 < last; i += 3) {
                sum += QVector3D(line[i], line[i + 1], line[i + 2]);
                ++count;
            }
            return count > 0 ? sum / static_cast<float>(count) : first;
        }
        // Another edge: its point nearest the cursor on the screen.
        double best = 1e300;
        QVector3D nearest = first;
        for (std::size_t i = 0; i + 5 < line.size(); i += 3) {
            const QVector3D a(line[i], line[i + 1], line[i + 2]), b(line[i + 3], line[i + 4], line[i + 5]);
            const QPointF sa = project(a), sb = project(b);
            const QPointF ab = sb - sa;
            const double l2 = ab.x() * ab.x() + ab.y() * ab.y();
            double t = l2 > 1e-12 ? ((pos.x() - sa.x()) * ab.x() + (pos.y() - sa.y()) * ab.y()) / l2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            const QPointF on = sa + ab * t;
            const double d = std::hypot(on.x() - pos.x(), on.y() - pos.y());
            if (d < best) {
                best = d;
                nearest = a + (b - a) * static_cast<float>(t);
            }
        }
        return nearest;
    }
    // A face: the point under the cursor, from the depth of the picture.
    const PickView view = pickView(pos);
    const ctrl3d::view::Camera& cam = view.camera;
    const int px = static_cast<int>(view.x), py = static_cast<int>(view.y);
    if (px < 0 || py < 0 || px >= view.frame->width || py >= view.frame->height) {
        return std::nullopt;
    }
    const float vx = (view.x - cam.cx) / cam.scale;
    const float vy = -(view.y - cam.cy) / cam.scale;
    const float vz = view.frame->depth[static_cast<std::size_t>(py) * static_cast<std::size_t>(view.frame->width) +
                                       static_cast<std::size_t>(px)];
    const auto& r = cam.rotation;
    return QVector3D(r[0] * vx + r[3] * vy + r[6] * vz, r[1] * vx + r[4] * vy + r[7] * vz, r[2] * vx + r[5] * vy + r[8] * vz);
}

void Viewport::setDeformedShape(std::vector<std::vector<QVector3D>> lines, QString caption) {
    m_deformed = std::move(lines);
    m_deformedCaption = std::move(caption);
    update();
}

void Viewport::drawDeformedShape(QPainter& painter) const {
    if (m_deformed.empty()) {
        return;
    }
    const QColor colour(0x1F, 0x6F, 0xD1);
    painter.setPen(QPen(colour, 2.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(Qt::NoBrush);
    for (const auto& line : m_deformed) {
        QPolygonF projected;
        for (const QVector3D& p : line) projected << project(p);
        painter.drawPolyline(projected);
    }
    if (!m_deformedCaption.isEmpty()) {
        painter.setPen(colour);
        painter.drawText(QPointF(12.0, height() - 14.0), m_deformedCaption);
    }
}

void Viewport::drawRoutePreview(QPainter& painter) const {
    if (m_routePreview.empty()) {
        return;
    }
    const QColor colour(0xE0, 0x7A, 0x10);
    for (const auto& run : m_routePreview) {
        QPolygonF line;
        for (const QVector3D& p : run) line << project(p);
        painter.setPen(QPen(colour, 3.0, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(Qt::NoBrush);
        painter.drawPolyline(line);
        painter.setPen(QPen(colour, 1.5));
        painter.setBrush(Theme::background());
        for (int i = 0; i < line.size(); ++i) {
            painter.drawEllipse(line[i], 4.0, 4.0);
            painter.drawText(line[i] + QPointF(6.0, -6.0), QString::number(i + 1));
        }
    }
    painter.setBrush(Qt::NoBrush);
}

std::optional<ctrl3d::geom::MeasureTarget> Viewport::measureTargetAt(const QPointF& pos) {
    using ctrl3d::geom::MeasureTarget;
    if (m_mesh.empty()) {
        return std::nullopt;
    }
    const PickView view = pickView(pos);
    const float factor = view.factor;
    const ctrl3d::view::Camera& cam = view.camera;
    const ctrl3d::view::Frame& frame = *view.frame;
    const float fx = view.x, fy = view.y;

    // A corner first: the end of an edge near the cursor, where an edge shows.
    double best = kSnapPixels;
    std::optional<QVector3D> corner;
    for (const std::vector<float>& line : m_mesh.edges) {
        if (line.size() < 6) {
            continue;
        }
        const std::size_t last = line.size() - 3;
        const QVector3D ends[2] = {{line[0], line[1], line[2]},
                                   {line[last], line[last + 1], line[last + 2]}};
        if ((ends[0] - ends[1]).length() < 1e-5f) {
            continue;  // a closed edge has a seam, not a corner
        }
        for (const QVector3D& end : ends) {
            const QPointF screen = project(end);
            const double distance = std::hypot(screen.x() - pos.x(), screen.y() - pos.y());
            if (distance < best) {
                best = distance;
                corner = end;
            }
        }
    }
    if (corner) {
        const QPointF screen = project(*corner);
        if (ctrl3d::view::pickEdge(m_mesh, cam, frame, static_cast<float>(screen.x()) * factor - view.shiftX,
                                   static_cast<float>(screen.y()) * factor - view.shiftY, 3.0f * factor) >= 0) {
            return MeasureTarget{MeasureTarget::Kind::Vertex, -1,
                                 {corner->x(), corner->y(), corner->z()}};
        }
    }
    const int edge = ctrl3d::view::pickEdge(m_mesh, cam, frame, fx, fy,
                                            static_cast<float>(kHitPixels) * factor);
    if (edge >= 0) {
        return MeasureTarget{MeasureTarget::Kind::Edge, edge, {0, 0, 0}};
    }
    const int face = ctrl3d::view::pickFace(frame, static_cast<int>(fx), static_cast<int>(fy));
    if (face >= 0) {
        return MeasureTarget{MeasureTarget::Kind::Face, face, {0, 0, 0}};
    }
    return std::nullopt;
}

void Viewport::measureClick(const QPointF& pos) {
    const auto target = measureTargetAt(pos);
    const auto keep = [this] {
        if (m_measureCurrent) {
            m_readings.push_back(*m_measureCurrent);
            m_measureCurrent.reset();
        }
        m_measureFirst.reset();
    };
    if (!target) {
        keep();  // a click on nothing: what is shown stays, the next pick starts afresh
        update();
        return;
    }
    if (m_measureFirst && !(*m_measureFirst == *target)) {
        const auto reading = ctrl3d::geom::measureBetween(m_mesh, *m_measureFirst, *target);
        // Things that touch have no distance worth showing: the click starts
        // a new measurement instead.
        const bool touching = reading && reading->kind == ctrl3d::geom::Reading::Kind::Distance &&
                              reading->value < 1e-6;
        if (reading && !touching) {
            m_measureCurrent = reading;
            emit measured(readingText(*reading, true));
            keep();
            update();
            return;
        }
    }
    keep();
    m_measureFirst = target;
    m_measureCurrent = ctrl3d::geom::measureOne(m_mesh, *target);
    emit measured(m_measureCurrent
                      ? readingText(*m_measureCurrent, true) +
                            tr("   ·   click a second corner, edge or face for the distance")
                      : tr("Measure: click a second corner, an edge or a face."));
    update();
}

QString Viewport::readingText(const ctrl3d::geom::Reading& reading, bool detailed) {
    using Kind = ctrl3d::geom::Reading::Kind;
    const auto angle = [](double degrees) {
        return QString::number(std::round(degrees * 100.0) / 100.0, 'g', 10) + QStringLiteral("°");
    };
    const QString unit = QStringLiteral(" ") + Units::suffix();
    const QString about = reading.approximate ? QStringLiteral("≈ ") : QString();
    QString value;
    switch (reading.kind) {
        case Kind::Length:   value = about + formatValue(reading.value) + (detailed ? unit : QString()); break;
        case Kind::Distance: value = about + formatValue(reading.value) + (detailed ? unit : QString()); break;
        case Kind::Diameter: value = QStringLiteral("Ø") + formatValue(reading.value) + (detailed ? unit : QString()); break;
        case Kind::Radius:   value = QStringLiteral("R") + formatValue(reading.value) + (detailed ? unit : QString()); break;
        case Kind::Area:     value = about + Units::format(reading.value, 2, 2) + unit + QStringLiteral("²"); break;
        case Kind::Angle:    value = angle(reading.value); break;
    }
    if (!detailed) {
        return value;
    }
    switch (reading.kind) {
        case Kind::Length:   return tr("Length: %1").arg(value);
        case Kind::Diameter:
            return tr("Diameter: %1   ·   circumference %2").arg(value, formatValue(reading.along) + unit);
        case Kind::Radius:
            return tr("Radius: %1   ·   arc length %2").arg(value, formatValue(reading.along) + unit);
        case Kind::Area:     return tr("Area: %1").arg(value);
        case Kind::Angle:    return tr("Angle: %1").arg(value);
        case Kind::Distance: break;
    }
    return tr("Distance: %1   ΔX %2   ΔY %3   ΔZ %4")
        .arg(value, formatValue(std::abs(reading.to[0] - reading.from[0])),
             formatValue(std::abs(reading.to[1] - reading.from[1])),
             formatValue(std::abs(reading.to[2] - reading.from[2])));
}

void Viewport::drawMeasureTarget(QPainter& painter, const ctrl3d::geom::MeasureTarget& target) const {
    using Kind = ctrl3d::geom::MeasureTarget::Kind;
    painter.setBrush(Qt::NoBrush);
    if (target.kind == Kind::Vertex) {
        painter.setPen(QPen(kMeasureColor, 2.0));
        painter.drawEllipse(project(QVector3D(static_cast<float>(target.point[0]),
                                              static_cast<float>(target.point[1]),
                                              static_cast<float>(target.point[2]))),
                            6.0, 6.0);
    } else if (target.kind == Kind::Edge && target.index >= 0 &&
               target.index < static_cast<int>(m_mesh.edges.size())) {
        painter.setPen(QPen(kMeasureColor, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        const std::vector<float>& line = m_mesh.edges[static_cast<std::size_t>(target.index)];
        QPolygonF polyline;
        for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
            polyline << project({line[i], line[i + 1], line[i + 2]});
        }
        painter.drawPolyline(polyline);
    }
}

void Viewport::drawReading(QPainter& painter, const ctrl3d::geom::Reading& reading) const {
    using Kind = ctrl3d::geom::Reading::Kind;
    const auto screen = [this](const std::array<double, 3>& p) {
        return project(QVector3D(static_cast<float>(p[0]), static_cast<float>(p[1]),
                                 static_cast<float>(p[2])));
    };
    QPointF a = screen(reading.from), b = screen(reading.to);
    QPointF textAt = (a + b) / 2.0;
    painter.setPen(QPen(kMeasureColor, 1.2));
    painter.setBrush(kMeasureColor);

    if (reading.kind == Kind::Length) {
        // Beside the edge, with witness lines back to its ends.
        const QPointF along = b - a;
        const double size = std::hypot(along.x(), along.y());
        if (size > 1.0) {
            const QPointF aside(-along.y() / size * 22.0, along.x() / size * 22.0);
            painter.drawLine(a, a + aside);
            painter.drawLine(b, b + aside);
            a += aside;
            b += aside;
            textAt = (a + b) / 2.0;
        }
    }
    if (reading.kind != Kind::Area) {
        painter.drawLine(a, b);
        if (reading.kind != Kind::Radius && reading.kind != Kind::Angle) {
            drawArrow(painter, a, b);
        }
        if (reading.kind != Kind::Angle) {
            drawArrow(painter, b, a);
        }
    }

    const QString text = readingText(reading, false);
    const QFont normalFont = painter.font();
    QFont font = normalFont;
    font.setPointSizeF(font.pointSizeF() + 1.0);
    font.setBold(true);
    painter.setFont(font);
    QRectF box = painter.fontMetrics().boundingRect(text);
    box.adjust(-6, -3, 6, 3);
    box.moveCenter(textAt);
    painter.setPen(QPen(kMeasureColor, 1.0));
    painter.setBrush(Theme::background());
    painter.drawRoundedRect(box, 3, 3);
    painter.drawText(box, Qt::AlignCenter, text);
    painter.setFont(normalFont);
    painter.setBrush(Qt::NoBrush);
}

void Viewport::drawMeasurements(QPainter& painter) const {
    if (!m_measuring || m_inSketch) {
        return;
    }
    if (m_measureHover && !(m_measureFirst && *m_measureHover == *m_measureFirst)) {
        painter.setOpacity(0.55);
        drawMeasureTarget(painter, *m_measureHover);
        painter.setOpacity(1.0);
    }
    if (m_measureFirst) {
        drawMeasureTarget(painter, *m_measureFirst);
    }
    for (const ctrl3d::geom::Reading& reading : m_readings) {
        drawReading(painter, reading);
    }
    if (m_measureCurrent) {
        drawReading(painter, *m_measureCurrent);
    }
}

// ---------------------------------------------------------------------------
// Selection outside a sketch

// The depth and face picture a pick at 'pos' reads. Where the software
// renderer draws the window that is its own frame, brought up to date. Where
// the graphics card draws, only a small square round the cursor is worked
// out: drawing all of a model of millions of triangles for one click would
// stall the program.
QVector3D Viewport::viewDirection() const {
    const ctrl3d::view::Camera cam = camera(1.0f);
    return QVector3D(cam.rotation[6], cam.rotation[7], cam.rotation[8]);
}

Viewport::PickView Viewport::pickView(const QPointF& pos) {
    PickView view;
    if (m_gpu) {
        const ctrl3d::view::Camera whole = camera(1.0f);
        const int half = static_cast<int>(std::ceil(kSnapPixels + kHitPixels)) + 2;
        const ctrl3d::view::PickWindow window = ctrl3d::view::renderPickWindow(
            m_mesh, whole, static_cast<float>(pos.x()), static_cast<float>(pos.y()), half, m_pickFrame);
        view.frame = &m_pickFrame;
        view.camera = window.camera;
        view.shiftX = window.shiftX;
        view.shiftY = window.shiftY;
        view.x = static_cast<float>(pos.x()) - window.shiftX;
        view.y = static_cast<float>(pos.y()) - window.shiftY;
        return view;
    }
    if (m_fast || m_frameDirty) {
        // Pick against a full quality picture of the current view.
        m_fast = false;
        renderFrame();
        m_frameDirty = false;
        update();
    }
    view.factor = m_frameFactor;
    view.frame = &m_frame;
    view.camera = camera(view.factor);
    view.x = static_cast<float>(pos.x()) * view.factor;
    view.y = static_cast<float>(pos.y()) * view.factor;
    return view;
}

void Viewport::pick(const QPointF& pos, bool add) {
    // A sketch under the cursor wins over the body behind it.
    for (int i = static_cast<int>(m_sketches.size()) - 1; i >= 0; --i) {
        const Sketch& sketch = m_sketches[static_cast<std::size_t>(i)];
        const PlaneFrame frame = frameOf(sketch);
        if (lineAt(sketch, frame, pos) >= 0 || circleAt(sketch, frame, pos) >= 0 ||
            arcAt(sketch, frame, pos) >= 0) {
            emit sketchPicked(i, add);
            return;
        }
    }

    const PickView view = pickView(pos);
    const float factor = view.factor;
    const ctrl3d::view::Camera& cam = view.camera;
    const float fx = view.x, fy = view.y;
    const int edge = !m_edgePicking || m_edgePicking() ? ctrl3d::view::pickEdge(m_mesh, cam, *view.frame, fx, fy,
                                                            static_cast<float>(kHitPixels) * factor)
                                   : -1;
    m_selectedCorner.reset();
    if (edge >= 0) {
        const std::vector<float>& line = m_mesh.edges[static_cast<std::size_t>(edge)];
        if (line.size() >= 6) {
            const QVector3D ends[2] = {{line[0], line[1], line[2]}, {line[line.size() - 3], line[line.size() - 2], line[line.size() - 1]}};
            double nearest = kSnapPixels;
            // A closed edge, a circle, has no corners.
            for (int k = 0; k < 2 && (ends[0] - ends[1]).length() > 1e-4f; ++k) {
                const double away = QLineF(project(ends[k]), pos).length();
                if (away < nearest) {
                    nearest = away;
                    m_selectedCorner = ends[k];
                }
            }
        }
        const auto it = std::find(m_selectedEdges.begin(), m_selectedEdges.end(), edge);
        if (!add) {
            m_selectedEdges.assign(1, edge);
        } else if (it == m_selectedEdges.end()) {
            m_selectedEdges.push_back(edge);
        } else {
            m_selectedEdges.erase(it);
        }
        // An edge added with Shift leaves the faces selected so far as they are.
        if (!add) {
            m_selectedFace = -1;
            m_moreFaces.clear();
        }
    } else {
        const int before = m_selectedFace;
        m_selectedFace = ctrl3d::view::pickFace(*view.frame, static_cast<int>(fx), static_cast<int>(fy));
        // With Shift or Ctrl a face joins those already selected; clicked again it leaves them.
        if (!add) {
            m_moreFaces.clear();
        } else if (m_selectedFace >= 0) {
            const auto among = std::find(m_moreFaces.begin(), m_moreFaces.end(), m_selectedFace);
            if (m_selectedFace == before) {
                m_selectedFace = -1;
                if (!m_moreFaces.empty()) {
                    m_selectedFace = m_moreFaces.back();
                    m_moreFaces.pop_back();
                }
            } else if (among != m_moreFaces.end()) {
                m_moreFaces.erase(among);
                m_selectedFace = before;
            } else if (before >= 0) {
                m_moreFaces.push_back(before);
            }
        } else {
            m_selectedFace = before;  // a click beside the model with Shift keeps what is selected
        }
        const int px = static_cast<int>(fx), py = static_cast<int>(fy);
        if (m_selectedFace >= 0 && px >= 0 && py >= 0 && px < view.frame->width && py < view.frame->height) {
            // Back from the pixel and its depth to the model.
            const float vx = (fx - cam.cx) / cam.scale;
            const float vy = -(fy - cam.cy) / cam.scale;
            const float vz = view.frame->depth[static_cast<std::size_t>(py) * static_cast<std::size_t>(view.frame->width) +
                                               static_cast<std::size_t>(px)];
            const auto& r = cam.rotation;
            m_pickedPoint = QVector3D(r[0] * vx + r[3] * vy + r[6] * vz, r[1] * vx + r[4] * vy + r[7] * vz,
                                      r[2] * vx + r[5] * vy + r[8] * vz);
        }
        if (!add) {
            m_selectedEdges.clear();
        }
    }
    emit selectionChanged();
    if (edge < 0 && m_selectedFace < 0 && !add) {
        emit emptyClicked();
    }
    invalidate();
}

void Viewport::clearSelection() {
    if (m_selectedFace >= 0 || !m_selectedEdges.empty() || !m_moreFaces.empty()) {
        m_selectedFace = -1;
        m_moreFaces.clear();
        m_selectedEdges.clear();
        m_selectedCorner.reset();
        emit selectionChanged();
        invalidate();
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
        // An inclined face: the sketch gets a plane of its own, looking the
        // way the face does. Rounded, so that display noise does not tilt it.
        const auto rounded = [](float value) { return std::round(double(value) * 1e5) / 1e5; };
        info.frame = ctrl3d::core::frameOnPlane(
            {rounded(point.x), rounded(point.y), rounded(point.z)},
            {rounded(normal.x), rounded(normal.y), rounded(normal.z)});
        if (!info.frame) {
            return std::nullopt;
        }
        return info;
    }
    // Avoid noise such as 39.999998 from the single precision display mesh.
    info.offset = std::round(info.offset * 1e4) / 1e4;
    return info;
}

// ---------------------------------------------------------------------------
// Projection

ctrl3d::view::Camera Viewport::cameraFor(int pictureWidth, int pictureHeight) const {
    const float factor = std::min(static_cast<float>(pictureWidth) / static_cast<float>(std::max(width(), 1)),
                                  static_cast<float>(pictureHeight) / static_cast<float>(std::max(height(), 1)));
    ctrl3d::view::Camera cam = camera(factor);
    cam.cx = static_cast<float>(pictureWidth) / 2.0f + static_cast<float>(m_pan.x()) * factor;
    cam.cy = static_cast<float>(pictureHeight) / 2.0f + static_cast<float>(m_pan.y()) * factor;
    return cam;
}

ctrl3d::view::Camera Viewport::camera(float factor) const {
    ctrl3d::view::Camera cam;
    const QMatrix3x3 m = m_rotation.toRotationMatrix();
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            cam.rotation[static_cast<std::size_t>(row * 3 + column)] = m(row, column);
        }
    }
    cam.scale = m_scale * factor;
    cam.cx = static_cast<float>(width() / 2.0 + m_pan.x()) * factor;
    cam.cy = static_cast<float>(height() / 2.0 + m_pan.y()) * factor;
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

void Viewport::renderFrame() {
    ctrl3d::view::Style style;
    style.background = Theme::background().rgb();
    style.selectedFace = kSelectionColor.rgb();
    const bool dark = Theme::mode() == Theme::Mode::Dark;
    style.solidDark = dark ? 0xFF4A4A4A : 0xFF7A7A7A;
    style.solidLight = dark ? 0xFFC8C8C8 : 0xFFEDEDED;
    style.edge = dark ? 0xFF000000 : 0xFF151515;

    // While a big model is being turned, a coarser picture keeps it moving;
    // the full quality one follows as soon as the mouse rests.
    const std::size_t triangles = m_mesh.indices.size() / 3;
    float factor = static_cast<float>(m_factor);
    if (m_fast) {
        factor = triangles > 400000 ? 0.5f : 1.0f;
    }
    if (m_gpu) {
        factor = 1.0f;  // only picking reads this frame
    }
    m_frameFactor = factor;
    m_frame.reset(static_cast<int>(width() * factor), static_cast<int>(height() * factor),
                  style.background);
    const ctrl3d::view::Camera cam = camera(factor);
    if (m_markColor != 0) {
        style.markedFace = m_markColor;
    }
    std::vector<int> tinted = m_markedFaces;
    tinted.insert(tinted.end(), m_moreFaces.begin(), m_moreFaces.end());
    ctrl3d::view::renderMesh(m_mesh, cam, style, m_selectedFace, m_frame, tinted);
    if (m_gpu) {
        m_edgeLines.clear();
        m_image = QImage();
        return;
    }
    // The edges are drawn smooth by QPainter over the picture; here only
    // which parts of them are visible is worked out.
    m_edgeLines = ctrl3d::view::visibleEdgeLines(m_mesh, cam, m_frame);
    for (float& value : m_edgeLines) {
        value /= factor;
    }

    if (m_frame.width <= 0 || m_frame.height <= 0) {
        m_image = QImage();
        return;
    }
    const QImage wrapped(reinterpret_cast<const uchar*>(m_frame.color.data()), m_frame.width,
                         m_frame.height, m_frame.width * 4, QImage::Format_RGB32);
    m_image = factor != 1.0f ? wrapped.scaled(width(), height(), Qt::IgnoreAspectRatio,
                                            Qt::SmoothTransformation)
                           : wrapped.copy();
}

// ---------------------------------------------------------------------------
// Drawing with the graphics card

namespace {

const char* kFaceVertexShader = R"(
attribute vec3 aPosition;
attribute vec4 aDark;
attribute vec4 aLight;
uniform mat4 uTransform;
uniform mat4 uRotation;
varying vec3 vView;
varying vec3 vDark;
varying vec3 vLight;
varying float vAlpha;
void main() {
    vView = (uRotation * vec4(aPosition, 1.0)).xyz;
    vDark = aDark.rgb;
    vLight = aLight.rgb;
    vAlpha = aLight.a;
    gl_Position = uTransform * vec4(aPosition, 1.0);
}
)";

// Flat shading as in the software renderer: the facet normal comes from the
// screen-space derivatives of the view position.
const char* kFaceFragmentShader = R"(
varying vec3 vView;
varying vec3 vDark;
varying vec3 vLight;
varying float vAlpha;
uniform int uPass;  // 0: the solid faces, 1: the see-through ones over them
void main() {
    if ((uPass == 0) != (vAlpha > 0.99)) discard;
    vec3 normal = normalize(cross(dFdx(vView), dFdy(vView)));
    float lit = 0.15 + 0.85 * abs(dot(normal, normalize(vec3(0.35, 0.55, 0.75))));
    gl_FragColor = vec4(mix(vDark, vLight, lit), vAlpha);
}
)";

const char* kLineVertexShader = R"(
attribute vec3 aPosition;
uniform mat4 uTransform;
void main() {
    gl_Position = uTransform * vec4(aPosition, 1.0);
}
)";

const char* kLineFragmentShader = R"(
uniform vec4 uColor;
void main() {
    gl_FragColor = uColor;
}
)";

struct FaceVertex {
    float position[3];
    unsigned char dark[4];
    unsigned char light[4];
};

std::uint32_t mixColor(std::uint32_t a, std::uint32_t b, float t) {
    const auto channel = [&](int shift) {
        const float x = static_cast<float>((a >> shift) & 0xFFu);
        const float y = static_cast<float>((b >> shift) & 0xFFu);
        return static_cast<std::uint32_t>(x + (y - x) * t + 0.5f) << shift;
    };
    return 0xFF000000u | channel(16) | channel(8) | channel(0);
}

}  // namespace

void Viewport::initializeGL() {
    m_gpu = false;
    m_uploaded = {};
    if (qEnvironmentVariableIsSet("CTRL3D_SOFTWARE")) {
        return;  // asked to draw without the graphics card
    }
    initializeOpenGLFunctions();

    // OpenGL ES needs the derivatives switched on and a default precision.
    const bool es = context()->isOpenGLES();
    const QByteArray fragmentHead =
        es ? QByteArray("#extension GL_OES_standard_derivatives : enable\nprecision highp float;\n")
           : QByteArray();
    const auto build = [&](const char* vertex, const char* fragment) {
        auto program = std::make_unique<QOpenGLShaderProgram>();
        const bool ok =
            program->addShaderFromSourceCode(QOpenGLShader::Vertex, vertex) &&
            program->addShaderFromSourceCode(QOpenGLShader::Fragment, fragmentHead + fragment) &&
            program->link();
        if (!ok) {
            program.reset();
        }
        return program;
    };
    m_faceProgram = build(kFaceVertexShader, kFaceFragmentShader);
    m_lineProgram = build(kLineVertexShader, kLineFragmentShader);
    if (!m_faceProgram || !m_lineProgram) {
        m_faceProgram.reset();
        m_lineProgram.reset();
        return;  // the software renderer takes over
    }
    m_faceBuffer = QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
    m_tintBuffer = QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
    m_lineBuffer = QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
    if (!m_faceBuffer.create() || !m_lineBuffer.create() || !m_tintBuffer.create()) {
        return;
    }
    if (m_vertexArray.isCreated()) {
        m_vertexArray.destroy();
    }
    m_vertexArray.create();  // needed by core profiles, harmless elsewhere
    const GLubyte* renderer = glGetString(GL_RENDERER);
    m_gpuName = renderer != nullptr
                    ? QString::fromLatin1(reinterpret_cast<const char*>(renderer)).trimmed()
                    : QString();
    m_gpu = true;
}

// Rebuilds the vertex buffers when the mesh, the selection or the theme changed.
void Viewport::uploadMesh() {
    const bool dark = Theme::mode() == Theme::Mode::Dark;
    const bool sameBody = m_uploaded.meshVersion == m_meshVersion && m_uploaded.dark == dark;
    if (sameBody && m_movedRanges.empty() && m_uploaded.selectedFace == m_selectedFace &&
        m_uploaded.moreFaces == m_moreFaces &&
        m_uploaded.markedFaces == m_markedFaces && m_uploaded.markColor == m_markColor) {
        return;
    }
    const std::uint32_t solidDark = dark ? 0xFF4A4A4A : 0xFF7A7A7A;
    const std::uint32_t solidLight = dark ? 0xFFC8C8C8 : 0xFFEDEDED;
    const std::uint32_t selection = kSelectionColor.rgb();
    std::vector<bool> marked;
    for (const int face : m_markedFaces) {
        if (face >= 0) {
            if (static_cast<std::size_t>(face) >= marked.size()) {
                marked.resize(static_cast<std::size_t>(face) + 1, false);
            }
            marked[static_cast<std::size_t>(face)] = true;
        }
    }
    const auto tintOf = [&](std::size_t face) {
        if (static_cast<int>(face) == m_selectedFace ||
            std::find(m_moreFaces.begin(), m_moreFaces.end(), static_cast<int>(face)) != m_moreFaces.end()) {
            return 0.65f;
        }
        return face < marked.size() && marked[face] ? 0.4f : 0.0f;
    };

    // The three corners of a triangle, in the colours of its face mixed
    // with the selection colour by 'tint'.
    const std::size_t triangles = m_mesh.indices.size() / 3;
    const auto add = [&](std::vector<FaceVertex>& vertices, std::size_t t, std::size_t face, float tint) {
        // Colours for a facet turned away from the light and one turned to it.
        std::uint32_t darkColor = solidDark, lightColor = solidLight;
        const std::uint32_t own = face < m_mesh.faceColor.size() ? m_mesh.faceColor[face] : 0;
        if (own != 0) {
            darkColor = mixColor(0xFF000000u, own, 0.35f);
            lightColor = own | 0xFF000000u;
        }
        if (tint > 0.0f) {
            // The picked face keeps the selection colour; marked ones may have their own.
            const std::uint32_t with =
                m_markColor != 0 && tint < 0.6f ? m_markColor : selection;
            const float share = with == selection ? tint : 0.6f;
            darkColor = mixColor(darkColor, with, share);
            lightColor = mixColor(lightColor, with, share);
        }
        for (int corner = 0; corner < 3; ++corner) {
            const std::size_t v = static_cast<std::size_t>(m_mesh.indices[t * 3 + corner]) * 3;
            if (v + 2 >= m_mesh.positions.size()) {
                continue;
            }
            FaceVertex vertex;
            for (int axis = 0; axis < 3; ++axis) {
                vertex.position[axis] = m_mesh.positions[v + static_cast<std::size_t>(axis)];
            }
            const std::uint32_t colors[2] = {darkColor, lightColor};
            unsigned char* targets[2] = {vertex.dark, vertex.light};
            for (int k = 0; k < 2; ++k) {
                targets[k][0] = static_cast<unsigned char>((colors[k] >> 16) & 0xFFu);
                targets[k][1] = static_cast<unsigned char>((colors[k] >> 8) & 0xFFu);
                targets[k][2] = static_cast<unsigned char>(colors[k] & 0xFFu);
                targets[k][3] = 255;
            }
            vertices.push_back(vertex);
        }
    };

    // The corners of the triangles 'from' to 'to' in the body's own colours,
    // written to 'out' as if it began at triangle 'origin'; 'box' grows
    // round them. A triangle with a corner out of range stays a point.
    const std::size_t positions = m_mesh.positions.size();
    const auto writeFaces = [&](FaceVertex* vertices, std::size_t origin, std::size_t from, std::size_t to,
                                std::array<float, 6>& box) {
        vertices -= origin * 3;
        for (std::size_t t = from; t < to; ++t) {
            const std::size_t face = t < m_mesh.triangleFace.size() ? m_mesh.triangleFace[t] : 0;
            std::uint32_t darkColor = solidDark, lightColor = solidLight;
            const std::uint32_t own = face < m_mesh.faceColor.size() ? m_mesh.faceColor[face] : 0;
            // A see-through part keeps its alpha (the light colour carries it to the shader).
            unsigned char alpha = 255;
            if (own != 0) {
                darkColor = mixColor(0xFF000000u, own, 0.35f);
                lightColor = own | 0xFF000000u;
                if ((own >> 24) != 0) alpha = static_cast<unsigned char>(own >> 24);
            }
            const std::size_t corners[3] = {static_cast<std::size_t>(m_mesh.indices[t * 3]) * 3,
                                            static_cast<std::size_t>(m_mesh.indices[t * 3 + 1]) * 3,
                                            static_cast<std::size_t>(m_mesh.indices[t * 3 + 2]) * 3};
            if (corners[0] + 2 >= positions || corners[1] + 2 >= positions || corners[2] + 2 >= positions) {
                std::memset(static_cast<void*>(vertices + t * 3), 0, 3 * sizeof(FaceVertex));
                continue;
            }
            for (int corner = 0; corner < 3; ++corner) {
                FaceVertex& vertex = vertices[t * 3 + static_cast<std::size_t>(corner)];
                for (int axis = 0; axis < 3; ++axis) {
                    const float value = m_mesh.positions[corners[corner] + static_cast<std::size_t>(axis)];
                    vertex.position[axis] = value;
                    box[static_cast<std::size_t>(axis)] = std::min(box[static_cast<std::size_t>(axis)], value);
                    box[static_cast<std::size_t>(axis) + 3] = std::max(box[static_cast<std::size_t>(axis) + 3], value);
                }
                const std::uint32_t colors[2] = {darkColor, lightColor};
                unsigned char* targets[2] = {vertex.dark, vertex.light};
                for (int k = 0; k < 2; ++k) {
                    targets[k][0] = static_cast<unsigned char>((colors[k] >> 16) & 0xFFu);
                    targets[k][1] = static_cast<unsigned char>((colors[k] >> 8) & 0xFFu);
                    targets[k][2] = static_cast<unsigned char>(colors[k] & 0xFFu);
                    targets[k][3] = alpha;
                }
            }
        }
    };

    if (!sameBody) {
        m_seeThrough = std::any_of(m_mesh.faceColor.begin(), m_mesh.faceColor.end(),
                                   [](std::uint32_t c) { return c != 0 && (c >> 24) != 0 && (c >> 24) < 0xFFu; });
        // The body in its own colours. What is selected is drawn over it
        // from a buffer of its own, so that a click does not send the whole
        // model to the card again.
        // Filled by several threads, each its own run of triangles: three
        // corners per triangle at a fixed place (a triangle with a corner
        // out of range stays a point and draws nothing).
        // They write straight into the card's buffer where it can be mapped,
        // which spares a copy of some hundreds of megabytes.
        const std::size_t count = triangles * 3;
        std::vector<FaceVertex> local;
        m_faceBuffer.bind();
        m_faceBuffer.allocate(static_cast<int>(count * sizeof(FaceVertex)));
        FaceVertex* vertices = count > 0 ? static_cast<FaceVertex*>(m_faceBuffer.map(QOpenGLBuffer::WriteOnly)) : nullptr;
        const bool mapped = vertices != nullptr;
        if (!mapped) {
            local.resize(count);
            vertices = local.data();
        }
        const unsigned cores = std::max(1u, std::thread::hardware_concurrency());
        const std::size_t workers = triangles < 200000 ? 1 : std::min<std::size_t>(cores, 8);
        std::vector<std::array<float, 6>> boxes(workers, {1e30f, 1e30f, 1e30f, -1e30f, -1e30f, -1e30f});
        const auto fill = [&](std::size_t worker) {
            writeFaces(vertices, 0, triangles * worker / workers, triangles * (worker + 1) / workers, boxes[worker]);
        };
        if (workers == 1) {
            fill(0);
        } else {
            std::vector<std::thread> threads;
            for (std::size_t worker = 0; worker < workers; ++worker) {
                threads.emplace_back(fill, worker);
            }
            for (std::thread& thread : threads) {
                thread.join();
            }
        }
        m_faceVertices = static_cast<int>(count);
        if (mapped) {
            m_faceBuffer.unmap();
        } else {
            m_faceBuffer.allocate(local.data(), static_cast<int>(count * sizeof(FaceVertex)));
        }
        m_faceBuffer.release();

        QVector3D low(1e30f, 1e30f, 1e30f), high(-1e30f, -1e30f, -1e30f);
        for (const std::array<float, 6>& box : boxes) {
            low = QVector3D(std::min(low.x(), box[0]), std::min(low.y(), box[1]), std::min(low.z(), box[2]));
            high = QVector3D(std::max(high.x(), box[3]), std::max(high.y(), box[4]), std::max(high.z(), box[5]));
        }

        // Edges as separate line pieces.
        std::vector<float> lines;
        m_lineStart.clear();
        m_lineStart.reserve(m_mesh.edges.size() + 1);
        for (const std::vector<float>& edge : m_mesh.edges) {
            m_lineStart.push_back(static_cast<int>(lines.size() / 3));
            for (std::size_t i = 0; i + 5 < edge.size(); i += 3) {
                lines.insert(lines.end(), edge.begin() + static_cast<std::ptrdiff_t>(i),
                             edge.begin() + static_cast<std::ptrdiff_t>(i) + 6);
            }
        }
        m_lineStart.push_back(static_cast<int>(lines.size() / 3));
        m_lineVertices = static_cast<int>(lines.size() / 3);
        m_lineBuffer.bind();
        m_lineBuffer.allocate(lines.data(), static_cast<int>(lines.size() * sizeof(float)));
        m_lineBuffer.release();

        if (m_faceVertices > 0 && low.x() <= high.x()) {
            m_meshLow = low;
            m_meshHigh = high;
            m_meshCenter = (low + high) / 2.0f;
            m_meshRadius = std::max(1e-3f, (high - low).length() / 2.0f);
        }
    } else if (!m_movedRanges.empty()) {
        // Only the runs that moved go to the card again.
        std::array<float, 6> box = {m_meshLow.x(), m_meshLow.y(), m_meshLow.z(),
                                    m_meshHigh.x(), m_meshHigh.y(), m_meshHigh.z()};
        std::vector<FaceVertex> part;
        std::vector<float> lines;
        for (const MeshRange& range : m_movedRanges) {
            const std::size_t from = std::min(range.firstTriangle, triangles);
            const std::size_t to = std::min(range.firstTriangle + range.triangles, triangles);
            if (to > from && to * 3 <= static_cast<std::size_t>(m_faceVertices)) {
                part.assign((to - from) * 3, FaceVertex{});
                writeFaces(part.data(), from, from, to, box);
                m_faceBuffer.bind();
                m_faceBuffer.write(static_cast<int>(from * 3 * sizeof(FaceVertex)), part.data(),
                                   static_cast<int>(part.size() * sizeof(FaceVertex)));
                m_faceBuffer.release();
            }
            const std::size_t lastEdge = std::min(range.firstEdge + range.edges, m_mesh.edges.size());
            if (range.firstEdge < lastEdge && lastEdge < m_lineStart.size()) {
                lines.clear();
                for (std::size_t e = range.firstEdge; e < lastEdge; ++e) {
                    const std::vector<float>& edge = m_mesh.edges[e];
                    for (std::size_t i = 0; i + 5 < edge.size(); i += 3) {
                        lines.insert(lines.end(), edge.begin() + static_cast<std::ptrdiff_t>(i),
                                     edge.begin() + static_cast<std::ptrdiff_t>(i) + 6);
                    }
                }
                m_lineBuffer.bind();
                m_lineBuffer.write(m_lineStart[range.firstEdge] * 3 * static_cast<int>(sizeof(float)), lines.data(),
                                   static_cast<int>(lines.size() * sizeof(float)));
                m_lineBuffer.release();
            }
        }
        // The box only grows while something is dragged; the next whole
        // upload measures it anew.
        m_meshLow = QVector3D(box[0], box[1], box[2]);
        m_meshHigh = QVector3D(box[3], box[4], box[5]);
        m_meshCenter = (m_meshLow + m_meshHigh) / 2.0f;
        m_meshRadius = std::max(1e-3f, (m_meshHigh - m_meshLow).length() / 2.0f);
    }
    m_movedRanges.clear();

    // The selected face and the marked ones, tinted.
    std::vector<FaceVertex> tinted;
    if (m_selectedFace >= 0 || !marked.empty() || !m_moreFaces.empty()) {
        for (std::size_t t = 0; t < triangles; ++t) {
            const std::size_t face = t < m_mesh.triangleFace.size() ? m_mesh.triangleFace[t] : 0;
            const float tint = tintOf(face);
            if (tint > 0.0f) {
                add(tinted, t, face, tint);
            }
        }
    }
    m_tintVertices = static_cast<int>(tinted.size());
    m_tintBuffer.bind();
    m_tintBuffer.allocate(tinted.data(), static_cast<int>(tinted.size() * sizeof(FaceVertex)));
    m_tintBuffer.release();

    m_uploaded.meshVersion = m_meshVersion;
    m_uploaded.selectedFace = m_selectedFace;
    m_uploaded.moreFaces = m_moreFaces;
    m_uploaded.markedFaces = m_markedFaces;
    m_uploaded.markColor = m_markColor;
    m_uploaded.dark = dark;
}

void Viewport::drawWithGpu() {
    uploadMesh();

    const qreal ratio = devicePixelRatioF();
    glViewport(0, 0, static_cast<int>(width() * ratio), static_cast<int>(height() * ratio));
    const QColor background = Theme::background();
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glClearColor(background.redF(), background.greenF(), background.blueF(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (m_faceVertices == 0 && m_lineVertices == 0) {
        glDisable(GL_DEPTH_TEST);
        return;
    }

    // The same orthographic camera as the software renderer: a model point p
    // goes to v = R p and then to the pixel (cx + v.x s, cy - v.y s); a larger
    // v.z is nearer.
    const ctrl3d::view::Camera cam = camera(1.0f);
    QMatrix4x4 rotation;  // identity
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            rotation(row, column) = cam.rotation[static_cast<std::size_t>(row * 3 + column)];
        }
    }
    const float w = static_cast<float>(std::max(1, width()));
    const float h = static_cast<float>(std::max(1, height()));
    const float depthCenter = (rotation.map(m_meshCenter)).z();
    const float depthRange = m_meshRadius * 1.05f;
    QMatrix4x4 screen;  // identity
    screen(0, 0) = 2.0f * cam.scale / w;
    screen(0, 3) = 2.0f * cam.cx / w - 1.0f;
    screen(1, 1) = 2.0f * cam.scale / h;
    screen(1, 3) = 1.0f - 2.0f * cam.cy / h;
    screen(2, 2) = -1.0f / depthRange;
    screen(2, 3) = depthCenter / depthRange;
    const QMatrix4x4 transform = screen * rotation;

    QOpenGLVertexArrayObject::Binder binder(&m_vertexArray);

    // Faces, pushed back a little so the edges on them win the depth test.
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    m_faceProgram->bind();
    m_faceProgram->setUniformValue("uTransform", transform);
    m_faceProgram->setUniformValue("uRotation", rotation);
    const int stride = static_cast<int>(sizeof(FaceVertex));
    const int position = m_faceProgram->attributeLocation("aPosition");
    const int darkColor = m_faceProgram->attributeLocation("aDark");
    const int lightColor = m_faceProgram->attributeLocation("aLight");
    const auto drawFaces = [&](QOpenGLBuffer& buffer, int count) {
        buffer.bind();
        m_faceProgram->enableAttributeArray(position);
        m_faceProgram->setAttributeBuffer(position, GL_FLOAT, 0, 3, stride);
        glEnableVertexAttribArray(static_cast<GLuint>(darkColor));
        glVertexAttribPointer(static_cast<GLuint>(darkColor), 4, GL_UNSIGNED_BYTE, GL_TRUE, stride,
                              reinterpret_cast<const void*>(offsetof(FaceVertex, dark)));
        glEnableVertexAttribArray(static_cast<GLuint>(lightColor));
        glVertexAttribPointer(static_cast<GLuint>(lightColor), 4, GL_UNSIGNED_BYTE, GL_TRUE, stride,
                              reinterpret_cast<const void*>(offsetof(FaceVertex, light)));
        glDrawArrays(GL_TRIANGLES, 0, count);
        m_faceProgram->disableAttributeArray(position);
        glDisableVertexAttribArray(static_cast<GLuint>(darkColor));
        glDisableVertexAttribArray(static_cast<GLuint>(lightColor));
        buffer.release();
    };
    m_faceProgram->setUniformValue("uPass", 0);
    drawFaces(m_faceBuffer, m_faceVertices);
    if (m_tintVertices > 0) {
        // The selected faces once more, a hair nearer than the body's own.
        glPolygonOffset(0.5f, 0.5f);
        drawFaces(m_tintBuffer, m_tintVertices);
    }
    if (m_seeThrough) {
        // See-through parts over the solid ones: blended, not hiding what lies behind them.
        glPolygonOffset(1.0f, 1.0f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        m_faceProgram->setUniformValue("uPass", 1);
        drawFaces(m_faceBuffer, m_faceVertices);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        m_faceProgram->setUniformValue("uPass", 0);
    }
    m_faceProgram->release();
    glDisable(GL_POLYGON_OFFSET_FILL);

    // Edges; the card hides the ones behind faces.
    if (m_lineVertices > 0) {
        m_lineProgram->bind();
        m_lineProgram->setUniformValue("uTransform", transform);
        m_lineProgram->setUniformValue(
            "uColor", Theme::mode() == Theme::Mode::Dark ? QColor(0, 0, 0) : QColor(0x15, 0x15, 0x15));
        m_lineBuffer.bind();
        const int linePosition = m_lineProgram->attributeLocation("aPosition");
        m_lineProgram->enableAttributeArray(linePosition);
        m_lineProgram->setAttributeBuffer(linePosition, GL_FLOAT, 0, 3, 3 * static_cast<int>(sizeof(float)));
        glLineWidth(static_cast<float>(1.4 * ratio));
        glDrawArrays(GL_LINES, 0, m_lineVertices);
        m_lineProgram->disableAttributeArray(linePosition);
        m_lineBuffer.release();
        m_lineProgram->release();
    }
    glDisable(GL_DEPTH_TEST);
}

// Tells the status bar what draws the model and how heavy it is. The text
// changes at most twice a second so it stays readable.
void Viewport::reportRenderInfo(double frameMs) {
    if (m_infoClock.isValid() && m_infoClock.elapsed() < 500 && !m_renderInfo.isEmpty()) {
        return;
    }
    m_infoClock.restart();
    const double triangles = static_cast<double>(m_mesh.indices.size() / 3);
    const QString count = triangles >= 1e6   ? tr("%1 M triangles").arg(triangles / 1e6, 0, 'f', 1)
                          : triangles >= 1e3 ? tr("%1 k triangles").arg(triangles / 1e3, 0, 'f', 0)
                                             : tr("%1 triangles").arg(triangles, 0, 'f', 0);
    QString text;
    if (m_gpu) {
        // Memory our own buffers take on the card.
        const double megabytes =
            (static_cast<double>(m_faceVertices) * sizeof(FaceVertex) +
             static_cast<double>(m_lineVertices) * 3.0 * sizeof(float)) / (1024.0 * 1024.0);
        text = tr("GPU: %1 · %2 · %3 MB · %4 ms/frame")
                   .arg(m_gpuName.isEmpty() ? tr("unknown") : m_gpuName, count)
                   .arg(megabytes, 0, 'f', megabytes < 10.0 ? 1 : 0)
                   .arg(frameMs, 0, 'f', 1);
    } else {
        text = tr("Drawing: processor (no GPU) · %1 · %2 ms/frame").arg(count).arg(frameMs, 0, 'f', 1);
    }
    if (text != m_renderInfo) {
        m_renderInfo = text;
        emit renderInfoChanged(text);
    }
}

void Viewport::paintGL() {
    QElapsedTimer frameClock;
    frameClock.start();
    QPainter painter(this);
    if (m_gpu) {
        painter.beginNativePainting();
        drawWithGpu();
        glFinish();  // so the time below covers the card's work, not just the calls
        painter.endNativePainting();
        reportRenderInfo(static_cast<double>(frameClock.nsecsElapsed()) / 1e6);
    } else {
        if (m_frameDirty || m_image.size() != size()) {
            renderFrame();
            m_frameDirty = false;
            reportRenderInfo(static_cast<double>(frameClock.nsecsElapsed()) / 1e6);
        }
        if (!m_image.isNull()) {
            painter.drawImage(0, 0, m_image);
        } else {
            painter.fillRect(rect(), Theme::background());
        }
    }
    painter.setRenderHint(QPainter::Antialiasing);

    // Model edges of the software picture, antialiased.
    painter.setPen(QPen(Theme::mode() == Theme::Mode::Dark ? QColor(0, 0, 0) : QColor(0x15, 0x15, 0x15),
                        1.3, Qt::SolidLine, Qt::RoundCap));
    for (std::size_t i = 0; i + 3 < m_edgeLines.size(); i += 4) {
        painter.drawLine(QLineF(m_edgeLines[i], m_edgeLines[i + 1], m_edgeLines[i + 2],
                                m_edgeLines[i + 3]));
    }

    drawPlanes(painter);
    drawSelectedEdges(painter);
    drawSketches(painter);
    drawPreview(painter);
    drawMeasurements(painter);
    drawRoutePreview(painter);
    drawDeformedShape(painter);
    if (m_pointPicking && m_measureHover) {
        drawMeasureTarget(painter, *m_measureHover);
    }
    drawTriad(painter);
}

void Viewport::drawPlanes(QPainter& painter) const {
    struct Plane {
        QVector3D u, v;
        QString label;
    };
    const Plane planes[] = {
        {{1, 0, 0}, {0, 1, 0}, tr("Front Plane")},
        {{1, 0, 0}, {0, 0, 1}, tr("Top Plane")},
        {{0, 0, 1}, {0, 1, 0}, tr("Right Plane")},
    };

    // With a body or a sketch on screen the planes step back.
    const bool quiet = !m_mesh.empty() || m_inSketch;
    QColor color = Theme::disabled();
    color.setAlpha(quiet ? 90 : 255);
    painter.setPen(QPen(color, 1.0));
    painter.setBrush(Qt::NoBrush);

    for (const Plane& plane : planes) {
        if (!m_planesVisible) {
            break;
        }
        const QVector3D a = (-plane.u - plane.v) * kPlaneSize;
        const QVector3D b = (plane.u - plane.v) * kPlaneSize;
        const QVector3D c = (plane.u + plane.v) * kPlaneSize;
        const QVector3D d = (-plane.u + plane.v) * kPlaneSize;
        QPolygonF outline;
        outline << project(a) << project(b) << project(c) << project(d);
        painter.drawPolygon(outline);
        if (!quiet) {
            painter.drawText(project(d) + QPointF(4, -4), plane.label);
        }
    }

    // Reference planes: a dashed square about their own origin.
    QPen dashed(color, 1.0, Qt::DashLine);
    painter.setPen(dashed);
    for (const ctrl3d::core::SketchFrame& frame : m_referencePlanes) {
        const auto vector = [](const std::array<double, 3>& v) {
            return QVector3D(static_cast<float>(v[0]), static_cast<float>(v[1]),
                             static_cast<float>(v[2]));
        };
        const QVector3D o = vector(frame.origin), u = vector(frame.x) * kPlaneSize,
                        v = vector(frame.y) * kPlaneSize;
        QPolygonF outline;
        outline << project(o - u - v) << project(o + u - v) << project(o + u + v)
                << project(o - u + v);
        painter.drawPolygon(outline);
    }

    painter.setPen(QPen(Theme::foreground(), 1.5));
    const QPointF origin = project({0, 0, 0});
    painter.drawLine(origin - QPointF(6, 0), origin + QPointF(6, 0));
    painter.drawLine(origin - QPointF(0, 6), origin + QPointF(0, 6));
}

void Viewport::drawSketches(QPainter& painter) {
    m_dimensionRects.clear();
    painter.setBrush(Qt::NoBrush);

    for (std::size_t i = 0; i < m_sketches.size(); ++i) {
        const Sketch& sketch = m_sketches[i];
        const bool active = static_cast<int>(i) == m_activeSketch;
        if (!active && m_inSketch) {
            continue;  // while sketching, only the edited sketch is shown
        }
        const bool highlighted =
            std::find(m_highlighted.begin(), m_highlighted.end(), static_cast<int>(i)) !=
            m_highlighted.end();
        const PlaneFrame frame = frameOf(sketch);
        QPen normalPen(Theme::disabled(), 1.2);
        if (active) {
            normalPen = QPen(kSketchColor, 2.0);
        } else if (highlighted) {
            normalPen = QPen(kSelectionColor, 2.5);
        }
        const QPen selectedPen(kSelectionColor, 3.5);
        // In the sketch being edited, what can no longer move is drawn in the
        // colour of the text; what still can stays blue.
        const QPen definedPen(Theme::foreground(), 2.0);
        const auto held = [&](const std::vector<bool>& flags, std::size_t index) {
            return active && index < flags.size() && flags[index];
        };
        const auto isSelected = [this](Entity::Kind kind, int index) {
            return (m_entity.kind == kind && m_entity.index == index) ||
                   (m_entity2.kind == kind && m_entity2.index == index);
        };

        for (std::size_t l = 0; l < sketch.lines.size(); ++l) {
            const bool selected = active && isSelected(Entity::Kind::Line, static_cast<int>(l));
            QPen pen = selected ? selectedPen
                       : held(m_sketchState.lines, l) ? definedPen : normalPen;
            if (sketch.lines[l].construction) {
                pen.setStyle(Qt::DashDotLine);
                pen.setWidthF(std::max(1.0, pen.widthF() - 1.0));
            }
            painter.setPen(pen);
            painter.drawLine(projectSketch(frame, sketch.lines[l].a),
                             projectSketch(frame, sketch.lines[l].b));
        }
        for (std::size_t c = 0; c < sketch.circles.size(); ++c) {
            const SketchCircle& circle = sketch.circles[c];
            const bool selected = active && isSelected(Entity::Kind::Circle, static_cast<int>(c));
            painter.setPen(selected ? selectedPen
                           : held(m_sketchState.circles, c) ? definedPen : normalPen);
            QPolygonF polygon;
            for (int step = 0; step < 96; ++step) {
                const double angle = step * 2.0 * kPi / 96.0;
                polygon << projectSketch(frame,
                                         {circle.center.x + circle.radius * std::cos(angle),
                                          circle.center.y + circle.radius * std::sin(angle)});
            }
            painter.drawPolygon(polygon);
        }
        for (std::size_t a = 0; a < sketch.arcs.size(); ++a) {
            const bool selected = active && isSelected(Entity::Kind::Arc, static_cast<int>(a));
            painter.setPen(selected ? selectedPen
                           : held(m_sketchState.arcs, a) ? definedPen : normalPen);
            QPolygonF polyline;
            for (const Point2& point : arcPoints(sketch.arcs[a])) {
                polyline << projectSketch(frame, point);
            }
            painter.drawPolyline(polyline);
        }

        if (!active) {
            continue;
        }
        // Points of the edited sketch, then its dimensions.
        // Dark where the line, circle or arc they belong to is held.
        painter.setPen(Qt::NoPen);
        const auto dot = [&](const std::vector<bool>& flags, std::size_t index) {
            painter.setBrush(held(flags, index) ? Theme::foreground() : kSketchColor);
        };
        for (std::size_t l = 0; l < sketch.lines.size(); ++l) {
            dot(m_sketchState.lines, l);
            painter.drawEllipse(projectSketch(frame, sketch.lines[l].a), 2.5, 2.5);
            painter.drawEllipse(projectSketch(frame, sketch.lines[l].b), 2.5, 2.5);
        }
        for (std::size_t c = 0; c < sketch.circles.size(); ++c) {
            dot(m_sketchState.circles, c);
            painter.drawEllipse(projectSketch(frame, sketch.circles[c].center), 2.5, 2.5);
        }
        for (std::size_t a = 0; a < sketch.arcs.size(); ++a) {
            dot(m_sketchState.arcs, a);
            painter.drawEllipse(projectSketch(frame, sketch.arcs[a].center), 2.5, 2.5);
            painter.drawEllipse(projectSketch(frame, sketch.arcs[a].a), 2.5, 2.5);
            painter.drawEllipse(projectSketch(frame, sketch.arcs[a].b), 2.5, 2.5);
        }
        painter.setBrush(Qt::NoBrush);
        // Points of the model that can be snapped to and dimensioned from.
        painter.setPen(QPen(kDimensionColor, 1.0));
        for (const Point2& p : m_modelPoints) {
            const QPointF screen = projectSketch(frame, p);
            painter.drawRect(QRectF(screen.x() - 2.5, screen.y() - 2.5, 5.0, 5.0));
        }
        drawRelations(painter, frame, sketch);

        m_dimensionRects.assign(sketch.constraints.size(), QRectF());
        for (std::size_t c = 0; c < sketch.constraints.size(); ++c) {
            if (!sketch.constraints[c].isDimension()) {
                continue;
            }
            const bool selected = m_entity.kind == Entity::Kind::Dimension &&
                                  m_entity.index == static_cast<int>(c);
            drawDimension(painter, frame, sketch, sketch.constraints[c], selected,
                          &m_dimensionRects[c]);
        }
    }
}

void Viewport::drawDimension(QPainter& painter, const PlaneFrame& frame, const Sketch& sketch,
                             const SketchConstraint& dimension, bool highlighted,
                             QRectF* textRect) const {
    QColor color = Theme::mode() == Theme::Mode::Dark ? QColor(0xBB, 0xBB, 0xBB) : kDimensionColor;
    if (highlighted) {
        color = kSelectionColor;
    }
    painter.setPen(QPen(color, 1.0));
    painter.setBrush(color);
    const auto at = [&](const Point2& p) { return projectSketch(frame, p); };

    // A driven dimension shows what the geometry measures, in brackets.
    const double shown = dimension.driven ? ctrl3d::core::measure(sketch, dimension) : dimension.value;
    if (dimension.driven && !highlighted) {
        color.setAlpha(150);
        painter.setPen(QPen(color, 1.0));
        painter.setBrush(color);
    }
    QPointF textAt;
    QString text = formatValue(shown);
    switch (dimension.type) {
        case ConstraintType::Length: {
            if (dimension.entity < 0 || dimension.entity >= static_cast<int>(sketch.lines.size())) {
                return;
            }
            const SketchLine& line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
            const double dx = line.b.x - line.a.x, dy = line.b.y - line.a.y;
            const double length = std::max(std::hypot(dx, dy), 1e-12);
            const double nx = -dy / length, ny = dx / length;
            const double offset = (dimension.label.x - line.a.x) * nx + (dimension.label.y - line.a.y) * ny;
            const Point2 a = {line.a.x + nx * offset, line.a.y + ny * offset};
            const Point2 b = {line.b.x + nx * offset, line.b.y + ny * offset};
            painter.drawLine(at(line.a), at(a));
            painter.drawLine(at(line.b), at(b));
            painter.drawLine(at(a), at(b));
            drawArrow(painter, at(a), at(b));
            drawArrow(painter, at(b), at(a));
            textAt = at({(a.x + b.x) / 2.0, (a.y + b.y) / 2.0});
            break;
        }
        case ConstraintType::Diameter: {
            if (dimension.entity < 0 || dimension.entity >= static_cast<int>(sketch.circles.size())) {
                return;
            }
            const SketchCircle& circle = sketch.circles[static_cast<std::size_t>(dimension.entity)];
            double ux = dimension.label.x - circle.center.x, uy = dimension.label.y - circle.center.y;
            const double length = std::hypot(ux, uy);
            if (length < 1e-9) {
                ux = 1.0;
                uy = 0.0;
            } else {
                ux /= length;
                uy /= length;
            }
            const Point2 nearSide = {circle.center.x + ux * circle.radius,
                                     circle.center.y + uy * circle.radius};
            const Point2 farSide = {circle.center.x - ux * circle.radius,
                                    circle.center.y - uy * circle.radius};
            const Point2 end = length > circle.radius ? dimension.label : nearSide;
            painter.drawLine(at(farSide), at(end));
            drawArrow(painter, at(farSide), at(nearSide));
            drawArrow(painter, at(nearSide), at(farSide));
            textAt = at(dimension.label);
            text = QStringLiteral("Ø") + text;
            break;
        }
        case ConstraintType::DistanceX:
        case ConstraintType::DistanceY: {
            const Point2 p = ctrl3d::core::pointOf(sketch, dimension.a);
            const Point2 q = ctrl3d::core::pointOf(sketch, dimension.b);
            const bool horizontal = dimension.type == ConstraintType::DistanceX;
            const Point2 a = horizontal ? Point2{p.x, dimension.label.y} : Point2{dimension.label.x, p.y};
            const Point2 b = horizontal ? Point2{q.x, dimension.label.y} : Point2{dimension.label.x, q.y};
            painter.drawLine(at(p), at(a));
            painter.drawLine(at(q), at(b));
            painter.drawLine(at(a), at(b));
            drawArrow(painter, at(a), at(b));
            drawArrow(painter, at(b), at(a));
            textAt = at({(a.x + b.x) / 2.0, (a.y + b.y) / 2.0});
            break;
        }
        case ConstraintType::Distance:
        case ConstraintType::EdgeDistance:
        case ConstraintType::LineDistance: {
            // From p to q, the dimension line parallel to them through the text.
            Point2 p = ctrl3d::core::pointOf(sketch, dimension.a);
            Point2 q = ctrl3d::core::pointOf(sketch, dimension.b);
            if (dimension.type != ConstraintType::Distance) {
                SketchLine line;
                if (dimension.type == ConstraintType::EdgeDistance) {
                    line = {dimension.b.at,
                            {dimension.b.at.x + dimension.axis.x, dimension.b.at.y + dimension.axis.y}};
                } else if (dimension.entity >= 0 &&
                           dimension.entity < static_cast<int>(sketch.lines.size())) {
                    line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
                } else {
                    return;
                }
                // q is the foot of p on the line, which is drawn on to there.
                const double ux = line.b.x - line.a.x, uy = line.b.y - line.a.y;
                const double squared = std::max(ux * ux + uy * uy, 1e-18);
                const double t = ((p.x - line.a.x) * ux + (p.y - line.a.y) * uy) / squared;
                q = {line.a.x + ux * t, line.a.y + uy * t};
                if (t < 0.0 || t > 1.0) {
                    painter.setPen(QPen(color, 1.0, Qt::DashLine));
                    painter.drawLine(at(t < 0.0 ? line.a : line.b), at(q));
                    painter.setPen(QPen(color, 1.0));
                }
            }
            const double dx = q.x - p.x, dy = q.y - p.y;
            const double length = std::max(std::hypot(dx, dy), 1e-12);
            const double nx = -dy / length, ny = dx / length;
            const double offset = (dimension.label.x - p.x) * nx + (dimension.label.y - p.y) * ny;
            const Point2 a = {p.x + nx * offset, p.y + ny * offset};
            const Point2 b = {q.x + nx * offset, q.y + ny * offset};
            painter.drawLine(at(p), at(a));
            painter.drawLine(at(q), at(b));
            painter.drawLine(at(a), at(b));
            drawArrow(painter, at(a), at(b));
            drawArrow(painter, at(b), at(a));
            textAt = at({(a.x + b.x) / 2.0, (a.y + b.y) / 2.0});
            break;
        }
        case ConstraintType::Angle:
        case ConstraintType::EdgeAngle: {
            SketchLine firstLine, secondLine;
            if (!ctrl3d::core::angleLines(sketch, dimension, firstLine, secondLine)) {
                return;
            }
            const auto meet = ctrl3d::core::lineIntersection(firstLine, secondLine);
            if (!meet) {
                return;
            }
            const SketchLine* lines[2] = {&firstLine, &secondLine};
            const double radius =
                std::max(std::hypot(dimension.label.x - meet->x, dimension.label.y - meet->y), 1e-6);
            double angles[2] = {0.0, 0.0};
            for (int i = 0; i < 2; ++i) {
                const double sign = (dimension.sector & (1 << i)) != 0 ? -1.0 : 1.0;
                const double ux = sign * (lines[i]->b.x - lines[i]->a.x);
                const double uy = sign * (lines[i]->b.y - lines[i]->a.y);
                angles[i] = std::atan2(uy, ux);
                // Where the arc meets this line; the line is drawn on to there.
                const Point2 end = {meet->x + radius * std::cos(angles[i]),
                                    meet->y + radius * std::sin(angles[i])};
                const double lx = lines[i]->b.x - lines[i]->a.x, ly = lines[i]->b.y - lines[i]->a.y;
                const double t = ((end.x - lines[i]->a.x) * lx + (end.y - lines[i]->a.y) * ly) /
                                 std::max(lx * lx + ly * ly, 1e-18);
                if (t < 0.0 || t > 1.0) {
                    painter.setPen(QPen(color, 1.0, Qt::DashLine));
                    painter.drawLine(at(t < 0.0 ? lines[i]->a : lines[i]->b), at(end));
                    painter.setPen(QPen(color, 1.0));
                }
            }
            double sweep = angles[1] - angles[0];
            while (sweep > kPi) sweep -= 2.0 * kPi;
            while (sweep < -kPi) sweep += 2.0 * kPi;
            const std::vector<Point2> points = arcPoints(*meet, radius, angles[0], sweep);
            QPolygonF polyline;
            for (const Point2& point : points) {
                polyline << at(point);
            }
            painter.setBrush(Qt::NoBrush);
            painter.drawPolyline(polyline);
            painter.setBrush(color);
            if (polyline.size() >= 2) {
                drawArrow(painter, polyline.front(), polyline[1]);
                drawArrow(painter, polyline.back(), polyline[polyline.size() - 2]);
            }
            textAt = at(dimension.label);
            text = QString::number(std::round(shown * 100.0) / 100.0, 'g', 10) + QStringLiteral("°");
            break;
        }
        case ConstraintType::Radius: {
            if (dimension.entity < 0 || dimension.entity >= static_cast<int>(sketch.arcs.size())) {
                return;
            }
            const SketchArc& arc = sketch.arcs[static_cast<std::size_t>(dimension.entity)];
            const double radius = ctrl3d::core::radiusOf(arc);
            double ux = dimension.label.x - arc.center.x, uy = dimension.label.y - arc.center.y;
            const double length = std::hypot(ux, uy);
            if (length < 1e-9) {
                ux = 1.0;
                uy = 0.0;
            } else {
                ux /= length;
                uy /= length;
            }
            const Point2 rim = {arc.center.x + ux * radius, arc.center.y + uy * radius};
            painter.drawLine(at(arc.center), at(length > radius ? dimension.label : rim));
            drawArrow(painter, at(rim), at(arc.center));
            textAt = at(dimension.label);
            text = QStringLiteral("R") + text;
            break;
        }
        default:
            return;
    }

    if (dimension.driven) {
        text = QStringLiteral("(") + text + QStringLiteral(")");
    }
    // The value sits on a small plate of the background colour.
    const QFont normalFont = painter.font();
    QFont font = normalFont;
    font.setPointSizeF(font.pointSizeF() + 1.0);
    painter.setFont(font);
    QRectF box = painter.fontMetrics().boundingRect(text);
    box.adjust(-5, -3, 5, 3);
    box.moveCenter(textAt);
    painter.setPen(Qt::NoPen);
    painter.setBrush(Theme::background());
    painter.drawRoundedRect(box, 3, 3);
    painter.setPen(color);
    painter.drawText(box, Qt::AlignCenter, text);
    painter.setFont(normalFont);
    painter.setBrush(Qt::NoBrush);
    if (textRect != nullptr) {
        *textRect = box;
    }
}

void Viewport::drawPreview(QPainter& painter) {
    if (!m_inSketch) {
        return;
    }
    const Sketch* sketch = activeSketch();

    // What the dimension tool picked first stays marked.
    if (m_dimensionFirst && sketch != nullptr && m_tool == SketchTool::Dimension) {
        painter.setPen(QPen(kSelectionColor, 3.0));
        painter.setBrush(Qt::NoBrush);
        const DimensionPick& pick = *m_dimensionFirst;
        const std::size_t index = static_cast<std::size_t>(std::max(pick.index, 0));
        switch (pick.kind) {
            case DimensionPick::Kind::Point:
                painter.setPen(QPen(kSelectionColor, 2.0));
                painter.drawEllipse(
                    projectSketch(m_sketchFrame, ctrl3d::core::pointOf(*sketch, pick.point)), 6.0, 6.0);
                break;
            case DimensionPick::Kind::Line:
                if (index < sketch->lines.size()) {
                    painter.drawLine(projectSketch(m_sketchFrame, sketch->lines[index].a),
                                     projectSketch(m_sketchFrame, sketch->lines[index].b));
                }
                break;
            case DimensionPick::Kind::Circle:
                if (index < sketch->circles.size()) {
                    const SketchCircle& circle = sketch->circles[index];
                    QPolygonF polygon;
                    for (const Point2& point : arcPoints(circle.center, circle.radius, 0.0, 2.0 * kPi)) {
                        polygon << projectSketch(m_sketchFrame, point);
                    }
                    painter.drawPolyline(polygon);
                }
                break;
            case DimensionPick::Kind::Arc:
                if (index < sketch->arcs.size()) {
                    QPolygonF polyline;
                    for (const Point2& point : arcPoints(sketch->arcs[index])) {
                        polyline << projectSketch(m_sketchFrame, point);
                    }
                    painter.drawPolyline(polyline);
                }
                break;
            case DimensionPick::Kind::Edge:
                painter.drawLine(projectSketch(m_sketchFrame, pick.edge.a),
                                 projectSketch(m_sketchFrame, pick.edge.b));
                break;
        }
    }
    // The edge of the model the dimension tool would take.
    if (m_tool == SketchTool::Dimension && m_hoverModelLine >= 0 &&
        m_hoverModelLine < static_cast<int>(m_modelLines.size())) {
        const SketchLine& edge = m_modelLines[static_cast<std::size_t>(m_hoverModelLine)];
        painter.setPen(QPen(kSelectionColor, 2.5, Qt::DashLine));
        painter.drawLine(projectSketch(m_sketchFrame, edge.a), projectSketch(m_sketchFrame, edge.b));
    }
    // A dimension being placed follows the cursor.
    if (m_pendingDimension && m_rawCursor && sketch != nullptr) {
        SketchConstraint preview = *m_pendingDimension;
        settleDimension(*sketch, preview, *m_rawCursor);
        preview.value = ctrl3d::core::measure(*sketch, preview);
        drawDimension(painter, m_sketchFrame, *sketch, preview, true, nullptr);
        return;
    }

    if (!m_cursor || m_tool == SketchTool::None || m_tool == SketchTool::Dimension ||
        m_tool == SketchTool::Trim) {
        return;
    }
    const QPointF cursor = projectSketch(m_sketchFrame, *m_cursor);

    if (m_anchor) {
        painter.setPen(QPen(kSketchColor, 1.5));
        painter.setBrush(Qt::NoBrush);
        const QPointF anchor = projectSketch(m_sketchFrame, *m_anchor);
        QString size;
        switch (m_tool) {
            case SketchTool::Line:
                painter.drawLine(anchor, cursor);
                size = formatValue(std::hypot(m_cursor->x - m_anchor->x, m_cursor->y - m_anchor->y));
                if (m_inference == 1) {
                    size += tr("  horizontal");
                } else if (m_inference == 2) {
                    size += tr("  vertical");
                }
                break;
            case SketchTool::Rectangle: {
                QPolygonF polygon;
                polygon << anchor << projectSketch(m_sketchFrame, {m_cursor->x, m_anchor->y})
                        << cursor << projectSketch(m_sketchFrame, {m_anchor->x, m_cursor->y});
                painter.drawPolygon(polygon);
                size = QStringLiteral("%1 × %2").arg(formatValue(std::abs(m_cursor->x - m_anchor->x)),
                                                     formatValue(std::abs(m_cursor->y - m_anchor->y)));
                break;
            }
            case SketchTool::Circle: {
                const double radius = std::hypot(m_cursor->x - m_anchor->x, m_cursor->y - m_anchor->y);
                QPolygonF polygon;
                for (int step = 0; step < 96; ++step) {
                    const double angle = step * 2.0 * kPi / 96.0;
                    polygon << projectSketch(m_sketchFrame,
                                             {m_anchor->x + radius * std::cos(angle),
                                              m_anchor->y + radius * std::sin(angle)});
                }
                painter.drawPolygon(polygon);
                size = QStringLiteral("Ø") + formatValue(radius * 2.0);
                break;
            }
            case SketchTool::Arc: {
                const Point2 from = m_arcStart ? *m_arcStart : *m_cursor;
                const double radius = std::hypot(from.x - m_anchor->x, from.y - m_anchor->y);
                painter.setPen(QPen(kSketchColor, 1.0, Qt::DashLine));
                painter.drawLine(anchor, projectSketch(m_sketchFrame, from));
                if (m_arcStart) {
                    const double start =
                        std::atan2(m_arcStart->y - m_anchor->y, m_arcStart->x - m_anchor->x);
                    QPolygonF polyline;
                    for (const Point2& point : arcPoints(*m_anchor, radius, start, m_arcSweep)) {
                        polyline << projectSketch(m_sketchFrame, point);
                    }
                    painter.drawLine(anchor, polyline.last());
                    painter.setPen(QPen(kSketchColor, 1.5));
                    painter.drawPolyline(polyline);
                    size = QStringLiteral("R%1  %2°").arg(
                        formatValue(radius),
                        QString::number(std::abs(m_arcSweep) * 180.0 / kPi, 'f', 1));
                } else {
                    size = QStringLiteral("R") + formatValue(radius);
                }
                break;
            }
            case SketchTool::Slot: {
                // The axis, and once it is set the outline at the width the cursor gives.
                const Point2 end = m_arcStart ? *m_arcStart : *m_cursor;
                painter.setPen(QPen(kSketchColor, 1.0, Qt::DashLine));
                painter.drawLine(anchor, projectSketch(m_sketchFrame, end));
                if (m_arcStart) {
                    const double ux = end.x - m_anchor->x, uy = end.y - m_anchor->y;
                    const double length = std::hypot(ux, uy);
                    const double radius =
                        std::abs((m_cursor->x - m_anchor->x) * -uy + (m_cursor->y - m_anchor->y) * ux) /
                        std::max(length, 1e-12);
                    const double along = std::atan2(uy, ux);
                    QPolygonF outline;
                    for (int step = 0; step <= 24; ++step) {  // round the far end
                        const double angle = along - kPi / 2.0 + step * kPi / 24.0;
                        outline << projectSketch(m_sketchFrame, {end.x + radius * std::cos(angle),
                                                                 end.y + radius * std::sin(angle)});
                    }
                    for (int step = 0; step <= 24; ++step) {  // and back round the near end
                        const double angle = along + kPi / 2.0 + step * kPi / 24.0;
                        outline << projectSketch(m_sketchFrame,
                                                 {m_anchor->x + radius * std::cos(angle),
                                                  m_anchor->y + radius * std::sin(angle)});
                    }
                    painter.setPen(QPen(kSketchColor, 1.5));
                    painter.drawPolygon(outline);
                    size = QStringLiteral("%1 × %2").arg(formatValue(length + 2.0 * radius),
                                                         formatValue(2.0 * radius));
                } else {
                    size = formatValue(std::hypot(end.x - m_anchor->x, end.y - m_anchor->y));
                }
                break;
            }
            case SketchTool::Dimension:
            case SketchTool::Trim:
            case SketchTool::None:
                break;
        }
        if (!size.isEmpty()) {
            painter.setPen(Theme::foreground());
            painter.drawText(cursor + QPointF(14, -10), size);
        }
    }

    // Faint lines to the points the cursor is level with.
    if (m_guideAbove || m_guideBeside) {
        QColor faint = kSelectionColor;
        faint.setAlpha(120);
        painter.setPen(QPen(faint, 1.0, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        for (const auto& guide : {m_guideAbove, m_guideBeside}) {
            if (!guide) {
                continue;
            }
            // From the point, through the cursor and a little beyond.
            const QPointF from = projectSketch(m_sketchFrame, *guide);
            const QPointF along = cursor - from;
            const double size = std::hypot(along.x(), along.y());
            if (size > 1.0) {
                painter.drawLine(from, cursor + along / size * 24.0);
                painter.drawEllipse(from, 3.5, 3.5);
            }
        }
    }

    // A ring shows that the cursor sits exactly on an existing point.
    if (m_snappedToPoint) {
        painter.setPen(QPen(kSelectionColor, 2.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(cursor, 6.0, 6.0);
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
        if (m_selectedCorner && edge == m_selectedEdges.back() && !m_selectedEdges.empty()) {
            continue;  // the corner is what was clicked
        }
        painter.drawPolyline(polyline);
    }
    if (m_selectedCorner && !m_selectedEdges.empty()) {
        painter.setBrush(kSelectionColor);
        painter.drawEllipse(project(*m_selectedCorner), 4.0, 4.0);
        painter.setBrush(Qt::NoBrush);
    }
}

// The view cube in the corner: a small cube that turns with the model, each side named for
// the view it gives. A click on a side shows that view. The axes start at its far corner.
namespace {
struct CubeSide {
    QVector3D normal;
    const char* label;
    Viewport::StandardView view;
};
const CubeSide kCubeSides[] = {{{0, 0, 1}, QT_TRANSLATE_NOOP("Viewport", "Front"), Viewport::StandardView::Front},
                               {{0, 0, -1}, QT_TRANSLATE_NOOP("Viewport", "Back"), Viewport::StandardView::Back},
                               {{-1, 0, 0}, QT_TRANSLATE_NOOP("Viewport", "Left"), Viewport::StandardView::Left},
                               {{1, 0, 0}, QT_TRANSLATE_NOOP("Viewport", "Right"), Viewport::StandardView::Right},
                               {{0, 1, 0}, QT_TRANSLATE_NOOP("Viewport", "Top"), Viewport::StandardView::Top},
                               {{0, -1, 0}, QT_TRANSLATE_NOOP("Viewport", "Bottom"), Viewport::StandardView::Bottom}};
const float kCubeHalf = 24.0f;
}  // namespace

// The middle of the view cube: in the corner chosen in the settings, clear of the bars there.
QPointF Viewport::cubeBase() const {
    const bool right = m_cubeCorner == 1 || m_cubeCorner == 3;
    const bool top = m_cubeCorner == 2 || m_cubeCorner == 3;
    return QPointF(right ? width() - 70 : 64, top ? 72 : height() - 66);
}

// The outline of one side of the view cube on the screen; empty when it faces away.
QPolygonF Viewport::cubeSide(int side) const {
    if (m_cubeCorner == 4) {
        return {};
    }
    const QPointF base = cubeBase();
    const QVector3D n = kCubeSides[side].normal;
    if (m_rotation.rotatedVector(n).z() <= 0.02f) {
        return {};
    }
    // Two directions in the side, square to its normal.
    const QVector3D u = std::abs(n.y()) > 0.5f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
    const QVector3D w = QVector3D::crossProduct(n, u);
    QPolygonF outline;
    for (const auto& [a, b] : {std::pair{-1.0f, -1.0f}, std::pair{1.0f, -1.0f}, std::pair{1.0f, 1.0f}, std::pair{-1.0f, 1.0f}}) {
        const QVector3D v = m_rotation.rotatedVector((n + u * a + w * b) * kCubeHalf);
        outline << base + QPointF(v.x(), -v.y());
    }
    return outline;
}

// Which side of the view cube is under a point: its index, or -1.
int Viewport::cubeSideAt(const QPointF& pos) const {
    for (int side = 0; side < 6; ++side) {
        const QPolygonF outline = cubeSide(side);
        if (!outline.isEmpty() && outline.containsPoint(pos, Qt::OddEvenFill)) {
            return side;
        }
    }
    return -1;
}

// A corner of the view cube (0-7: bit 0 is +X, bit 1 +Y, bit 2 +Z) on the screen, when it can be seen.
std::optional<QPointF> Viewport::cubeCorner(int corner) const {
    if (m_cubeCorner == 4) {
        return std::nullopt;
    }
    const QVector3D at((corner & 1) != 0 ? 1.0f : -1.0f, (corner & 2) != 0 ? 1.0f : -1.0f, (corner & 4) != 0 ? 1.0f : -1.0f);
    // Seen when one of the three sides that meet in it is.
    bool seen = false;
    for (const QVector3D& normal : {QVector3D(at.x(), 0, 0), QVector3D(0, at.y(), 0), QVector3D(0, 0, at.z())}) {
        seen = seen || m_rotation.rotatedVector(normal).z() > 0.02f;
    }
    if (!seen) {
        return std::nullopt;
    }
    const QVector3D v = m_rotation.rotatedVector(at * kCubeHalf);
    return cubeBase() + QPointF(v.x(), -v.y());
}

int Viewport::cubeCornerAt(const QPointF& pos) const {
    for (int corner = 0; corner < 8; ++corner) {
        const auto at = cubeCorner(corner);
        if (at && std::hypot(at->x() - pos.x(), at->y() - pos.y()) < 7.0) {
            return corner;
        }
    }
    return -1;
}

void Viewport::drawTriad(QPainter& painter) const {
    if (m_cubeCorner == 4) {
        return;
    }
    const QPointF base = cubeBase();
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    // The axes, from the corner where all three are least: drawn first, the cube covers their start.
    const struct {
        QVector3D axis;
        const char* label;
    } axes[] = {{{1, 0, 0}, "X"}, {{0, 1, 0}, "Y"}, {{0, 0, 1}, "Z"}};
    const QVector3D corner = m_rotation.rotatedVector(QVector3D(-1, -1, -1) * kCubeHalf);
    const QPointF from = base + QPointF(corner.x(), -corner.y());
    painter.setPen(QPen(Theme::foreground(), 1.5));
    for (const auto& item : axes) {
        const QVector3D v = m_rotation.rotatedVector(item.axis);
        const float length = 2.0f * kCubeHalf + 14.0f;
        const QPointF tip = from + QPointF(v.x() * length, -v.y() * length);
        painter.drawLine(from, tip);
        painter.drawText(tip + QPointF(v.x() * 8 - 4, -v.y() * 8 + 4), QString::fromLatin1(item.label));
    }
    QFont font = painter.font();
    font.setPointSizeF(7.5);
    painter.setFont(font);
    for (int side = 0; side < 6; ++side) {
        const QPolygonF outline = cubeSide(side);
        if (outline.isEmpty()) {
            continue;
        }
        QColor fill = side == m_cubeHover ? kSelectionColor : Theme::panel();
        fill.setAlpha(side == m_cubeHover ? 200 : 235);
        painter.setPen(QPen(Theme::foreground(), 1.0));
        painter.setBrush(fill);
        painter.drawPolygon(outline);
        // Its name, where the side is turned towards the viewer enough to read it.
        if (m_rotation.rotatedVector(kCubeSides[side].normal).z() > 0.45f) {
            const QRectF box = outline.boundingRect();
            painter.drawText(box, Qt::AlignCenter, tr(kCubeSides[side].label));
        }
    }
    // Its corners: a click on one looks at the model from that corner.
    for (int corner = 0; corner < 8; ++corner) {
        if (const auto at = cubeCorner(corner)) {
            painter.setPen(QPen(Theme::foreground(), 1.0));
            painter.setBrush(corner + 6 == m_cubeHover ? QColor(kSelectionColor) : Theme::panel());
            painter.drawEllipse(*at, 3.5, 3.5);
        }
    }
    painter.restore();
}

// ---------------------------------------------------------------------------
// Input

// Small marks beside the geometry for its relations: H, V, parallel,
// perpendicular, equal, concentric, tangent.
void Viewport::drawRelations(QPainter& painter, const PlaneFrame& frame,
                             const Sketch& sketch) const {
    QFont font = painter.font();
    font.setPointSizeF(8.0);
    painter.save();
    painter.setFont(font);

    std::vector<QPointF> used;  // marks already placed, to stack the next ones
    const auto mark = [&](QPointF anchor, const QString& text) {
        anchor += QPointF(7.0, -7.0);
        for (const QPointF& other : used) {
            if (std::hypot(other.x() - anchor.x(), other.y() - anchor.y()) < 11.0) {
                anchor.rx() += 13.0;
            }
        }
        used.push_back(anchor);
        const QRectF box(anchor.x() - 6.0, anchor.y() - 7.0, 12.0, 14.0);
        painter.setPen(Qt::NoPen);
        painter.setBrush(Theme::panel());
        painter.drawRoundedRect(box, 2.0, 2.0);
        painter.setPen(kRelationColor);
        painter.drawText(box, Qt::AlignCenter, text);
    };
    const auto lineMiddle = [&](int index) -> std::optional<QPointF> {
        if (index < 0 || index >= static_cast<int>(sketch.lines.size())) {
            return std::nullopt;
        }
        const SketchLine& line = sketch.lines[static_cast<std::size_t>(index)];
        return projectSketch(frame, {(line.a.x + line.b.x) / 2.0, (line.a.y + line.b.y) / 2.0});
    };
    const auto circleRim = [&](int index) -> std::optional<QPointF> {
        if (index < 0 || index >= static_cast<int>(sketch.circles.size())) {
            return std::nullopt;
        }
        const SketchCircle& circle = sketch.circles[static_cast<std::size_t>(index)];
        return projectSketch(frame, {circle.center.x + circle.radius * 0.7071,
                                     circle.center.y + circle.radius * 0.7071});
    };
    const auto arcMiddle = [&](int index) -> std::optional<QPointF> {
        if (index < 0 || index >= static_cast<int>(sketch.arcs.size())) {
            return std::nullopt;
        }
        const std::vector<Point2> points = arcPoints(sketch.arcs[static_cast<std::size_t>(index)]);
        return projectSketch(frame, points[points.size() / 2]);
    };
    const auto anchorOf = [&](ctrl3d::core::EntityKind kind, int index) {
        return kind == ctrl3d::core::EntityKind::Line  ? lineMiddle(index)
               : kind == ctrl3d::core::EntityKind::Arc ? arcMiddle(index)
                                                       : circleRim(index);
    };

    for (const SketchConstraint& constraint : sketch.constraints) {
        QString text;
        switch (constraint.type) {
            case ConstraintType::Horizontal:    text = QStringLiteral("H"); break;
            case ConstraintType::Vertical:      text = QStringLiteral("V"); break;
            case ConstraintType::Parallel:      text = QStringLiteral("//"); break;
            case ConstraintType::Perpendicular: text = QString(QChar(0x22A5)); break;
            case ConstraintType::Equal:
            case ConstraintType::EqualRadius:   text = QStringLiteral("="); break;
            case ConstraintType::Concentric:    text = QStringLiteral("O"); break;
            case ConstraintType::Tangent:
            case ConstraintType::TangentArc:    text = QStringLiteral("T"); break;
            case ConstraintType::PointOnLine:   text = QStringLiteral("x"); break;
            default:                            break;
        }
        if (text.isEmpty()) {
            continue;
        }
        const auto first = ctrl3d::core::firstEntityKind(constraint.type);
        const auto second = ctrl3d::core::secondEntityKind(constraint.type);
        if (first != ctrl3d::core::EntityKind::None) {
            if (const auto anchor = anchorOf(first, constraint.entity)) {
                mark(*anchor, text);
            }
        }
        if (second != ctrl3d::core::EntityKind::None) {
            if (const auto anchor = anchorOf(second, constraint.entity2)) {
                mark(*anchor, text);
            }
        }
    }
    painter.restore();
}

void Viewport::mousePressEvent(QMouseEvent* event) {
    m_lastMouse = event->position();
    setFocus();
    emit pressed();
    if (event->button() == Qt::LeftButton) {
        m_pressPosition = event->position();
        // A side of the view cube: that view.
        const int corner = cubeCornerAt(event->position());
        if (corner >= 0) {
            // From that corner, upright: turned about the vertical towards it, then tipped.
            const float sx = (corner & 1) != 0 ? 1.0f : -1.0f, sy = (corner & 2) != 0 ? 1.0f : -1.0f;
            const float sz = (corner & 4) != 0 ? 1.0f : -1.0f;
            const float yaw = -std::atan2(sx, sz) * 180.0f / 3.14159265f;
            m_rotation = QQuaternion::fromAxisAndAngle(1, 0, 0, 35.264f * sy) * QQuaternion::fromAxisAndAngle(0, 1, 0, yaw);
            zoomToFit();
            invalidate();
            return;
        }
        const int side = cubeSideAt(event->position());
        if (side >= 0) {
            setStandardView(kCubeSides[side].view);
            zoomToFit();
            return;
        }
    }

    if (event->button() == Qt::LeftButton) {
        if (!m_inSketch && m_pointPicking) {
            const Qt::KeyboardModifiers modifiers = event->modifiers();
            if (const auto handle = routeHandleAt(event->position())) {
                if (modifiers.testFlag(Qt::ShiftModifier)) {
                    emit routePointRemoved(handle->first, handle->second);
                } else {
                    m_routeDragRun = handle->first;  // dragged to where it goes
                    m_routeDragIndex = handle->second;
                    m_routeDragMoved = false;
                }
                return;
            }
            QVector3D on;
            if (modifiers.testFlag(Qt::ControlModifier)) {
                if (const auto segment = routeSegmentAt(event->position(), on)) {
                    emit routePointInserted(segment->first, segment->second + 1, on);
                }
                return;
            }
            if (const auto point = modelPointAt(event->position())) {
                emit pointPicked(*point);
            }
            return;
        }
        if (!m_inSketch && m_measuring) {
            measureClick(event->position());
        } else if (!m_inSketch) {
            const Qt::KeyboardModifiers modifiers = event->modifiers();
            pick(event->position(), modifiers.testFlag(Qt::ShiftModifier) ||
                                        modifiers.testFlag(Qt::ControlModifier));
            // A press on the model may become a drag of what was picked.
            m_modelDrag = m_selectedFace >= 0;
            m_modelDragMoved = false;
            m_modelDragStart = event->position();
        } else if (m_tool == SketchTool::Dimension) {
            dimensionClick(event->position());
        } else if (m_tool == SketchTool::Trim) {
            trimClick(event->position());
        } else if (m_tool == SketchTool::None) {
            const Qt::KeyboardModifiers modifiers = event->modifiers();
            const bool add = modifiers.testFlag(Qt::ShiftModifier) ||
                             modifiers.testFlag(Qt::ControlModifier);
            selectEntityAt(event->position(), add);
            if (!add) {
                beginDrag(event->position());
            }
        } else {
            sketchClick(event->position());
        }
    } else if (event->button() == Qt::RightButton) {
        // A right click in a sketch ends the line chain; it is told from a
        // right drag (which may turn the view) when the button comes up.
        m_rightDragged = false;
        m_rightPress = event->position();
    }
}

void Viewport::mouseMoveEvent(QMouseEvent* event) {
    const QPointF delta = event->position() - m_lastMouse;
    m_lastMouse = event->position();
    if (m_pointPicking && m_routeDragRun >= 0 && event->buttons().testFlag(Qt::LeftButton) &&
        m_routeDragRun < static_cast<int>(m_routePreview.size()) &&
        m_routeDragIndex < static_cast<int>(m_routePreview[static_cast<std::size_t>(m_routeDragRun)].size())) {
        // Onto what is under the cursor, or across the view where nothing is.
        QVector3D& point = m_routePreview[static_cast<std::size_t>(m_routeDragRun)][static_cast<std::size_t>(m_routeDragIndex)];
        const auto target = modelPointAt(event->position());
        point = target ? *target : onViewPlane(event->position(), point);
        m_routeDragMoved = true;
        update();
        return;
    }
    if (event->buttons() == Qt::NoButton) {
        const int corner = cubeCornerAt(event->position());
        const int side = corner >= 0 ? corner + 6 : cubeSideAt(event->position());
        if (side != m_cubeHover) {
            m_cubeHover = side;
            invalidate();
        }
    }

    if (m_modelDrag && !m_inSketch && event->buttons().testFlag(Qt::LeftButton)) {
        const QPointF moved = event->position() - m_modelDragStart;
        if (m_modelDragMoved || std::hypot(moved.x(), moved.y()) >= 4.0) {
            m_modelDragMoved = true;
            // Screen right and up as directions in the model.
            const ctrl3d::view::Camera cam = camera(1.0f);
            const QVector3D right(cam.rotation[0], cam.rotation[1], cam.rotation[2]);
            const QVector3D up(cam.rotation[3], cam.rotation[4], cam.rotation[5]);
            emit modelDragged(right * static_cast<float>(moved.x() / cam.scale) -
                              up * static_cast<float>(moved.y() / cam.scale));
        }
    }

    Drag3D navigation = navigationFor(event->buttons(), event->modifiers());
    // A right click that shakes a pixel or two is still a click, not a drag.
    if (navigation != Drag3D::None && event->buttons().testFlag(Qt::RightButton) && !m_rightDragged &&
        (event->position() - m_rightPress).manhattanLength() < 4.0) {
        navigation = Drag3D::None;
    }
    if (navigation != Drag3D::None) {
        if (navigation == Drag3D::Pan) {
            m_pan += delta;
        } else if (navigation == Drag3D::Zoom) {
            m_scale *= std::pow(1.01f, static_cast<float>(-delta.y()));
        } else {
            const QQuaternion yaw = QQuaternion::fromAxisAndAngle(
                0, 1, 0, static_cast<float>(delta.x()) * m_rotateSpeed);
            const QQuaternion pitch = QQuaternion::fromAxisAndAngle(
                1, 0, 0, static_cast<float>(delta.y()) * m_rotateSpeed);
            m_rotation = (yaw * pitch * m_rotation).normalized();
        }
        if (event->buttons().testFlag(Qt::RightButton)) {
            m_rightDragged = true;
        }
        beginFastView();
        invalidate();
    }

    if (m_inSketch && event->buttons().testFlag(Qt::LeftButton)) {
        continueDrag(event->position());
    }
    if (m_inSketch && m_tool == SketchTool::Dimension && event->buttons() == Qt::NoButton) {
        const auto pick = dimensionPickAt(event->position());
        m_hoverModelLine = pick && pick->kind == DimensionPick::Kind::Edge
                               ? modelLineAt(event->position()) : -1;
    } else {
        m_hoverModelLine = -1;
    }
    if ((m_measuring || m_pointPicking) && !m_inSketch && event->buttons() == Qt::NoButton) {
        const auto hover = measureTargetAt(event->position());
        if (!(hover == m_measureHover)) {
            m_measureHover = hover;
            update();
        }
    }

    if (m_inSketch) {
        m_rawCursor = screenToSketch(event->position());
        if (m_rawCursor) {
            m_cursor = snap(*m_rawCursor, event->position());
            if (m_tool == SketchTool::Arc && m_anchor && m_arcStart) {
                // Follow the cursor round the centre, at most one full turn.
                const double angle =
                    std::atan2(m_cursor->y - m_anchor->y, m_cursor->x - m_anchor->x);
                double step = angle - m_arcLastAngle;
                while (step > kPi) step -= 2.0 * kPi;
                while (step < -kPi) step += 2.0 * kPi;
                m_arcSweep = std::clamp(m_arcSweep + step, -2.0 * kPi + 0.01, 2.0 * kPi - 0.01);
                m_arcLastAngle = angle;
            }
            if (m_tool != SketchTool::Dimension) {
                emit statusMessage(
                    Units::retag(tr("X %1   Y %2 mm").arg(formatValue(m_cursor->x), formatValue(m_cursor->y))));
            }
        } else {
            m_cursor.reset();
        }
        update();  // only the overlays; the 3D picture is cached
    }
}

void Viewport::mouseReleaseEvent(QMouseEvent* event) {
    if (m_routeDragRun >= 0 && event->button() == Qt::LeftButton) {
        const int run = m_routeDragRun, index = m_routeDragIndex;
        m_routeDragRun = m_routeDragIndex = -1;
        if (m_routeDragMoved && run < static_cast<int>(m_routePreview.size()) &&
            index < static_cast<int>(m_routePreview[static_cast<std::size_t>(run)].size())) {
            emit routePointMoved(run, index, m_routePreview[static_cast<std::size_t>(run)][static_cast<std::size_t>(index)]);
        }
        return;
    }
    const bool wasClick = event->button() == Qt::LeftButton &&
                          (event->position() - m_pressPosition).manhattanLength() < 5.0;
    if (event->button() == Qt::RightButton && m_inSketch && !m_rightDragged) {
        // End the line chain, or cancel the shape or dimension in progress.
        m_anchor.reset();
        m_arcStart.reset();
        m_chainStart.reset();
        m_dimensionFirst.reset();
        m_dimensionPaired = false;
        m_pendingDimension.reset();
        update();
    }
    if (event->button() == Qt::LeftButton && m_modelDrag) {
        const bool moved = m_modelDragMoved;
        m_modelDrag = false;
        m_modelDragMoved = false;
        if (moved) {
            emit modelDragFinished();
        }
    }
    if (event->button() == Qt::LeftButton && m_drag.kind != Drag::Kind::None) {
        const bool moved = m_drag.moved;
        m_drag = {};
        if (moved && m_activeSketch >= 0 && m_activeSketch < static_cast<int>(m_sketches.size())) {
            // Copy first: the receiver replaces m_sketches.
            const Sketch result = m_sketches[static_cast<std::size_t>(m_activeSketch)];
            emit sketchEdited(result);
        }
    }
    if (wasClick) {
        emit clicked(event->position());
    }
    QOpenGLWidget::mouseReleaseEvent(event);
}

void Viewport::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton) {
        zoomToFit();
        return;
    }
    if (event->button() == Qt::LeftButton && m_inSketch &&
        (m_tool == SketchTool::None || m_tool == SketchTool::Dimension)) {
        const int dimension = dimensionAt(event->position());
        if (dimension >= 0) {
            m_pendingDimension.reset();
            m_dimensionFirst.reset();
            m_dimensionPaired = false;
            emit dimensionEditRequested(dimension);
        }
    }
}

void Viewport::wheelEvent(QWheelEvent* event) {
    float steps = static_cast<float>(event->angleDelta().y()) / 120.0f;
    if (m_invertWheel) {
        steps = -steps;
    }
    const float factor = std::pow(m_wheelFactor, steps);

    // Keep the point under the cursor fixed while zooming, or the middle of the view.
    const QPointF center(width() / 2.0, height() / 2.0);
    const QPointF cursor = m_zoomToCursor ? event->position() - center : QPointF(0, 0);
    m_pan = cursor - (cursor - m_pan) * factor;
    m_scale *= factor;
    beginFastView();
    invalidate();
}

void Viewport::keyPressEvent(QKeyEvent* event) {
    if (m_pointPicking && (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter || event->key() == Qt::Key_Escape)) {
        setPointPicking(false);
        emit pointPickingFinished();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && m_confirm != nullptr &&
        m_confirm->isVisible()) {
        // With a drawing or dimension tool at work, Enter only puts the tool
        // down: a value typed a moment too late must not end the sketch.
        if (m_inSketch && m_tool != SketchTool::None) {
            setSketchTool(SketchTool::None);
            emit sketchToolChanged();
            emit statusMessage(QString());
            return;
        }
        emit confirmRequested();
        return;
    }
    if (event->key() == Qt::Key_Escape && m_measuring && !m_inSketch) {
        // Step by step: the pick in progress, then the readings, then the tool.
        if (m_measureFirst) {
            m_measureFirst.reset();
            m_measureCurrent.reset();
        } else if (!m_readings.empty()) {
            m_readings.clear();
        } else {
            setMeasuring(false);
        }
        update();
        return;
    }
    if (event->key() == Qt::Key_Escape) {
        if (m_anchor || m_pendingDimension || m_dimensionFirst) {
            m_anchor.reset();
            m_arcStart.reset();
            m_chainStart.reset();
            m_pendingDimension.reset();
            m_dimensionFirst.reset();
            m_dimensionPaired = false;
        } else if (m_inSketch && m_tool != SketchTool::None) {
            setSketchTool(SketchTool::None);
            emit sketchToolChanged();
        } else if (m_inSketch) {
            clearEntity();
        } else {
            clearSelection();
        }
        update();
        return;
    }
    if (event->key() == Qt::Key_Delete && m_inSketch && m_entity.kind != Entity::Kind::None) {
        emit deleteEntityRequested();
        return;
    }
    QOpenGLWidget::keyPressEvent(event);
}

void Viewport::resizeEvent(QResizeEvent* event) {
    QOpenGLWidget::resizeEvent(event);
    placeOverlay();
    m_frameDirty = true;
    if (m_fitPending) {
        zoomToFit();
    }
}
