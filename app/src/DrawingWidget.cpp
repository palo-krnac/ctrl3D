#include "DrawingWidget.h"

#include <QFontMetricsF>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QTabBar>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

using ctrl3d::core::Point2;
using ctrl3d::core::ViewId;
using ctrl3d::core::ViewSide;
using Item = ctrl3d::geom::DrawingItem;
using Pen = ctrl3d::geom::DrawingItem::Pen;

namespace {

constexpr double kPi = 3.14159265358979323846;

double penWidth(const ctrl3d::core::DrawingStyle& style, Pen pen) {
    switch (pen) {
        case Pen::Visible: return style.visible;
        case Pen::Frame: return style.frame;
        default: break;
    }
    return style.thin;
}

}  // namespace

DrawingWidget::DrawingWidget(QWidget* parent) : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setAutoFillBackground(false);
    m_sheets = new QTabBar(this);
    m_sheets->setShape(QTabBar::RoundedSouth);
    m_sheets->setDocumentMode(true);
    m_sheets->setExpanding(false);
    m_sheets->setDrawBase(false);
    connect(m_sheets, &QTabBar::tabBarClicked, this, [this](int index) {
        if (index == m_sheets->count() - 1) {
            emit addSheetRequested();
        } else if (index >= 0) {
            emit sheetChosen(index);
        }
    });
}

void DrawingWidget::setSheet(const ctrl3d::geom::SheetPicture& picture, const ctrl3d::core::Drawing& drawing, int sheet) {
    const bool newSize = std::abs(picture.width - m_picture.width) > 1e-9 || std::abs(picture.height - m_picture.height) > 1e-9 ||
                         sheet != m_sheetIndex;
    m_picture = picture;
    m_drawing = drawing;
    m_sheetIndex = sheet;
    if (m_selected != 0 && m_picture.views.find(m_selected) == m_picture.views.end()) {
        m_selected = 0;
    }
    if (newSize || !m_fitted) {
        fit();
    }
    update();
}

void DrawingWidget::setSheetNames(const QStringList& names, int current) {
    const QSignalBlocker block(m_sheets);
    while (m_sheets->count() > 0) {
        m_sheets->removeTab(0);
    }
    for (const QString& name : names) {
        m_sheets->addTab(name);
    }
    m_sheets->addTab(QStringLiteral("+"));
    m_sheets->setTabToolTip(m_sheets->count() - 1, tr("Add a sheet"));
    m_sheets->setCurrentIndex(std::clamp(current, 0, static_cast<int>(names.size()) - 1));
    m_sheets->adjustSize();
    m_sheets->move(4, height() - m_sheets->height());
}

void DrawingWidget::setSelectedView(ViewId id) {
    m_selected = id;
    update();
}

int DrawingWidget::paperHeightOnScreen() const { return height() - (m_sheets != nullptr ? m_sheets->height() : 0); }

void DrawingWidget::fit() {
    if (m_picture.width <= 0.0 || width() < 10 || height() < 10) {
        return;
    }
    const double room = 24.0;
    const double usableHeight = std::max(10, paperHeightOnScreen()) - 2.0 * room;
    m_zoom = std::max(0.05, std::min((width() - 2.0 * room) / m_picture.width, usableHeight / m_picture.height));
    m_origin = QPointF((width() - m_picture.width * m_zoom) / 2.0,
                       (paperHeightOnScreen() + m_picture.height * m_zoom) / 2.0);
    m_fitted = true;
    update();
}

QPointF DrawingWidget::toScreen(double x, double y) const { return {m_origin.x() + x * m_zoom, m_origin.y() - y * m_zoom}; }

Point2 DrawingWidget::toPaper(const QPointF& point) const {
    return {(point.x() - m_origin.x()) / m_zoom, (m_origin.y() - point.y()) / m_zoom};
}

void DrawingWidget::startPlacing(std::array<double, 2> halfSize, ViewId parent) {
    m_placing = true;
    m_placeHalf = halfSize;
    m_placeParent = parent;
    placeAt(toPaper(mapFromGlobal(QCursor::pos())));
    setCursor(Qt::CrossCursor);
    setFocus();
    update();
}

void DrawingWidget::stopPlacing() {
    m_placing = false;
    unsetCursor();
    update();
}

void DrawingWidget::placeAt(const Point2& paper) {
    m_placeMiddle = paper;
    if (m_placeParent == 0) {
        return;
    }
    const auto box = m_picture.views.find(m_placeParent);
    if (box == m_picture.views.end()) {
        return;
    }
    const ctrl3d::core::DrawingView* parent = m_drawing.findView(m_placeParent);
    const Point2 middle = parent != nullptr ? m_drawing.viewPosition(*parent)
                                            : Point2{(box->second[0] + box->second[2]) / 2.0, (box->second[1] + box->second[3]) / 2.0};
    // The side the mouse is on, by which way it lies further from the parent's middle in
    // proportion to the parent's size.
    const double dx = paper.x - middle.x, dy = paper.y - middle.y;
    const double hw = std::max(1.0, (box->second[2] - box->second[0]) / 2.0);
    const double hh = std::max(1.0, (box->second[3] - box->second[1]) / 2.0);
    if (std::abs(dx) / hw >= std::abs(dy) / hh) {
        m_placeSide = dx >= 0.0 ? ViewSide::Right : ViewSide::Left;
        m_placeOffset = std::max(std::abs(dx), hw + m_placeHalf[0] + 2.0);
        m_placeMiddle = {middle.x + (dx >= 0.0 ? m_placeOffset : -m_placeOffset), middle.y};
    } else {
        m_placeSide = dy >= 0.0 ? ViewSide::Above : ViewSide::Below;
        m_placeOffset = std::max(std::abs(dy), hh + m_placeHalf[1] + 2.0);
        m_placeMiddle = {middle.x, middle.y + (dy >= 0.0 ? m_placeOffset : -m_placeOffset)};
    }
}

ViewId DrawingWidget::viewAt(const QPointF& point) const {
    const Point2 paper = toPaper(point);
    // The smallest box under the point: a view inside another's box is still found.
    ViewId best = 0;
    double bestArea = 1e300;
    const double margin = 3.0;
    for (const auto& [id, box] : m_picture.views) {
        if (paper.x >= box[0] - margin && paper.x <= box[2] + margin && paper.y >= box[1] - margin && paper.y <= box[3] + margin) {
            const double area = (box[2] - box[0]) * (box[3] - box[1]);
            if (area < bestArea) {
                bestArea = area;
                best = id;
            }
        }
    }
    return best;
}

std::vector<ViewId> DrawingWidget::followers(ViewId id) const {
    std::vector<ViewId> out;
    if (m_sheetIndex < 0 || static_cast<std::size_t>(m_sheetIndex) >= m_drawing.sheets.size()) {
        return out;
    }
    std::vector<ViewId> parents{id};
    for (bool more = true; more;) {
        more = false;
        for (const auto& view : m_drawing.sheets[static_cast<std::size_t>(m_sheetIndex)].views) {
            if (view.parent != 0 && std::find(parents.begin(), parents.end(), view.parent) != parents.end() &&
                std::find(parents.begin(), parents.end(), view.id) == parents.end()) {
                parents.push_back(view.id);
                out.push_back(view.id);
                more = true;
            }
        }
    }
    return out;
}

void DrawingWidget::paintSheet(QPainter& painter, const ctrl3d::geom::SheetPicture& picture, double scale,
                               const QPointF& origin, ViewId moving, QPointF shift, const std::vector<ViewId>& movingToo) {
    const auto& style = picture.style;
    const auto at = [&](double x, double y, ViewId view) {
        const bool moved = view != 0 && (view == moving || std::find(movingToo.begin(), movingToo.end(), view) != movingToo.end());
        const double sx = moved ? shift.x() : 0.0, sy = moved ? shift.y() : 0.0;
        return QPointF(origin.x() + (x + sx) * scale, origin.y() - (y + sy) * scale);
    };
    const auto penFor = [&](Pen pen) {
        const double widthMm = penWidth(style, pen);
        QPen out(Qt::black, std::max(widthMm * scale, 1.0));
        out.setCapStyle(Qt::RoundCap);
        out.setJoinStyle(Qt::RoundJoin);
        QVector<qreal> dashes;
        if (pen == Pen::Hidden) {
            dashes = {style.hiddenDash[0], style.hiddenDash[1]};
        } else if (pen == Pen::Centre) {
            dashes = {style.centreDash[0], style.centreDash[1], style.centreDash[2], style.centreDash[3]};
        }
        if (!dashes.isEmpty()) {
            // Qt counts dashes in pen widths.
            const double unit = std::max(widthMm * scale, 1.0);
            for (qreal& dash : dashes) {
                dash = std::max(dash * scale / unit, 0.5);
            }
            out.setCapStyle(Qt::FlatCap);
            out.setDashPattern(dashes);
        }
        return out;
    };
    painter.setRenderHint(QPainter::Antialiasing, true);
    for (const Item& item : picture.items) {
        if (item.kind == Item::Kind::Text) {
            continue;
        }
        painter.setPen(penFor(item.pen));
        painter.setBrush(Qt::NoBrush);
        switch (item.kind) {
            case Item::Kind::Line:
                painter.drawLine(at(item.points[0][0], item.points[0][1], item.view), at(item.points[1][0], item.points[1][1], item.view));
                break;
            case Item::Kind::Polyline: {
                QPolygonF polygon;
                for (const auto& p : item.points) {
                    polygon << at(p[0], p[1], item.view);
                }
                painter.drawPolyline(polygon);
                break;
            }
            case Item::Kind::Circle: {
                const QPointF centre = at(item.centre[0], item.centre[1], item.view);
                painter.drawEllipse(centre, item.radius * scale, item.radius * scale);
                break;
            }
            case Item::Kind::Arc: {
                const QPointF centre = at(item.centre[0], item.centre[1], item.view);
                const double r = item.radius * scale;
                const QRectF box(centre.x() - r, centre.y() - r, 2.0 * r, 2.0 * r);
                // Qt: degrees counter-clockwise from 3 o'clock with y down, in 16ths.
                painter.drawArc(box, static_cast<int>(std::lround(item.from * 180.0 / kPi * 16.0)),
                                static_cast<int>(std::lround((item.to - item.from) * 180.0 / kPi * 16.0)));
                break;
            }
            case Item::Kind::Text:
                break;
        }
    }
    // Lettering, its size by its capital letters' height.
    QFont font(QString::fromLatin1(style.font));
    font.setStyleHint(QFont::SansSerif);
    QStringList families{QString::fromLatin1(style.font), QStringLiteral("DejaVu Sans"), QStringLiteral("Arial")};
    font.setFamilies(families);
    painter.setPen(QPen(Qt::black, 1.0));
    for (const Item& item : picture.items) {
        if (item.kind != Item::Kind::Text || item.text.empty()) {
            continue;
        }
        const double pixels = std::max(item.height * scale, 1.0);
        QFont sized = font;
        sized.setPixelSize(std::max(1, static_cast<int>(std::lround(pixels / 0.72))));
        const QFontMetricsF metrics(sized);
        const double capital = metrics.capHeight() > 0.0 ? metrics.capHeight() : pixels;
        // Scale the font so its capitals stand as tall as asked.
        sized.setPixelSize(std::max(1, static_cast<int>(std::lround(sized.pixelSize() * pixels / capital))));
        const QFontMetricsF fitted(sized);
        painter.setFont(sized);
        const QString text = QString::fromStdString(item.text);
        const double width = fitted.horizontalAdvance(text);
        const double dx = item.align == 1 ? -width / 2.0 : item.align == 2 ? -width : 0.0;
        const double dy = item.valign == 1 ? pixels / 2.0 : item.valign == 2 ? pixels : 0.0;
        painter.save();
        painter.translate(at(item.points[0][0], item.points[0][1], item.view));
        painter.rotate(-item.angle);
        painter.drawText(QPointF(dx, dy), text);
        painter.restore();
    }
}

void DrawingWidget::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(0x8a, 0x8f, 0x96));
    if (m_picture.width <= 0.0) {
        return;
    }
    const QRectF paper(toScreen(0.0, m_picture.height), toScreen(m_picture.width, 0.0));
    painter.fillRect(paper.translated(4, 4), QColor(0, 0, 0, 60));
    painter.fillRect(paper, Qt::white);
    std::vector<ViewId> movingToo;
    QPointF shift;
    if (m_dragging != 0 && m_dragMoved) {
        movingToo = followers(m_dragging);
        shift = m_dragShift;
    }
    paintSheet(painter, m_picture, m_zoom, m_origin, m_dragging, shift, movingToo);
    // The chosen and the hovered view.
    const auto outline = [&](ViewId id, const QColor& colour, Qt::PenStyle line) {
        const auto box = m_picture.views.find(id);
        if (box == m_picture.views.end()) {
            return;
        }
        const bool moved = m_dragging != 0 && m_dragMoved &&
                           (id == m_dragging || std::find(movingToo.begin(), movingToo.end(), id) != movingToo.end());
        const double sx = moved ? shift.x() : 0.0, sy = moved ? shift.y() : 0.0;
        const double m = 2.0;
        QPen pen(colour, 1.5, line);
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(QRectF(toScreen(box->second[0] - m + sx, box->second[3] + m + sy),
                                toScreen(box->second[2] + m + sx, box->second[1] - m + sy)));
    };
    if (m_hovered != 0 && m_hovered != m_selected && !m_placing) {
        outline(m_hovered, QColor(0x5b, 0x9b, 0xd5), Qt::DotLine);
    }
    if (m_selected != 0) {
        outline(m_selected, QColor(0x1f, 0x6f, 0xc5), Qt::DashLine);
    }
    if (m_placing) {
        QPen pen(QColor(0x1f, 0x6f, 0xc5), 1.5, Qt::DashLine);
        painter.setPen(pen);
        painter.setBrush(QColor(0x1f, 0x6f, 0xc5, 30));
        painter.drawRect(QRectF(toScreen(m_placeMiddle.x - m_placeHalf[0], m_placeMiddle.y + m_placeHalf[1]),
                                toScreen(m_placeMiddle.x + m_placeHalf[0], m_placeMiddle.y - m_placeHalf[1])));
        if (m_placeParent != 0) {
            if (const ctrl3d::core::DrawingView* parent = m_drawing.findView(m_placeParent)) {
                const Point2 from = m_drawing.viewPosition(*parent);
                painter.setPen(QPen(QColor(0x1f, 0x6f, 0xc5), 1.0, Qt::DashDotLine));
                painter.drawLine(toScreen(from.x, from.y), toScreen(m_placeMiddle.x, m_placeMiddle.y));
            }
        }
    }
}

void DrawingWidget::resizeEvent(QResizeEvent*) {
    m_sheets->adjustSize();
    m_sheets->move(4, height() - m_sheets->height());
    if (!m_fitted || m_dragging == 0) {
        fit();
    }
}

void DrawingWidget::mousePressEvent(QMouseEvent* event) {
    m_pressAt = event->position();
    if (m_placing) {
        if (event->button() == Qt::LeftButton) {
            placeAt(toPaper(event->position()));
            const Point2 middle = m_placeMiddle;
            const ViewSide side = m_placeSide;
            const double offset = m_placeOffset;
            stopPlacing();
            emit placed(middle, side, offset);
        } else if (event->button() == Qt::RightButton) {
            stopPlacing();
            emit placingCancelled();
        }
        return;
    }
    if (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton) {
        m_panning = true;
        m_panStart = event->position();
        return;
    }
    if (event->button() == Qt::LeftButton) {
        const ViewId id = viewAt(event->position());
        m_selected = id;
        emit viewSelected(id);
        if (id != 0) {
            m_dragging = id;
            m_dragStart = event->position();
            m_dragShift = {};
            m_dragMoved = false;
        }
        update();
    }
}

void DrawingWidget::mouseMoveEvent(QMouseEvent* event) {
    const Point2 paper = toPaper(event->position());
    emit cursorMoved(paper.x, paper.y);
    if (m_placing) {
        placeAt(paper);
        update();
        return;
    }
    if (m_panning) {
        m_origin += event->position() - m_panStart;
        m_panStart = event->position();
        update();
        return;
    }
    if (m_dragging != 0) {
        QPointF delta = (event->position() - m_dragStart) / m_zoom;
        delta.setY(-delta.y());
        if (!m_dragMoved && std::hypot(event->position().x() - m_dragStart.x(), event->position().y() - m_dragStart.y()) < 4.0) {
            return;
        }
        m_dragMoved = true;
        // A projected view slides only along the line to its parent.
        if (const ctrl3d::core::DrawingView* view = m_drawing.findView(m_dragging); view != nullptr && view->parent != 0) {
            if (view->side == ViewSide::Left || view->side == ViewSide::Right) {
                delta.setY(0.0);
            } else {
                delta.setX(0.0);
            }
        }
        m_dragShift = delta;
        update();
        return;
    }
    const ViewId hovered = viewAt(event->position());
    if (hovered != m_hovered) {
        m_hovered = hovered;
        setCursor(hovered != 0 ? Qt::SizeAllCursor : Qt::ArrowCursor);
        update();
    }
}

void DrawingWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (m_panning) {
        m_panning = false;
        // A right click that did not move the paper asks for the menu.
        if (event->button() == Qt::RightButton &&
            std::hypot(event->position().x() - m_pressAt.x(), event->position().y() - m_pressAt.y()) < 4.0) {
            const ViewId id = viewAt(event->position());
            if (id != 0) {
                m_selected = id;
                emit viewSelected(id);
            }
            emit contextMenuRequested(id, event->globalPosition().toPoint());
        }
        return;
    }
    if (m_dragging != 0) {
        const ViewId id = m_dragging;
        const QPointF shift = m_dragShift;
        const bool moved = m_dragMoved;
        m_dragging = 0;
        m_dragMoved = false;
        m_dragShift = {};
        if (moved) {
            if (const ctrl3d::core::DrawingView* view = m_drawing.findView(id)) {
                if (view->parent == 0) {
                    emit viewMoved(id, Point2{view->position.x + shift.x(), view->position.y + shift.y()});
                } else {
                    double along = 0.0;
                    switch (view->side) {
                        case ViewSide::Right: along = shift.x(); break;
                        case ViewSide::Left: along = -shift.x(); break;
                        case ViewSide::Above: along = shift.y(); break;
                        case ViewSide::Below: along = -shift.y(); break;
                    }
                    emit viewOffsetChanged(id, view->offset + along);
                }
            }
        }
        update();
    }
}

void DrawingWidget::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton) {
        fit();
        return;
    }
    if (event->button() == Qt::LeftButton) {
        const ViewId id = viewAt(event->position());
        if (id != 0) {
            emit viewDoubleClicked(id);
        }
    }
}

void DrawingWidget::wheelEvent(QWheelEvent* event) {
    const double steps = event->angleDelta().y() / 120.0;
    if (std::abs(steps) < 1e-9) {
        return;
    }
    const QPointF at = event->position();
    const Point2 before = toPaper(at);
    m_zoom = std::clamp(m_zoom * std::pow(1.2, steps), 0.05, 200.0);
    // Keep the point under the mouse where it is.
    m_origin = QPointF(at.x() - before.x * m_zoom, at.y() + before.y * m_zoom);
    update();
}

void DrawingWidget::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape) {
        if (m_placing) {
            stopPlacing();
            emit placingCancelled();
        } else if (m_selected != 0) {
            m_selected = 0;
            emit viewSelected(0);
            update();
        }
        return;
    }
    if ((event->key() == Qt::Key_Delete || event->key() == Qt::Key_Backspace) && m_selected != 0) {
        emit deleteRequested(m_selected);
        return;
    }
    if (event->key() == Qt::Key_F) {
        fit();
        return;
    }
    QWidget::keyPressEvent(event);
}
