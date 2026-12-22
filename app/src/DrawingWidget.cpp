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
    m_cacheTimer.setSingleShot(true);
    connect(&m_cacheTimer, &QTimer::timeout, this, [this] {
        m_cacheStale = true;
        update();
    });
    setAutoFillBackground(false);
    m_sheets = new QTabBar(this);
    m_sheets->setShape(QTabBar::RoundedSouth);
    m_sheets->setDocumentMode(true);
    m_sheets->setExpanding(false);
    m_sheets->setDrawBase(false);
    connect(m_sheets, &QTabBar::tabBarClicked, this, [this](int index) {
        if (m_canAdd && index == m_sheets->count() - 1) {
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
    invalidateCache();
    if (m_selected != 0 && m_picture.views.find(m_selected) == m_picture.views.end()) {
        m_selected = 0;
    }
    if (m_selectedAnnotation != 0 && m_drawing.findAnnotation(m_selectedAnnotation) == nullptr) {
        m_selectedAnnotation = 0;
    }
    m_hoveredAnnotation = 0;
    if (newSize || !m_fitted) {
        fit();
    }
    update();
}

void DrawingWidget::setSheetNames(const QStringList& names, int current, bool canAdd) {
    m_canAdd = canAdd;
    const QSignalBlocker block(m_sheets);
    while (m_sheets->count() > 0) {
        m_sheets->removeTab(0);
    }
    for (const QString& name : names) {
        m_sheets->addTab(name);
    }
    if (canAdd) {
        m_sheets->addTab(QStringLiteral("+"));
        m_sheets->setTabToolTip(m_sheets->count() - 1, tr("Add a sheet"));
    }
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
            if (view.projected() && std::find(parents.begin(), parents.end(), view.parent) != parents.end() &&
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
                               const QPointF& origin, ViewId moving, QPointF shift, const std::vector<ViewId>& movingToo,
                               ctrl3d::core::AnnotationId hidden, ctrl3d::core::AnnotationId chosen,
                               const std::function<bool(const ctrl3d::geom::DrawingItem&)>& keep) {
    const QColor blue(0x1f, 0x6f, 0xc5);
    // Dimensions that lost their edges in amber, on the screen only (not when printed).
    const bool screen = painter.device() != nullptr && painter.device()->devType() != QInternal::Printer;
    const QColor amber(0xd0, 0x80, 0x00);
    // Only what can show: the painter's window, a little wider for thick lines.
    const QRectF window = QRectF(painter.window()).adjusted(-8.0, -8.0, 8.0, 8.0);
    const bool cull = painter.worldTransform().isIdentity() && painter.viewport() == painter.window();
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
        } else if (pen == Pen::Phantom) {
            const auto& d = style.centreDash;
            dashes = {d[0], d[1], d[2], d[1], d[2], d[3]};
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
    // One pen of each kind, black and blue.
    std::array<QPen, 7> pens, bluePens;
    for (int k = 0; k < 7; ++k) {
        pens[k] = penFor(static_cast<Item::Pen>(k));
        bluePens[k] = pens[k];
        bluePens[k].setColor(blue);
    }
    const auto outside = [&](const Item& item) {
        if (!cull) {
            return false;
        }
        if (item.view != 0 && (item.view == moving || std::find(movingToo.begin(), movingToo.end(), item.view) != movingToo.end())) {
            return false;  // shifted: not worth working out
        }
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        const auto grow = [&](const QPointF& q) {
            x0 = std::min(x0, q.x());
            y0 = std::min(y0, q.y());
            x1 = std::max(x1, q.x());
            y1 = std::max(y1, q.y());
        };
        if (item.kind == Item::Kind::Circle || item.kind == Item::Kind::Arc) {
            const QPointF c(origin.x() + item.centre[0] * scale, origin.y() - item.centre[1] * scale);
            const double r = item.radius * scale;
            grow(c - QPointF(r, r));
            grow(c + QPointF(r, r));
        } else {
            for (const auto& p : item.points) {
                grow(QPointF(origin.x() + p[0] * scale, origin.y() - p[1] * scale));
            }
            if (item.kind == Item::Kind::Text && !item.points.empty()) {
                const double reach = item.height * scale * (static_cast<double>(item.text.size()) + 2.0);
                const QPointF at(origin.x() + item.points[0][0] * scale, origin.y() - item.points[0][1] * scale);
                grow(at - QPointF(reach, reach));
                grow(at + QPointF(reach, reach));
            }
        }
        return x1 < window.left() || x0 > window.right() || y1 < window.top() || y0 > window.bottom();
    };
    const QPen* last = nullptr;
    bool brushed = true;
    for (const Item& item : picture.items) {
        if (item.kind == Item::Kind::Text || (hidden != 0 && item.annotation == hidden) || (keep && !keep(item)) ||
            outside(item)) {
            continue;
        }
        const int k = std::clamp(static_cast<int>(item.pen), 0, 6);
        const bool picked = chosen != 0 && item.annotation == chosen;
        const QPen* pen = picked ? &bluePens[k] : &pens[k];
        if (!picked && (item.colour >= 0 || item.width > 0.0 || (screen && item.lost))) {
            // Its own colour or width (or its layer's).
            QPen own = pens[k];
            if (screen && item.lost) {
                own.setColor(amber);
            } else if (item.colour >= 0) {
                own.setColor(QColor((item.colour >> 16) & 0xFF, (item.colour >> 8) & 0xFF, item.colour & 0xFF));
            }
            if (item.width > 0.0) {
                own.setWidthF(std::max(item.width * scale, 1.0));
            }
            painter.setPen(own);
            last = nullptr;
        } else if (pen != last) {
            painter.setPen(*pen);
            last = pen;
        }
        if (brushed) {
            painter.setBrush(Qt::NoBrush);
            brushed = false;
        }
        switch (item.kind) {
            case Item::Kind::Line:
                painter.drawLine(at(item.points[0][0], item.points[0][1], item.view), at(item.points[1][0], item.points[1][1], item.view));
                break;
            case Item::Kind::Polyline: {
                QPolygonF polygon;
                for (const auto& p : item.points) {
                    polygon << at(p[0], p[1], item.view);
                }
                if (item.filled) {
                    painter.setBrush(painter.pen().color());
                    brushed = true;
                    painter.drawPolygon(polygon);
                } else {
                    painter.drawPolyline(polygon);
                }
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
            case Item::Kind::Image: {
                if (item.points.size() < 2 || item.text.empty()) {
                    break;
                }
                // Decoded once and kept, by its bytes.
                static std::map<std::string, QImage> decoded;
                auto found = decoded.find(item.text);
                if (found == decoded.end()) {
                    if (decoded.size() > 16) {
                        decoded.clear();
                    }
                    found = decoded.emplace(item.text, QImage::fromData(QByteArray::fromBase64(QByteArray::fromStdString(item.text)))).first;
                }
                const QPointF a = at(item.points[0][0], item.points[0][1], item.view), b = at(item.points[1][0], item.points[1][1], item.view);
                painter.drawImage(QRectF(QPointF(a.x(), b.y()), QPointF(b.x(), a.y())), found->second);
                break;
            }
        }
    }
    // Lettering, its size by its capital letters' height.
    QFont font(QString::fromLatin1(style.font));
    font.setStyleHint(QFont::SansSerif);
    QStringList families{QString::fromLatin1(style.font), QStringLiteral("DejaVu Sans"), QStringLiteral("Arial")};
    font.setFamilies(families);
    for (const Item& item : picture.items) {
        if (item.kind != Item::Kind::Text || item.text.empty() || (hidden != 0 && item.annotation == hidden) ||
            (keep && !keep(item)) || outside(item)) {
            continue;
        }
        painter.setPen(QPen(chosen != 0 && item.annotation == chosen ? blue
                            : screen && item.lost ? amber
                            : item.colour >= 0 ? QColor((item.colour >> 16) & 0xFF, (item.colour >> 8) & 0xFF, item.colour & 0xFF)
                                               : QColor(Qt::black),
                            1.0));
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
        const double wide = fitted.horizontalAdvance(text);
        // The sheet is laid out with the PDF's Helvetica: a wider font here is drawn as narrow, so
        // that a text keeps to its cell.
        const double laidOut = ctrl3d::geom::textWidthOf(item.text, item.height) * scale;
        const double squeeze = wide > laidOut && laidOut > 0.0 ? std::max(laidOut / wide, 0.7) : 1.0;
        const double width = wide * squeeze;
        const double dx = item.align == 1 ? -width / 2.0 : item.align == 2 ? -width : 0.0;
        const double dy = item.valign == 1 ? pixels / 2.0 : item.valign == 2 ? pixels : 0.0;
        painter.save();
        painter.translate(at(item.points[0][0], item.points[0][1], item.view));
        painter.rotate(-item.angle);
        painter.translate(dx, dy);
        painter.scale(squeeze, 1.0);
        painter.drawText(QPointF(0.0, 0.0), text);
        painter.restore();
    }
}

void DrawingWidget::redrawCache(const std::vector<ViewId>& without, ctrl3d::core::AnnotationId withoutNote) {
    m_cacheTimer.stop();
    // The window and half of it again on every side, so that moving shows drawn paper.
    const QSizeF size = QSizeF(width(), height());
    const QPointF corner(-size.width() / 2.0, -size.height() / 2.0);
    const double ratio = devicePixelRatioF();
    QImage image(QSize(static_cast<int>(std::ceil(size.width() * 2.0 * ratio)), static_cast<int>(std::ceil(size.height() * 2.0 * ratio))),
                 QImage::Format_ARGB32_Premultiplied);
    image.setDevicePixelRatio(ratio);
    image.fill(Qt::transparent);
    {
        QPainter painter(&image);
        const QPointF origin = m_origin - corner;
        paintSheet(painter, m_picture, m_zoom, origin, 0, {}, {}, withoutNote, 0,
                   [&without, withoutNote](const ctrl3d::geom::DrawingItem& item) {
                       return (without.empty() || item.annotation != 0 ||
                               std::find(without.begin(), without.end(), item.view) == without.end()) &&
                              (withoutNote == 0 || item.annotation != withoutNote);
                   });
    }
    m_cache = std::move(image);
    m_cacheZoom = m_zoom;
    m_cacheOrigin = m_origin;
    m_cacheCorner = corner;
    m_cacheWithout = without;
    m_cacheWithoutNote = withoutNote;
    m_cacheStale = false;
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
    const bool draggingNote = m_draggingAnnotation != 0 && m_dragMoved;
    // The sheet from its kept picture (without what is being dragged), drawn anew when it is stale
    // or does not cover the window; while zooming it is stretched and drawn anew once the wheel
    // rests.
    std::vector<ViewId> without;
    if (m_dragging != 0 && m_dragMoved) {
        without = movingToo;
        without.push_back(m_dragging);
    }
    const ctrl3d::core::AnnotationId withoutNote = draggingNote ? m_draggingAnnotation : 0;
    const bool sameZoom = std::abs(m_cacheZoom - m_zoom) < 1e-12;
    const QPointF moved = m_origin - m_cacheOrigin;
    const QRectF covered(m_cacheCorner + moved, QSizeF(m_cache.size()) / std::max(1.0, m_cache.devicePixelRatio()));
    if (m_cache.isNull() || m_cacheStale || without != m_cacheWithout || withoutNote != m_cacheWithoutNote ||
        (sameZoom && !covered.contains(QRectF(rect())) && !m_cacheTimer.isActive())) {
        redrawCache(without, withoutNote);
    }
    if (std::abs(m_cacheZoom - m_zoom) < 1e-12) {
        painter.drawImage(m_cacheCorner + (m_origin - m_cacheOrigin), m_cache);
        if (!QRectF(m_cacheCorner + (m_origin - m_cacheOrigin), QSizeF(m_cache.size()) / m_cache.devicePixelRatio())
                 .contains(QRectF(rect()))) {
            m_cacheTimer.start(80);
        }
    } else {
        // Stretched about the paper's origin: a point x on the paper was at cacheOrigin + x*cacheZoom.
        const double f = m_zoom / m_cacheZoom;
        const QPointF corner = m_origin + (m_cacheCorner - m_cacheOrigin) * f;
        const QSizeF size = QSizeF(m_cache.size()) / m_cache.devicePixelRatio() * f;
        painter.drawImage(QRectF(corner, size), m_cache);
        m_cacheTimer.start(120);
    }
    // What is being dragged and what is picked, over it.
    if (!without.empty()) {
        paintSheet(painter, m_picture, m_zoom, m_origin, m_dragging, shift, movingToo, 0, 0,
                   [&without](const ctrl3d::geom::DrawingItem& item) {
                       return item.view != 0 && std::find(without.begin(), without.end(), item.view) != without.end() &&
                              item.annotation == 0;
                   });
    }
    if (const ctrl3d::core::AnnotationId chosen = m_selectedAnnotation != 0 ? m_selectedAnnotation : m_hoveredAnnotation;
        chosen != 0 && chosen != withoutNote) {
        paintSheet(painter, m_picture, m_zoom, m_origin, 0, {}, {}, 0, chosen,
                   [chosen](const ctrl3d::geom::DrawingItem& item) { return item.annotation == chosen; });
    }
    if (m_preview) {
        paintSheet(painter, previewOf(*m_preview), m_zoom, m_origin, 0, {}, {}, 0, -1);
    }
    if (sketching() && !m_sketch.empty()) {
        painter.setPen(QPen(QColor(40, 120, 220), 1.5, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        const QPointF first = toScreen(m_sketch.front().x, m_sketch.front().y);
        const QPointF mouse = toScreen(m_sketchMouse.x, m_sketchMouse.y);
        const double radius = std::hypot(mouse.x() - first.x(), mouse.y() - first.y());
        switch (m_tool) {
            case Tool::SketchRectangle:
                painter.drawRect(QRectF(first, mouse).normalized());
                break;
            case Tool::SketchCircle:
                painter.drawEllipse(first, radius, radius);
                break;
            case Tool::SketchArc:
                if (m_sketch.size() == 1) {
                    painter.drawLine(first, mouse);
                } else {
                    const QPointF start = toScreen(m_sketch[1].x, m_sketch[1].y);
                    const double r = std::hypot(start.x() - first.x(), start.y() - first.y());
                    const double a0 = std::atan2(-(start.y() - first.y()), start.x() - first.x());
                    double a1 = std::atan2(-(mouse.y() - first.y()), mouse.x() - first.x());
                    while (a1 <= a0) a1 += 2.0 * kPi;
                    painter.drawArc(QRectF(first.x() - r, first.y() - r, 2 * r, 2 * r), static_cast<int>(a0 * 180.0 / kPi * 16.0),
                                    static_cast<int>((a1 - a0) * 180.0 / kPi * 16.0));
                }
                break;
            default: {
                QPolygonF line;
                for (const Point2& p : m_sketch) {
                    line << toScreen(p.x, p.y);
                }
                line << mouse;
                painter.drawPolyline(line);
                break;
            }
        }
    }
    if (outlining() && !m_outline.empty()) {
        painter.setPen(QPen(QColor(40, 120, 220), 1.5, Qt::DashLine));
        QPolygonF line;
        for (const QPointF& p : m_outline) {
            line << toScreen(p.x(), p.y());
        }
        line << toScreen(m_shapeMouse.x(), m_shapeMouse.y());
        painter.drawPolyline(line);
        if (m_tool != Tool::WeldBead) {
            painter.setPen(QPen(QColor(40, 120, 220), 1.0, Qt::DotLine));
            painter.drawLine(line.back(), line.front());
        }
    }
    if (makingSet() && !m_setPoints.empty()) {
        if (m_setDone) {
            const auto set = setFor(Point2{m_shapeMouse.x(), m_shapeMouse.y()});
            if (!set.empty()) {
                paintSheet(painter, previewOf(set), m_zoom, m_origin, 0, {}, {}, 0, -1);
            }
        }
        const QColor blue(0x1f, 0x6f, 0xc5);
        painter.setPen(Qt::NoPen);
        painter.setBrush(blue);
        for (std::size_t i = 0; i < m_setPoints.size(); ++i) {
            const double r = i == 0 && m_tool != Tool::Chain ? 5.0 : 3.5;
            painter.drawEllipse(toScreen(m_setPoints[i].x, m_setPoints[i].y), r, r);
        }
    }
    if (m_shapeStarted && m_tool == Tool::Section) {
        std::array<double, 2> a{}, b{};
        bool flip = false;
        if (sectionLine(a, b, flip)) {
            const QColor blue(0x1f, 0x6f, 0xc5);
            painter.setPen(QPen(blue, 2.0, Qt::DashDotLine));
            painter.drawLine(toScreen(a[0], a[1]), toScreen(b[0], b[1]));
            const double dx = (b[0] - a[0]), dy = (b[1] - a[1]), l = std::max(1e-9, std::hypot(dx, dy));
            const double side = flip ? -1.0 : 1.0;
            const QPointF look(-dy / l * side, dx / l * side);
            painter.setPen(QPen(blue, 2.0));
            for (const auto& end : {a, b}) {
                const QPointF from = toScreen(end[0], end[1]);
                const QPointF to = toScreen(end[0] + look.x() * 8.0, end[1] + look.y() * 8.0);
                painter.drawLine(from, to);
                painter.setBrush(blue);
                painter.drawEllipse(to, 3.0, 3.0);
            }
        }
    }
    if (m_shapeStarted && (m_tool == Tool::OffsetSection || m_tool == Tool::HalfSection || m_tool == Tool::AlignedSection)) {
        std::vector<std::array<double, 2>> path;
        bool flip = false;
        if (sectionPath(path, flip) && path.size() >= 2) {
            const QColor blue(0x1f, 0x6f, 0xc5);
            painter.setPen(QPen(blue, 2.0, Qt::DashDotLine));
            painter.setBrush(Qt::NoBrush);
            QPolygonF line;
            for (const auto& p : path) {
                line << toScreen(p[0], p[1]);
            }
            painter.drawPolyline(line);
            const bool sideKnown = m_tool == Tool::HalfSection || m_stepsDone;
            if (sideKnown) {
                const double dx = path[1][0] - path[0][0], dy = path[1][1] - path[0][1], l = std::max(1e-9, std::hypot(dx, dy));
                const double side = flip ? -1.0 : 1.0;
                const QPointF look(-dy / l * side, dx / l * side);
                painter.setPen(QPen(blue, 2.0));
                std::vector<std::array<double, 2>> ends{path.front()};
                if (m_tool != Tool::HalfSection) {
                    ends.push_back(path.back());
                }
                for (std::size_t e = 0; e < ends.size(); ++e) {
                    const auto& end = ends[e];
                    QPointF sees = look;
                    if (e == 1) {
                        // The last leg looks its own way (an aligned section's second leg).
                        const auto& before = path[path.size() - 2];
                        const double ex = end[0] - before[0], ey = end[1] - before[1], el = std::max(1e-9, std::hypot(ex, ey));
                        sees = QPointF(-ey / el * side, ex / el * side);
                    }
                    const QPointF from = toScreen(end[0], end[1]);
                    const QPointF to = toScreen(end[0] + sees.x() * 8.0, end[1] + sees.y() * 8.0);
                    painter.drawLine(from, to);
                    painter.setBrush(blue);
                    painter.drawEllipse(to, 3.0, 3.0);
                }
            }
            painter.setBrush(blue);
            painter.setPen(Qt::NoPen);
            for (const QPointF& p : m_stepPoints) {
                painter.drawEllipse(toScreen(p.x(), p.y()), 3.5, 3.5);
            }
        }
    }
    if (m_shapeStarted && m_tool == Tool::Auxiliary) {
        const QColor blue(0x1f, 0x6f, 0xc5);
        painter.setPen(QPen(blue, 3.0));
        painter.drawLine(toScreen(m_shapeStart.x(), m_shapeStart.y()), toScreen(m_shapeEnd.x(), m_shapeEnd.y()));
        const double ex = m_shapeEnd.x() - m_shapeStart.x(), ey = m_shapeEnd.y() - m_shapeStart.y();
        const double l = std::max(1e-9, std::hypot(ex, ey));
        const bool right = ex * (m_shapeMouse.y() - m_shapeStart.y()) - ey * (m_shapeMouse.x() - m_shapeStart.x()) < 0.0;
        const double side = right ? -1.0 : 1.0;
        const QPointF look(-ey / l * side, ex / l * side);
        const QPointF mid((m_shapeStart.x() + m_shapeEnd.x()) / 2.0, (m_shapeStart.y() + m_shapeEnd.y()) / 2.0);
        painter.setPen(QPen(blue, 2.0));
        painter.drawLine(toScreen(mid.x() - look.x() * 20.0, mid.y() - look.y() * 20.0), toScreen(mid.x(), mid.y()));
        painter.setBrush(blue);
        painter.drawEllipse(toScreen(mid.x(), mid.y()), 3.0, 3.0);
    }
    if (m_shapeStarted && m_tool == Tool::Break) {
        const auto box = m_picture.views.find(m_shapeView);
        if (box != m_picture.views.end()) {
            const bool alongY = std::abs(m_shapeMouse.y() - m_shapeStart.y()) > std::abs(m_shapeMouse.x() - m_shapeStart.x());
            painter.setPen(QPen(QColor(0x1f, 0x6f, 0xc5), 2.0, Qt::DashLine));
            painter.setBrush(QColor(0x1f, 0x6f, 0xc5, 30));
            const QRectF band = alongY ? QRectF(toScreen(box->second[0], std::max(m_shapeStart.y(), m_shapeMouse.y())),
                                                toScreen(box->second[2], std::min(m_shapeStart.y(), m_shapeMouse.y())))
                                       : QRectF(toScreen(std::min(m_shapeStart.x(), m_shapeMouse.x()), box->second[3]),
                                                toScreen(std::max(m_shapeStart.x(), m_shapeMouse.x()), box->second[1]));
            painter.drawRect(band);
        }
    }
    if (m_shapeStarted && m_tool == Tool::Detail) {
        const double r = std::hypot(m_shapeMouse.x() - m_shapeStart.x(), m_shapeMouse.y() - m_shapeStart.y()) * m_zoom;
        painter.setPen(QPen(QColor(0x1f, 0x6f, 0xc5), 2.0, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(toScreen(m_shapeStart.x(), m_shapeStart.y()), r, r);
    }
    if (m_tool != Tool::None) {
        for (const Pick& pick : m_picks) {
            paintPick(painter, pick, QColor(0x1f, 0x6f, 0xc5));
        }
        if (m_hoverPick.kind != Pick::Kind::None) {
            paintPick(painter, m_hoverPick, QColor(0xe0, 0x7b, 0x00));
        }
    }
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
    m_cacheStale = true;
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
    if (event->button() == Qt::RightButton && makingSet() && !m_setPoints.empty() && !m_setDone) {
        finishSet();
        return;
    }
    if (event->button() == Qt::RightButton && m_tool == Tool::OffsetSection && m_shapeStarted && !m_stepsDone) {
        finishSteps();
        return;
    }
    if (sketching() && (event->button() == Qt::LeftButton || event->button() == Qt::RightButton)) {
        if (event->button() == Qt::RightButton) {
            if (m_tool == Tool::SketchPolyline && m_sketch.size() >= 2) {
                finishSketch(false);
            } else if (!m_sketch.empty()) {
                m_sketch.clear();
                update();
            } else {
                setTool(Tool::None);
                emit toolFinished();
            }
            return;
        }
        const Point2 at = sketchPoint(event->position(), event->modifiers());
        if (m_sketch.empty()) {
            m_sketchView = viewAt(event->position());
        } else if (m_tool == Tool::SketchPolyline && m_sketch.size() >= 3 &&
                   std::hypot(at.x - m_sketch.front().x, at.y - m_sketch.front().y) * m_zoom < 8.0) {
            finishSketch(true);  // back at the first point: closed
            return;
        }
        m_sketch.push_back(at);
        const std::size_t needed = m_tool == Tool::SketchText ? 1 : m_tool == Tool::SketchArc ? 3 : m_tool == Tool::SketchPolyline ? 0 : 2;
        if (needed != 0 && m_sketch.size() >= needed) {
            finishSketch(false);
        }
        update();
        return;
    }
    if (outlining() && (event->button() == Qt::LeftButton || event->button() == Qt::RightButton)) {
        const Point2 paper = toPaper(event->position());
        if (event->button() == Qt::RightButton) {
            if (!m_outline.empty()) {
                finishOutline();
                return;
            }
        } else {
            if (m_outline.empty()) {
                const Pick pick = pickAt(event->position());
                m_outlineView = pick.view != 0 ? pick.view : viewAt(event->position());
                if (m_outlineView == 0) {
                    emit hint(tr("Click on a view to start the outline."));
                    return;
                }
            } else if (m_outline.size() >= 3 && m_tool != Tool::WeldBead) {
                // Back at the first point: the outline is closed.
                const QPointF first = toScreen(m_outline.front().x(), m_outline.front().y());
                if (std::hypot(first.x() - event->position().x(), first.y() - event->position().y()) < 8.0) {
                    finishOutline();
                    return;
                }
            }
            // A weld follows the model: a corner of it snaps.
            Point2 at = paper;
            if (m_tool == Tool::WeldBead || m_tool == Tool::WeldSection) {
                const Pick near = pickAt(event->position());  // on the paper
                if (near.kind == Pick::Kind::Vertex && near.view == m_outlineView) {
                    at = {near.a[0], near.a[1]};
                }
            }
            m_outline.emplace_back(at.x, at.y);
            m_shapeMouse = QPointF(paper.x, paper.y);
            emit hint(m_outline.size() < 3 ? tr("Click the next corner of the outline.")
                                           : tr("Click the next corner; the first one, right-click or Enter closes the outline."));
            update();
            return;
        }
    }
    if (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton) {
        m_panning = true;
        m_panStart = event->position();
        return;
    }
    if (event->button() == Qt::LeftButton &&
        (m_tool == Tool::Section || m_tool == Tool::Detail || m_tool == Tool::Auxiliary || m_tool == Tool::Break ||
         m_tool == Tool::OffsetSection || m_tool == Tool::HalfSection || m_tool == Tool::AlignedSection)) {
        const Pick pick = pickAt(event->position());
        const Point2 paper = toPaper(event->position());
        if (!m_shapeStarted) {
            const ViewId view = pick.view != 0 ? pick.view : viewAt(event->position());
            if (view == 0 || m_picture.frames.find(view) == m_picture.frames.end()) {
                emit hint(tr("Click in a view."));
                return;
            }
            if (m_tool == Tool::Auxiliary) {
                if (pick.kind != Pick::Kind::Line) {
                    emit hint(tr("Click a straight edge: the view looks square to it."));
                    return;
                }
                m_shapeView = view;
                m_shapeStarted = true;
                m_shapeStart = QPointF(pick.a[0], pick.a[1]);
                m_shapeEnd = QPointF(pick.b[0], pick.b[1]);
                m_shapeMouse = QPointF(paper.x, paper.y);
                emit hint(tr("Move to the side to look from and click."));
                update();
                return;
            }
            // On a corner or the middle of a circle when one is near.
            std::array<double, 2> at{paper.x, paper.y};
            if (pick.kind == Pick::Kind::Vertex) {
                at = pick.a;
            } else if (pick.kind == Pick::Kind::Circle) {
                at = pick.centre;
            }
            m_shapeView = view;
            m_shapeStarted = true;
            m_shapeStart = QPointF(at[0], at[1]);
            m_shapeMouse = QPointF(paper.x, paper.y);
            if (m_tool == Tool::OffsetSection || m_tool == Tool::AlignedSection) {
                m_stepPoints = {m_shapeStart};
                m_stepsDone = false;
                emit hint(m_tool == Tool::AlignedSection
                              ? tr("Click the axis the line turns at (a circle's middle snaps).")
                              : tr("Click the next point the section goes through; right-click or Enter when all are in."));
                update();
                return;
            }
            emit hint(m_tool == Tool::Section || m_tool == Tool::HalfSection ? tr("Move to the side to look from and click.")
                      : m_tool == Tool::Break ? tr("Click the other end of the stretch to leave out.")
                                              : tr("Move out to the size of the circle and click."));
            update();
            return;
        }
        if ((m_tool == Tool::OffsetSection || m_tool == Tool::AlignedSection) && !m_stepsDone) {
            std::array<double, 2> at{paper.x, paper.y};
            if (pick.kind == Pick::Kind::Vertex) {
                at = pick.a;
            } else if (pick.kind == Pick::Kind::Circle) {
                at = pick.centre;
            }
            m_stepPoints.emplace_back(at[0], at[1]);
            if (m_tool == Tool::AlignedSection) {
                if (m_stepPoints.size() == 2) {
                    emit hint(tr("Click a point the second leg goes through."));
                } else {
                    m_stepsDone = true;
                    emit hint(tr("Move to the side to look from and click."));
                }
            }
            update();
            return;
        }
        const auto frame = m_picture.frames.find(m_shapeView);
        m_shapeStarted = false;
        if (frame == m_picture.frames.end()) {
            return;
        }
        m_shapeMouse = QPointF(paper.x, paper.y);
        const ViewId view = m_shapeView;
        if (m_tool == Tool::Auxiliary) {
            const double ex = m_shapeEnd.x() - m_shapeStart.x(), ey = m_shapeEnd.y() - m_shapeStart.y();
            const bool right = ex * (paper.y - m_shapeStart.y()) - ey * (paper.x - m_shapeStart.x()) < 0.0;
            setTool(Tool::None);
            emit toolFinished();
            emit auxiliaryRequested(view, frame->second.fromPaper(m_shapeStart.x(), m_shapeStart.y()),
                                    frame->second.fromPaper(m_shapeEnd.x(), m_shapeEnd.y()), right);
        } else if (m_tool == Tool::Break) {
            const bool alongY = std::abs(paper.y - m_shapeStart.y()) > std::abs(paper.x - m_shapeStart.x());
            const Point2 a = frame->second.fromPaper(m_shapeStart.x(), m_shapeStart.y());
            const Point2 b = frame->second.fromPaper(paper.x, paper.y);
            const double from = alongY ? std::min(a.y, b.y) : std::min(a.x, b.x);
            const double to = alongY ? std::max(a.y, b.y) : std::max(a.x, b.x);
            setTool(Tool::None);
            emit toolFinished();
            if (to - from > 1e-6) {
                emit breakRequested(view, alongY, from, to);
            }
        } else if (m_tool == Tool::OffsetSection || m_tool == Tool::HalfSection || m_tool == Tool::AlignedSection) {
            std::vector<std::array<double, 2>> path;
            bool flip = false;
            const bool half = m_tool == Tool::HalfSection;
            const bool aligned = m_tool == Tool::AlignedSection;
            if (sectionPath(path, flip) && (!aligned || path.size() == 3)) {
                if (half) {
                    path.pop_back();
                }
                std::vector<Point2> points;
                for (const auto& p : path) {
                    points.push_back(frame->second.fromPaper(p[0], p[1]));
                }
                m_stepPoints.clear();
                m_stepsDone = false;
                setTool(Tool::None);
                emit toolFinished();
                emit sectionPathRequested(view, points, flip, half, aligned);
            }
        } else if (m_tool == Tool::Section) {
            std::array<double, 2> a{}, b{};
            bool flip = false;
            if (sectionLine(a, b, flip)) {
                setTool(Tool::None);
                emit toolFinished();
                emit sectionRequested(view, frame->second.fromPaper(a[0], a[1]), frame->second.fromPaper(b[0], b[1]), flip);
            }
        } else {
            const double radius = std::hypot(paper.x - m_shapeStart.x(), paper.y - m_shapeStart.y());
            if (radius > 0.5) {
                setTool(Tool::None);
                emit toolFinished();
                emit detailRequested(view, frame->second.fromPaper(m_shapeStart.x(), m_shapeStart.y()), radius / frame->second.scale);
            }
        }
        update();
        return;
    }
    if (event->button() == Qt::LeftButton && makingSet()) {
        const Point2 paper = toPaper(event->position());
        if (m_setDone) {
            const auto set = setFor(paper);
            if (!set.empty()) {
                const QString name = m_tool == Tool::Baseline ? tr("Baseline dimensions")
                                     : m_tool == Tool::Chain  ? tr("Chain dimensions")
                                                              : tr("Ordinate dimensions");
                m_setPoints.clear();
                m_setDone = false;
                emit annotationsPlaced(set, name);
                emit hint(tr("Click the first point (the base); right-click or Enter when all are in. Esc ends."));
            }
            update();
            return;
        }
        const Pick pick = pickAt(event->position());
        std::array<double, 2> at{};
        if (pick.kind == Pick::Kind::Vertex) {
            at = pick.a;
        } else if (pick.kind == Pick::Kind::Circle) {
            at = pick.centre;
        } else if (pick.kind == Pick::Kind::Line) {
            // The nearer end of the edge.
            const bool first = std::hypot(pick.a[0] - paper.x, pick.a[1] - paper.y) <= std::hypot(pick.b[0] - paper.x, pick.b[1] - paper.y);
            at = first ? pick.a : pick.b;
        } else {
            emit hint(tr("Pick a corner, a circle or the end of an edge."));
            return;
        }
        if (m_setPoints.empty()) {
            m_setView = pick.view;
        } else if (pick.view != m_setView) {
            emit hint(tr("Pick the points in one view."));
            return;
        }
        m_setPoints.push_back({at[0], at[1]});
        emit hint(m_setPoints.size() == 1 ? tr("Click the next point; right-click or Enter when all are in.")
                                          : tr("Click the next point, or right-click or press Enter to place the dimensions."));
        update();
        return;
    }
    if (event->button() == Qt::LeftButton && m_tool == Tool::HideCentre) {
        const Point2 paper = toPaper(event->position());
        const ctrl3d::geom::SheetPicture::Centre* best = nullptr;
        double area = 1e300;
        const double slack = 1.5 / std::max(m_zoom, 1e-9) * 4.0;
        for (const auto& centre : m_picture.centres) {
            const auto& b = centre.box;
            if (paper.x >= b[0] - slack && paper.x <= b[2] + slack && paper.y >= b[1] - slack && paper.y <= b[3] + slack) {
                const double size = (b[2] - b[0] + 0.1) * (b[3] - b[1] + 0.1);
                if (size < area) {
                    area = size;
                    best = &centre;
                }
            }
        }
        if (best == nullptr) {
            emit hint(tr("Click on a centre mark or centre line."));
            return;
        }
        emit hideCentreRequested(best->view, best->middle);
        return;
    }
    if (event->button() == Qt::LeftButton && (m_tool == Tool::Dimension || m_tool == Tool::Chamfer || m_tool == Tool::CentreLine)) {
        Pick pick = pickAt(event->position());
        if (m_tool == Tool::Chamfer && pick.kind != Pick::Kind::Line) {
            pick = Pick{};  // a chamfer is between two edges
        }
        const bool second = m_picks.size() == 1 && pick.kind != Pick::Kind::None && pick.view == m_picks.front().view &&
                            !(pick == m_picks.front());
        if (pick.kind != Pick::Kind::None && (m_picks.empty() || second)) {
            m_picks.push_back(pick);
            m_preview = dimensionFor(m_picks, toPaper(event->position()));
            if (m_tool == Tool::CentreLine) {
                if (m_preview) {
                    ctrl3d::core::Annotation made = *m_preview;
                    made.id = 0;
                    m_picks.clear();
                    m_preview.reset();
                    emit annotationPlaced(made);
                    emit hint(tr("Pick two edges, or two holes or points, for the next centre line."));
                } else {
                    emit hint(m_picks.size() == 1 ? tr("Pick the second edge, hole or point.")
                                                  : tr("Those make no centre line; pick again."));
                    if (m_picks.size() >= 2) {
                        m_picks.clear();
                    }
                }
                update();
                return;
            }
            if (m_tool == Tool::Chamfer) {
                emit hint(m_preview ? tr("Click where the chamfer's value goes.")
                                    : tr("Pick the edge the chamfer cuts (an axis or a face's edge)."));
            } else {
                emit hint(m_preview ? tr("Click where the dimension goes, or pick a second edge or point.")
                                    : tr("Pick a second point, edge or circle."));
            }
        } else if (m_preview) {
            ctrl3d::core::Annotation made = *m_preview;
            made.id = 0;
            m_picks.clear();
            m_preview.reset();
            emit annotationPlaced(made);
            emit hint(tr("Pick an edge, a circle or a point to dimension. Esc ends."));
        }
        update();
        return;
    }
    if (event->button() == Qt::LeftButton &&
        (m_tool == Tool::Note || m_tool == Tool::Surface || m_tool == Tool::Balloon || m_tool == Tool::HoleTable ||
        m_tool == Tool::Geometric || m_tool == Tool::Datum || m_tool == Tool::Weld || m_tool == Tool::RevisionMark ||
         m_tool == Tool::HoleCallout)) {
        const Pick pick = pickAt(event->position());
        const Point2 paper = toPaper(event->position());
        if (!m_noteHasTip) {
            ViewId view = pick.view != 0 ? pick.view : viewAt(event->position());
            const auto frame = m_picture.frames.find(view);
            if (view == 0 || frame == m_picture.frames.end()) {
                emit hint(tr("Click on a view: a note belongs to one."));
                return;
            }
            // The leader's arrow on what was picked, else no leader: the text goes where clicked.
            std::array<double, 2> tip{paper.x, paper.y};
            if (m_tool == Tool::HoleCallout) {
                // In the hole or on its circle: the model finds the hole round the point.
            } else if (pick.kind == Pick::Kind::Vertex) {
                tip = pick.a;
            } else if (pick.kind == Pick::Kind::Circle) {
                const double dx = paper.x - pick.centre[0], dy = paper.y - pick.centre[1];
                const double l = std::max(1e-9, std::hypot(dx, dy));
                tip = {pick.centre[0] + dx / l * pick.radius, pick.centre[1] + dy / l * pick.radius};
            } else if (pick.kind == Pick::Kind::Line) {
                const double ex = pick.b[0] - pick.a[0], ey = pick.b[1] - pick.a[1];
                const double t = std::clamp(((paper.x - pick.a[0]) * ex + (paper.y - pick.a[1]) * ey) /
                                                std::max(1e-12, ex * ex + ey * ey), 0.0, 1.0);
                tip = {pick.a[0] + t * ex, pick.a[1] + t * ey};
            } else if (m_tool == Tool::HoleTable) {
                // The origin where clicked.
            } else {
                if (m_tool == Tool::Balloon) {
                    emit hint(tr("Click an edge or a corner of the part the balloon points at."));
                    return;
                }
                if (m_tool == Tool::Datum) {
                    emit hint(tr("Click the edge of the datum feature."));
                    return;
                }
                if (m_tool == Tool::Weld) {
                    emit hint(tr("Click an edge of the joint the weld is on."));
                    return;
                }
                emit symbolRequested(m_tool, view, false, {}, frame->second.fromPaper(paper.x, paper.y));
                return;
            }
            if (m_tool == Tool::Surface) {
                // The symbol stands on the surface clicked.
                emit symbolRequested(m_tool, view, false, {}, frame->second.fromPaper(tip[0], tip[1]));
                return;
            }
            m_noteHasTip = true;
            m_noteView = view;
            m_noteTip = frame->second.fromPaper(tip[0], tip[1]);
            emit hint(tr("Click where the text goes."));
        } else {
            const auto frame = m_picture.frames.find(m_noteView);
            if (frame != m_picture.frames.end()) {
                const ViewId view = m_noteView;
                const Point2 tip = m_noteTip;
                m_noteHasTip = false;
                m_preview.reset();
                emit symbolRequested(m_tool, view, true, tip, frame->second.fromPaper(paper.x, paper.y));
            }
        }
        update();
        return;
    }
    if (event->button() == Qt::LeftButton) {
        if (const ctrl3d::core::AnnotationId annotation = annotationAt(event->position()); annotation != 0) {
            m_selectedAnnotation = annotation;
            m_selected = 0;
            emit annotationSelected(annotation);
            m_draggingAnnotation = annotation;
            m_dragStart = event->position();
            m_dragShift = {};
            m_dragMoved = false;
            update();
            return;
        }
        if (m_selectedAnnotation != 0) {
            m_selectedAnnotation = 0;
            emit annotationSelected(0);
        }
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
    if (m_tool == Tool::Section || m_tool == Tool::Detail || m_tool == Tool::Auxiliary || m_tool == Tool::Break ||
        m_tool == Tool::OffsetSection || m_tool == Tool::HalfSection || m_tool == Tool::AlignedSection) {
        m_hoverPick = m_shapeStarted ? Pick{} : pickAt(event->position());
        m_shapeMouse = QPointF(paper.x, paper.y);
        update();
        return;
    }
    if (makingSet()) {
        m_hoverPick = m_setDone ? Pick{} : pickAt(event->position());
        m_shapeMouse = QPointF(paper.x, paper.y);
        update();
        return;
    }
    if (sketching()) {
        m_sketchMouse = sketchPoint(event->position(), event->modifiers());
        if (!m_sketch.empty()) {
            update();
        }
        return;
    }
    if (outlining()) {
        m_shapeMouse = QPointF(paper.x, paper.y);
        if (!m_outline.empty()) {
            update();
        }
        return;
    }
    if (m_tool == Tool::Dimension || m_tool == Tool::Chamfer || m_tool == Tool::CentreLine) {
        m_hoverPick = m_picks.size() < 2 ? pickAt(event->position()) : Pick{};
        if (m_tool == Tool::Chamfer && m_hoverPick.kind != Pick::Kind::Line) {
            m_hoverPick = Pick{};
        }
        m_preview = m_picks.empty() ? std::nullopt : dimensionFor(m_picks, paper);
        update();
        return;
    }
    if (m_tool == Tool::Note || m_tool == Tool::Surface || m_tool == Tool::Balloon || m_tool == Tool::HoleTable ||
        m_tool == Tool::Geometric || m_tool == Tool::Datum || m_tool == Tool::Weld || m_tool == Tool::RevisionMark ||
        m_tool == Tool::HoleCallout) {
        m_hoverPick = m_noteHasTip ? Pick{} : pickAt(event->position());
        if (m_noteHasTip) {
            if (const auto frame = m_picture.frames.find(m_noteView); frame != m_picture.frames.end()) {
                ctrl3d::core::Annotation note;
                const bool balloon = m_tool == Tool::Balloon;
                note.kind = balloon ? ctrl3d::core::AnnotationKind::Balloon : ctrl3d::core::AnnotationKind::Note;
                note.view = m_noteView;
                note.points = {m_noteTip};
                note.place = frame->second.fromPaper(paper.x, paper.y);
                note.text = balloon ? "?" : "...";
                if (m_tool == Tool::Datum) {
                    note.kind = ctrl3d::core::AnnotationKind::Datum;
                    note.text = "?";
                } else if (m_tool == Tool::Geometric) {
                    note.kind = ctrl3d::core::AnnotationKind::Geometric;
                    note.upper = 0.05;
                } else if (m_tool == Tool::HoleCallout) {
                    note.text = "\xE2\x8C\x80 ...";
                } else if (m_tool == Tool::RevisionMark) {
                    note.kind = ctrl3d::core::AnnotationKind::RevisionMark;
                    note.text = "?";
                } else if (m_tool == Tool::Weld) {
                    note.kind = ctrl3d::core::AnnotationKind::Weld;
                    note.text.clear();
                    note.weldArrow.kind = ctrl3d::core::WeldKind::Fillet;
                }
                m_preview = note;
            }
        }
        update();
        return;
    }
    if (m_draggingAnnotation != 0) {
        if (!m_dragMoved && std::hypot(event->position().x() - m_dragStart.x(), event->position().y() - m_dragStart.y()) < 4.0) {
            return;
        }
        m_dragMoved = true;
        QPointF delta = (event->position() - m_dragStart) / m_zoom;
        delta.setY(-delta.y());
        m_dragShift = delta;
        const ctrl3d::core::Annotation* annotation = m_drawing.findAnnotation(m_draggingAnnotation);
        const auto frame = annotation != nullptr ? m_picture.frames.find(annotation->view) : m_picture.frames.end();
        if (annotation != nullptr && frame != m_picture.frames.end()) {
            ctrl3d::core::Annotation moved = *annotation;
            moved.place.x += delta.x() / frame->second.scale;
            moved.place.y += delta.y() / frame->second.scale;
            m_preview = moved;
        }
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
        if (const ctrl3d::core::DrawingView* view = m_drawing.findView(m_dragging); view != nullptr && view->projected()) {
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
    const ctrl3d::core::AnnotationId overAnnotation = annotationAt(event->position());
    if (overAnnotation != m_hoveredAnnotation) {
        m_hoveredAnnotation = overAnnotation;
        update();
    }
    const ViewId hovered = overAnnotation != 0 ? 0 : viewAt(event->position());
    if (overAnnotation != 0) {
        setCursor(Qt::SizeAllCursor);
    }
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
        if (event->button() == Qt::RightButton && m_tool != Tool::None &&
            std::hypot(event->position().x() - m_pressAt.x(), event->position().y() - m_pressAt.y()) < 4.0) {
            // In a tool a right click takes back what was picked, or ends the tool.
            if (!m_picks.empty() || m_noteHasTip || m_shapeStarted) {
                m_picks.clear();
                m_noteHasTip = false;
                m_shapeStarted = false;
                m_preview.reset();
                update();
            } else {
                setTool(Tool::None);
                emit toolFinished();
            }
            return;
        }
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
    if (m_draggingAnnotation != 0) {
        const ctrl3d::core::AnnotationId id = m_draggingAnnotation;
        const bool moved = m_dragMoved;
        m_draggingAnnotation = 0;
        m_dragMoved = false;
        const std::optional<ctrl3d::core::Annotation> placed = m_preview;
        m_preview.reset();
        if (moved && placed) {
            emit annotationMoved(id, placed->place);
        }
        update();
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
                if (!view->projected()) {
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

Point2 DrawingWidget::sketchPoint(const QPointF& point, Qt::KeyboardModifiers modifiers) const {
    Point2 at = toPaper(point);
    const double reach = 8.0 / std::max(m_zoom, 1e-6);
    double best = reach;
    bool snapped = false;
    const Pick near = pickAt(point);
    if (near.kind == Pick::Kind::Vertex) {
        at = {near.a[0], near.a[1]};
        snapped = true;
        best = 0.0;
    }
    // The ends of shapes drawn before, and the middles of their circles.
    for (const ctrl3d::geom::DrawingItem& item : m_picture.items) {
        if (item.layer != "SKETCH" || best == 0.0) {
            continue;
        }
        std::vector<std::array<double, 2>> ends = item.points;
        if (item.kind == ctrl3d::geom::DrawingItem::Kind::Circle || item.kind == ctrl3d::geom::DrawingItem::Kind::Arc) {
            ends.push_back(item.centre);
            if (item.kind == ctrl3d::geom::DrawingItem::Kind::Arc) {
                ends.push_back({item.centre[0] + item.radius * std::cos(item.from), item.centre[1] + item.radius * std::sin(item.from)});
                ends.push_back({item.centre[0] + item.radius * std::cos(item.to), item.centre[1] + item.radius * std::sin(item.to)});
            }
        }
        const Point2 mouse = toPaper(point);
        for (const auto& end : ends) {
            const double away = std::hypot(end[0] - mouse.x, end[1] - mouse.y);
            if (away < best) {
                best = away;
                at = {end[0], end[1]};
                snapped = true;
            }
        }
    }
    if (!snapped && (modifiers & Qt::ShiftModifier) && !m_sketch.empty()) {
        const Point2& last = m_sketch.back();
        if (std::abs(at.x - last.x) >= std::abs(at.y - last.y)) {
            at.y = last.y;
        } else {
            at.x = last.x;
        }
    }
    return at;
}

void DrawingWidget::finishSketch(bool closed) {
    using ctrl3d::core::SketchShape;
    const SketchShape shape = m_tool == Tool::SketchLine        ? SketchShape::Line
                              : m_tool == Tool::SketchPolyline  ? SketchShape::Polyline
                              : m_tool == Tool::SketchRectangle ? SketchShape::Rectangle
                              : m_tool == Tool::SketchCircle    ? SketchShape::Circle
                              : m_tool == Tool::SketchArc       ? SketchShape::Arc
                                                                : SketchShape::Text;
    std::vector<Point2> points = std::move(m_sketch);
    m_sketch.clear();
    const ctrl3d::core::ViewId view = m_sketchView;
    update();
    // One after another until Esc.
    emit sketchRequested(shape, view, std::move(points), closed);
}

void DrawingWidget::finishOutline() {
    const auto frame = m_picture.frames.find(m_outlineView);
    const std::size_t least = m_tool == Tool::WeldBead ? 2 : 3;
    if (m_outline.size() < least || frame == m_picture.frames.end()) {
        emit hint(least == 2 ? tr("A weld bead takes two points or more.") : tr("An outline takes three corners or more."));
        return;
    }
    std::vector<Point2> outline;
    for (const QPointF& p : m_outline) {
        outline.push_back(frame->second.fromPaper(p.x(), p.y()));
    }
    const ViewId view = m_outlineView;
    const Tool used = m_tool;
    const bool crop = m_tool == Tool::CropView;
    m_outline.clear();
    m_outlineView = 0;
    if (used == Tool::WeldBead || used == Tool::WeldSection) {
        // One weld after another until Esc.
        emit weldBeadRequested(view, std::move(outline), used == Tool::WeldSection);
        update();
        return;
    }
    setTool(Tool::None);
    emit toolFinished();
    if (crop) {
        emit cropRequested(view, std::move(outline));
    } else {
        emit brokenOutRequested(view, std::move(outline));
    }
    update();
}

void DrawingWidget::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && outlining() && m_outline.size() >= 3) {
        finishOutline();
        return;
    }
    if (event->button() == Qt::LeftButton && makingSet() && !m_setPoints.empty() && !m_setDone) {
        finishSet();
        return;
    }
    if (event->button() == Qt::LeftButton && m_tool == Tool::OffsetSection && m_shapeStarted && !m_stepsDone) {
        finishSteps();
        return;
    }
    if (event->button() == Qt::MiddleButton) {
        fit();
        return;
    }
    if (event->button() == Qt::LeftButton && m_tool == Tool::None) {
        if (const ctrl3d::core::AnnotationId annotation = annotationAt(event->position()); annotation != 0) {
            emit annotationDoubleClicked(annotation);
            return;
        }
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
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && makingSet() && !m_setPoints.empty() && !m_setDone) {
        finishSet();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && m_tool == Tool::OffsetSection && m_shapeStarted &&
        !m_stepsDone) {
        finishSteps();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && outlining() &&
        !m_outline.empty()) {
        finishOutline();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && m_tool == Tool::SketchPolyline && m_sketch.size() >= 2) {
        finishSketch(false);
        return;
    }
    if (event->key() == Qt::Key_Escape && sketching() && !m_sketch.empty()) {
        m_sketch.clear();
        update();
        return;
    }
    if (event->key() == Qt::Key_Escape && outlining() && !m_outline.empty()) {
        m_outline.clear();
        m_outlineView = 0;
        update();
        return;
    }
    if (event->key() == Qt::Key_Escape && m_tool != Tool::None) {
        if (m_shapeStarted) {
            m_shapeStarted = false;
            m_stepPoints.clear();
            m_stepsDone = false;
            update();
        } else if (!m_setPoints.empty()) {
            m_setPoints.clear();
            m_setDone = false;
            update();
        } else if (!m_picks.empty() || m_noteHasTip) {
            m_picks.clear();
            m_noteHasTip = false;
            m_preview.reset();
            update();
        } else {
            setTool(Tool::None);
            emit toolFinished();
        }
        return;
    }
    if ((event->key() == Qt::Key_Delete || event->key() == Qt::Key_Backspace) && m_selectedAnnotation != 0) {
        emit annotationDeleteRequested(m_selectedAnnotation);
        return;
    }
    if (event->key() == Qt::Key_Escape) {
        if (m_selectedAnnotation != 0) {
            m_selectedAnnotation = 0;
            emit annotationSelected(0);
            update();
            return;
        }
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

// ---------------------------------------------------------------------------
// Dimensioning

bool DrawingWidget::Pick::operator==(const Pick& other) const {
    return kind == other.kind && view == other.view && a == other.a && b == other.b && centre == other.centre &&
           std::abs(radius - other.radius) < 1e-9;
}

void DrawingWidget::setTool(Tool tool) {
    m_tool = tool;
    m_picks.clear();
    m_hoverPick = {};
    m_preview.reset();
    m_noteHasTip = false;
    m_shapeStarted = false;
    m_stepPoints.clear();
    m_stepsDone = false;
    m_setPoints.clear();
    m_setDone = false;
    m_outline.clear();
    m_outlineView = 0;
    m_sketch.clear();
    if (tool != Tool::None) {
        setCursor(Qt::CrossCursor);
        setFocus();
        emit hint(tool == Tool::Auxiliary   ? tr("Click a straight edge: the view looks square to it.")
                  : tool == Tool::Break     ? tr("Click one end of the stretch of the view to leave out.")
                  : tool == Tool::Geometric ? tr("Click the feature the tolerance is for (an edge or a circle), then where the frame goes. Esc ends.")
                  : tool == Tool::Datum ? tr("Click the edge of the datum feature, then where its letter goes. Esc ends.")
                  : tool == Tool::HoleCallout ? tr("Click a hole seen end on, then where its callout goes. Esc ends.")
                  : tool == Tool::RevisionMark ? tr("Click where the drawing was changed (or empty paper for no leader), then where the mark goes. Esc ends.")
                  : tool == Tool::Weld ? tr("Click the joint the arrow points at, then where the reference line starts. Esc ends.")
                  : tool == Tool::HoleTable ? tr("Click the origin the holes are measured from (a corner snaps), then where the table goes.")
                  : tool == Tool::Section  ? tr("Click a point the section goes through (a corner or a circle's middle snaps).")
                  : tool == Tool::AlignedSection ? tr("Click a point the first leg goes through (a hole's middle snaps).")
                  : tool == Tool::OffsetSection ? tr("Click the first point the section goes through (a corner or a circle's middle snaps).")
                  : tool == Tool::HalfSection ? tr("Click the axis the part is alike about (a circle's middle snaps).")
                  : tool == Tool::Chain ? tr("Click the points in a row; right-click or Enter when all are in. Esc ends.")
                  : tool == Tool::Baseline || tool == Tool::Ordinate
                      ? tr("Click the first point (the base); right-click or Enter when all are in. Esc ends.")
                  : tool == Tool::Detail ? tr("Click the middle of the circle around the detail.")
                  : tool == Tool::Dimension ? tr("Pick an edge, a circle or a point to dimension. Esc ends.")
                  : tool == Tool::SketchLine ? tr("Click where the line starts and where it ends (corners snap, Shift: level or plumb). Esc ends.")
                  : tool == Tool::SketchPolyline ? tr("Click the points of the line (corners snap, Shift: level or plumb); the first point closes it, right-click or Enter ends it. Esc ends.")
                  : tool == Tool::SketchRectangle ? tr("Click two opposite corners. Esc ends.")
                  : tool == Tool::SketchCircle ? tr("Click the middle, then a point on the circle. Esc ends.")
                  : tool == Tool::SketchArc ? tr("Click the middle, where the arc starts, then where it ends (counter-clockwise). Esc ends.")
                  : tool == Tool::SketchText ? tr("Click where the text goes. Esc ends.")
                  : tool == Tool::WeldBead ? tr("Click along the joint (corners snap); right-click or Enter ends the bead. Esc ends.")
                  : tool == Tool::WeldSection ? tr("Click the corners of the weld seen cut (corners snap); the first corner, right-click or Enter closes it. Esc ends.")
                  : tool == Tool::CropView ? tr("Click the corners of the part of a view to keep; the first corner, right-click or Enter closes it. Esc ends.")
                  : tool == Tool::CentreLine ? tr("Pick two edges (a line along their middle) or two holes or points (a line between them). Esc ends.")
                  : tool == Tool::HideCentre ? tr("Click centre marks and centre lines to take them away. Esc ends.")
                  : tool == Tool::BrokenOut ? tr("Click the corners of the area to cut open on a view; the first corner, right-click or Enter closes it. Esc ends.")
                  : tool == Tool::Chamfer ? tr("Pick the chamfer's edge, then the edge it cuts, then where its value goes. Esc ends.")
                  : tool == Tool::Surface ? tr("Click the edge of the surface the symbol is for. Esc ends.")
                  : tool == Tool::Balloon ? tr("Click the part the balloon points at, then where the balloon goes. Esc ends.")
                                          : tr("Click what the note points at, or in a view for a note without a leader."));
    } else {
        unsetCursor();
    }
    update();
}

void DrawingWidget::setSelectedAnnotation(ctrl3d::core::AnnotationId id) {
    m_selectedAnnotation = id;
    update();
}

ctrl3d::core::AnnotationId DrawingWidget::annotationAt(const QPointF& point) const {
    const Point2 paper = toPaper(point);
    ctrl3d::core::AnnotationId best = 0;
    double bestArea = 1e300;
    for (const auto& [id, box] : m_picture.annotations) {
        if (paper.x >= box[0] && paper.x <= box[2] && paper.y >= box[1] && paper.y <= box[3]) {
            const double area = (box[2] - box[0]) * (box[3] - box[1]);
            if (area < bestArea) {
                bestArea = area;
                best = id;
            }
        }
    }
    if (best == 0) {
        return 0;
    }
    // Inside the box is not enough for a long dimension lying across a view: near one of its strokes.
    const double reach = 5.0 / m_zoom;
    for (const Item& item : m_picture.items) {
        if (item.annotation != best) {
            continue;
        }
        if (item.kind == Item::Kind::Text) {
            if (std::hypot(item.points[0][0] - paper.x, item.points[0][1] - paper.y) < item.height * 0.75 * std::max<std::size_t>(item.text.size(), 2) / 2.0 + 2.0) {
                return best;
            }
            continue;
        }
        if (item.kind == Item::Kind::Circle) {
            if (std::hypot(paper.x - item.centre[0], paper.y - item.centre[1]) < item.radius + reach) {
                return best;
            }
            continue;
        }
        if (item.kind == Item::Kind::Arc) {
            if (std::abs(std::hypot(paper.x - item.centre[0], paper.y - item.centre[1]) - item.radius) < reach) {
                return best;
            }
            continue;
        }
        for (std::size_t i = 0; i + 1 < item.points.size(); ++i) {
            const auto& a = item.points[i];
            const auto& b = item.points[i + 1];
            const double ex = b[0] - a[0], ey = b[1] - a[1];
            const double t = std::clamp(((paper.x - a[0]) * ex + (paper.y - a[1]) * ey) / std::max(1e-12, ex * ex + ey * ey), 0.0, 1.0);
            if (std::hypot(a[0] + t * ex - paper.x, a[1] + t * ey - paper.y) < reach) {
                return best;
            }
        }
    }
    return 0;
}

DrawingWidget::Pick DrawingWidget::pickAt(const QPointF& point) const {
    const Point2 paper = toPaper(point);
    const double reach = 7.0 / m_zoom;
    Pick best;
    double bestDistance = reach;
    Pick corner;
    double cornerDistance = reach;
    const auto vertex = [&](ViewId view, std::array<double, 2> p) {
        const double d = std::hypot(p[0] - paper.x, p[1] - paper.y);
        if (d < cornerDistance) {
            cornerDistance = d;
            corner = Pick{};
            corner.kind = Pick::Kind::Vertex;
            corner.view = view;
            corner.a = p;
        }
    };
    for (const Item& item : m_picture.items) {
        if (item.view == 0 || item.annotation != 0 || item.kind == Item::Kind::Text || item.filled || item.layer == "CENTER" ||
            item.layer == "VIEWS" || m_picture.frames.find(item.view) == m_picture.frames.end()) {
            continue;
        }
        switch (item.kind) {
            case Item::Kind::Line: {
                const auto& a = item.points[0];
                const auto& b = item.points[1];
                vertex(item.view, a);
                vertex(item.view, b);
                const double ex = b[0] - a[0], ey = b[1] - a[1];
                const double t = std::clamp(((paper.x - a[0]) * ex + (paper.y - a[1]) * ey) / std::max(1e-12, ex * ex + ey * ey), 0.0, 1.0);
                const double d = std::hypot(a[0] + t * ex - paper.x, a[1] + t * ey - paper.y);
                if (d < bestDistance) {
                    bestDistance = d;
                    best = Pick{};
                    best.kind = Pick::Kind::Line;
                    best.view = item.view;
                    best.a = a;
                    best.b = b;
                }
                break;
            }
            case Item::Kind::Polyline:
                if (!item.points.empty()) {
                    vertex(item.view, item.points.front());
                    vertex(item.view, item.points.back());
                }
                break;
            case Item::Kind::Circle:
            case Item::Kind::Arc: {
                const bool whole = item.kind == Item::Kind::Circle;
                if (!whole) {
                    vertex(item.view, {item.centre[0] + item.radius * std::cos(item.from), item.centre[1] + item.radius * std::sin(item.from)});
                    vertex(item.view, {item.centre[0] + item.radius * std::cos(item.to), item.centre[1] + item.radius * std::sin(item.to)});
                }
                const double fromCentre = std::hypot(paper.x - item.centre[0], paper.y - item.centre[1]);
                double d = std::abs(fromCentre - item.radius);
                if (!whole) {
                    double a = std::atan2(paper.y - item.centre[1], paper.x - item.centre[0]);
                    while (a < item.from) a += 2.0 * kPi;
                    if (a > item.to) d = 1e9;
                }
                d = std::min(d, fromCentre);  // its centre picks it too
                if (d < bestDistance) {
                    bestDistance = d;
                    best = Pick{};
                    best.kind = Pick::Kind::Circle;
                    best.view = item.view;
                    best.centre = item.centre;
                    best.radius = item.radius;
                    best.whole = whole;
                }
                break;
            }
            case Item::Kind::Text:
            case Item::Kind::Image:
                break;
        }
    }
    // A corner wins when the mouse is on it.
    if (corner.kind != Pick::Kind::None && cornerDistance < reach * 0.8) {
        return corner;
    }
    return best;
}

std::optional<ctrl3d::core::Annotation> DrawingWidget::dimensionFor(const std::vector<Pick>& picks, const Point2& paper) const {
    using ctrl3d::core::AnnotationKind;
    if (picks.empty()) {
        return std::nullopt;
    }
    const auto frame = m_picture.frames.find(picks.front().view);
    if (frame == m_picture.frames.end()) {
        return std::nullopt;
    }
    const auto& f = frame->second;
    const auto plane = [&](const std::array<double, 2>& p) { return f.fromPaper(p[0], p[1]); };
    ctrl3d::core::Annotation made;
    made.view = picks.front().view;
    made.place = f.fromPaper(paper.x, paper.y);
    if (m_tool == Tool::CentreLine) {
        if (picks.size() < 2) {
            return std::nullopt;
        }
        made.kind = AnnotationKind::CentreLine;
        // A point in a hole or on its circle stands for the hole's middle.
        const auto spot = [&](const Pick& p) {
            std::array<double, 2> at = p.kind == Pick::Kind::Circle ? p.centre : p.a;
            double best = 1e300;
            for (const auto& item : m_picture.items) {
                if (item.view != p.view || item.annotation != 0 || item.radius <= 0.0 ||
                    (item.kind != ctrl3d::geom::DrawingItem::Kind::Circle && item.kind != ctrl3d::geom::DrawingItem::Kind::Arc)) {
                    continue;
                }
                const double off = std::hypot(item.centre[0] - at[0], item.centre[1] - at[1]);
                if (off <= item.radius * 1.05 + 1e-6 && item.radius < best) {
                    best = item.radius;
                    at = item.centre;
                }
            }
            return at;
        };
        if (picks[0].kind == Pick::Kind::Line && picks[1].kind == Pick::Kind::Line) {
            made.points = {plane(picks[0].a), plane(picks[0].b), plane(picks[1].a), plane(picks[1].b)};
        } else if (picks[0].kind != Pick::Kind::Line && picks[1].kind != Pick::Kind::Line) {
            made.points = {plane(spot(picks[0])), plane(spot(picks[1]))};
            if (std::hypot(made.points[0].x - made.points[1].x, made.points[0].y - made.points[1].y) < 1e-9) {
                return std::nullopt;
            }
        } else {
            return std::nullopt;
        }
        made.place = made.points[0];
        return made;
    }
    if (m_tool == Tool::Chamfer) {
        if (picks.size() < 2 || picks[0].kind != Pick::Kind::Line || picks[1].kind != Pick::Kind::Line) {
            return std::nullopt;
        }
        made.kind = AnnotationKind::Chamfer;
        made.points = {plane(picks[0].a), plane(picks[0].b), plane(picks[1].a), plane(picks[1].b)};
        if (!ctrl3d::core::chamferSize(made)) {
            return std::nullopt;
        }
        return made;
    }
    // Horizontal, vertical or aligned by where the mouse is against the two points (paper).
    const auto linear = [&](std::array<double, 2> a, std::array<double, 2> b) {
        made.points = {plane(a), plane(b)};
        const double eps = 1e-6;
        if (std::abs(a[0] - b[0]) < eps) {
            made.kind = AnnotationKind::Vertical;
        } else if (std::abs(a[1] - b[1]) < eps) {
            made.kind = AnnotationKind::Horizontal;
        } else {
            const bool withinX = paper.x >= std::min(a[0], b[0]) && paper.x <= std::max(a[0], b[0]);
            const bool withinY = paper.y >= std::min(a[1], b[1]) && paper.y <= std::max(a[1], b[1]);
            made.kind = withinX && !withinY   ? AnnotationKind::Horizontal
                        : withinY && !withinX ? AnnotationKind::Vertical
                                              : AnnotationKind::Aligned;
        }
    };
    const auto pointOf = [](const Pick& pick) { return pick.kind == Pick::Kind::Circle ? pick.centre : pick.a; };
    const auto foot = [](std::array<double, 2> p, const Pick& line) {
        const double ex = line.b[0] - line.a[0], ey = line.b[1] - line.a[1];
        const double t = ((p[0] - line.a[0]) * ex + (p[1] - line.a[1]) * ey) / std::max(1e-12, ex * ex + ey * ey);
        return std::array<double, 2>{line.a[0] + t * ex, line.a[1] + t * ey};
    };
    const Pick& first = picks.front();
    if (picks.size() == 1) {
        if (first.kind == Pick::Kind::Circle) {
            made.kind = first.whole ? AnnotationKind::Diameter : AnnotationKind::Radius;
            made.centre = plane(first.centre);
            made.radius = first.radius / f.scale;
            // Holes alike in the view: "4× ⌀10".
            if (first.whole) {
                int alike = 0;
                std::vector<std::array<double, 2>> centres;
                for (const Item& item : m_picture.items) {
                    if (item.view == first.view && item.annotation == 0 && item.kind == Item::Kind::Circle && item.pen == Pen::Visible &&
                        std::abs(item.radius - first.radius) < 1e-6 &&
                        std::none_of(centres.begin(), centres.end(), [&](const auto& c) {
                            return std::hypot(c[0] - item.centre[0], c[1] - item.centre[1]) < 1e-6;
                        })) {
                        centres.push_back(item.centre);
                        ++alike;
                    }
                }
                if (alike > 1) {
                    made.prefix = std::to_string(alike) + "\xC3\x97 ";
                }
            }
            return made;
        }
        if (first.kind == Pick::Kind::Line) {
            linear(first.a, first.b);
            return made;
        }
        return std::nullopt;
    }
    const Pick& second = picks[1];
    if (first.kind == Pick::Kind::Line && second.kind == Pick::Kind::Line) {
        const double ax = first.b[0] - first.a[0], ay = first.b[1] - first.a[1];
        const double bx = second.b[0] - second.a[0], by = second.b[1] - second.a[1];
        const double cross = ax * by - ay * bx;
        if (std::abs(cross) > 1e-6 * std::hypot(ax, ay) * std::hypot(bx, by)) {
            made.kind = AnnotationKind::Angle;
            made.points = {plane(first.a), plane(first.b), plane(second.a), plane(second.b)};
            return made;
        }
        // Parallel: the distance between them, square to them.
        const std::array<double, 2> mid{(first.a[0] + first.b[0]) / 2.0, (first.a[1] + first.b[1]) / 2.0};
        const auto to = foot(mid, second);
        made.points = {plane(mid), plane(to)};
        made.kind = std::abs(ay) < 1e-6 ? AnnotationKind::Vertical : std::abs(ax) < 1e-6 ? AnnotationKind::Horizontal
                                                                                         : AnnotationKind::Aligned;
        return made;
    }
    if (first.kind == Pick::Kind::Line || second.kind == Pick::Kind::Line) {
        const Pick& line = first.kind == Pick::Kind::Line ? first : second;
        const Pick& other = first.kind == Pick::Kind::Line ? second : first;
        const auto p = pointOf(other);
        const auto to = foot(p, line);
        made.points = {plane(p), plane(to)};
        const double ax = line.b[0] - line.a[0], ay = line.b[1] - line.a[1];
        made.kind = std::abs(ay) < 1e-6 ? AnnotationKind::Vertical : std::abs(ax) < 1e-6 ? AnnotationKind::Horizontal
                                                                                         : AnnotationKind::Aligned;
        if (std::hypot(to[0] - p[0], to[1] - p[1]) < 1e-9) {
            return std::nullopt;
        }
        return made;
    }
    const auto a = pointOf(first), b = pointOf(second);
    if (std::hypot(a[0] - b[0], a[1] - b[1]) < 1e-9) {
        return std::nullopt;
    }
    linear(a, b);
    return made;
}

ctrl3d::geom::SheetPicture DrawingWidget::previewOf(const ctrl3d::core::Annotation& annotation) const {
    return previewOf(std::vector<ctrl3d::core::Annotation>{annotation});
}

ctrl3d::geom::SheetPicture DrawingWidget::previewOf(const std::vector<ctrl3d::core::Annotation>& annotations) const {
    ctrl3d::geom::SheetPicture picture;
    picture.width = m_picture.width;
    picture.height = m_picture.height;
    picture.style = m_picture.style;
    picture.frames = m_picture.frames;
    ctrl3d::core::Sheet sheet;
    if (m_sheetIndex >= 0 && static_cast<std::size_t>(m_sheetIndex) < m_drawing.sheets.size()) {
        sheet = m_drawing.sheets[static_cast<std::size_t>(m_sheetIndex)];
    }
    sheet.views.clear();
    sheet.annotations.clear();
    int id = -1;
    for (ctrl3d::core::Annotation shown : annotations) {
        shown.id = id--;
        sheet.annotations.push_back(shown);
    }
    ctrl3d::geom::drawAnnotations(picture, sheet, {});
    return picture;
}

void DrawingWidget::paintPick(QPainter& painter, const Pick& pick, const QColor& colour) const {
    painter.setPen(QPen(colour, 2.5));
    painter.setBrush(Qt::NoBrush);
    switch (pick.kind) {
        case Pick::Kind::Vertex: {
            const QPointF p = toScreen(pick.a[0], pick.a[1]);
            painter.setBrush(colour);
            painter.drawEllipse(p, 4.0, 4.0);
            break;
        }
        case Pick::Kind::Line:
            painter.drawLine(toScreen(pick.a[0], pick.a[1]), toScreen(pick.b[0], pick.b[1]));
            break;
        case Pick::Kind::Circle: {
            const QPointF c = toScreen(pick.centre[0], pick.centre[1]);
            const double r = pick.radius * m_zoom;
            painter.drawEllipse(c, r, r);
            painter.drawLine(c + QPointF(-4, 0), c + QPointF(4, 0));
            painter.drawLine(c + QPointF(0, -4), c + QPointF(0, 4));
            break;
        }
        case Pick::Kind::None:
            break;
    }
}

void DrawingWidget::finishSet() {
    if (m_setPoints.size() < 2) {
        emit hint(tr("Click at least two points."));
        return;
    }
    m_setDone = true;
    emit hint(tr("Move above or beside the points and click where the dimensions go."));
    update();
}

std::vector<ctrl3d::core::Annotation> DrawingWidget::setFor(const Point2& paper) const {
    std::vector<ctrl3d::core::Annotation> out;
    const auto frame = m_picture.frames.find(m_setView);
    if (frame == m_picture.frames.end() || m_setPoints.size() < 2) {
        return out;
    }
    // Above or below the points: dimensions along x; beside them: along y.
    double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
    std::vector<Point2> points;
    for (const Point2& p : m_setPoints) {
        x0 = std::min(x0, p.x);
        x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y);
        y1 = std::max(y1, p.y);
        points.push_back(frame->second.fromPaper(p.x, p.y));
    }
    const double outX = std::max({0.0, x0 - paper.x, paper.x - x1});
    const double outY = std::max({0.0, y0 - paper.y, paper.y - y1});
    const bool vertical = outX > outY;
    const Point2 place = frame->second.fromPaper(paper.x, paper.y);
    if (m_tool == Tool::Ordinate) {
        ctrl3d::core::Annotation ordinate;
        ordinate.kind = vertical ? ctrl3d::core::AnnotationKind::OrdinateVertical : ctrl3d::core::AnnotationKind::OrdinateHorizontal;
        ordinate.points = points;
        ordinate.place = place;
        ordinate.view = m_setView;
        if (ctrl3d::core::measuredValue(ordinate)) {
            out.push_back(ordinate);
        }
        return out;
    }
    out = ctrl3d::core::dimensionSet(m_tool == Tool::Chain, vertical, points, place, 7.0 / frame->second.scale);
    for (auto& made : out) {
        made.view = m_setView;
    }
    return out;
}

void DrawingWidget::finishSteps() {
    if (m_stepPoints.size() < 2) {
        emit hint(tr("Click at least two points the section goes through."));
        return;
    }
    m_stepsDone = true;
    emit hint(tr("Move to the side to look from and click."));
    update();
}

bool DrawingWidget::sectionPath(std::vector<std::array<double, 2>>& path, bool& flip) const {
    const auto box = m_picture.views.find(m_shapeView);
    if (box == m_picture.views.end()) {
        return false;
    }
    const double past = 6.0;
    const std::array<double, 4>& b = box->second;
    path.clear();
    flip = false;
    if (m_tool == Tool::HalfSection) {
        // Level or upright as the mouse is more above or beside the axis; the half cut is the one
        // the mouse is over, the arrows point towards it.
        const QPointF c = m_shapeStart;
        const double dx = m_shapeMouse.x() - c.x(), dy = m_shapeMouse.y() - c.y();
        std::array<double, 2> edge{};
        if (std::abs(dy) >= std::abs(dx)) {
            edge = {dx < 0.0 ? b[0] - past : b[2] + past, c.y()};
        } else {
            edge = {c.x(), dy < 0.0 ? b[1] - past : b[3] + past};
        }
        const double ux = c.x() - edge[0], uy = c.y() - edge[1], ul = std::hypot(ux, uy);
        if (ul < 1e-9) {
            return false;
        }
        const double nx = -uy / ul, ny = ux / ul;  // to the left of the line
        flip = nx * dx + ny * dy < 0.0;
        const double side = flip ? -1.0 : 1.0;
        path = {edge, {c.x(), c.y()}, {c.x() - nx * side * ul, c.y() - ny * side * ul}};
        return true;
    }
    if (m_tool == Tool::AlignedSection) {
        // From past the view through the first point to the axis, and out through the third.
        std::vector<QPointF> points = m_stepPoints;
        if (!m_stepsDone) {
            points.push_back(m_shapeMouse);
        }
        if (points.size() < 2) {
            return false;
        }
        if (points.size() == 2) {
            path = {{points[0].x(), points[0].y()}, {points[1].x(), points[1].y()}};
            return true;
        }
        const QPointF c = points[1];
        double reach = 0.0;
        for (const double x : {b[0], b[2]}) {
            for (const double y : {b[1], b[3]}) {
                reach = std::max(reach, std::hypot(x - c.x(), y - c.y()));
            }
        }
        reach += past;
        const auto out = [&](const QPointF& through) -> std::array<double, 2> {
            const double dx = through.x() - c.x(), dy = through.y() - c.y(), l = std::hypot(dx, dy);
            if (l < 1e-9) {
                return {through.x(), through.y()};
            }
            // To the view's edge along the leg, and a little past it.
            double t = reach;
            if (std::abs(dx) > 1e-9) t = std::min(t, ((dx > 0.0 ? b[2] : b[0]) - c.x()) / (dx / l));
            if (std::abs(dy) > 1e-9) t = std::min(t, ((dy > 0.0 ? b[3] : b[1]) - c.y()) / (dy / l));
            t = std::max(t, l) + past;
            return {c.x() + dx / l * t, c.y() + dy / l * t};
        };
        path = {out(points[0]), {c.x(), c.y()}, out(points[2])};
        if (m_stepsDone) {
            const double dx = path[1][0] - path[0][0], dy = path[1][1] - path[0][1];
            const double mx = m_shapeMouse.x() - c.x(), my = m_shapeMouse.y() - c.y();
            flip = -dy * mx + dx * my < 0.0;
        }
        return true;
    }
    // An offset section: through the points in order across the view, stepping halfway between them.
    std::vector<QPointF> points = m_stepPoints;
    if (!m_stepsDone) {
        points.push_back(m_shapeMouse);
    }
    if (points.size() < 2) {
        return false;
    }
    const bool level = std::abs(points.back().x() - points.front().x()) >= std::abs(points.back().y() - points.front().y());
    std::sort(points.begin(), points.end(), [level](const QPointF& p, const QPointF& q) { return level ? p.x() < q.x() : p.y() < q.y(); });
    const auto at = [level](double along, double across) { return level ? std::array<double, 2>{along, across} : std::array<double, 2>{across, along}; };
    const auto alongOf = [level](const QPointF& p) { return level ? p.x() : p.y(); };
    const auto acrossOf = [level](const QPointF& p) { return level ? p.y() : p.x(); };
    path.push_back(at((level ? b[0] : b[1]) - past, acrossOf(points.front())));
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        if (std::abs(acrossOf(points[i + 1]) - acrossOf(points[i])) < 1e-6) {
            continue;
        }
        const double middle = (alongOf(points[i]) + alongOf(points[i + 1])) / 2.0;
        path.push_back(at(middle, acrossOf(points[i])));
        path.push_back(at(middle, acrossOf(points[i + 1])));
    }
    path.push_back(at((level ? b[2] : b[3]) + past, acrossOf(points.back())));
    if (m_stepsDone) {
        const double dx = path[1][0] - path[0][0], dy = path[1][1] - path[0][1];
        const double mx = m_shapeMouse.x() - path[0][0], my = m_shapeMouse.y() - path[0][1];
        flip = -dy * mx + dx * my < 0.0;
    }
    return true;
}

bool DrawingWidget::sectionLine(std::array<double, 2>& a, std::array<double, 2>& b, bool& flip) const {
    const auto box = m_picture.views.find(m_shapeView);
    if (box == m_picture.views.end()) {
        return false;
    }
    const double dx = m_shapeMouse.x() - m_shapeStart.x(), dy = m_shapeMouse.y() - m_shapeStart.y();
    const double past = 6.0;
    // The mouse above or below the point: a level line looked at from that side; beside it: an upright one.
    if (std::abs(dy) >= std::abs(dx)) {
        a = {box->second[0] - past, m_shapeStart.y()};
        b = {box->second[2] + past, m_shapeStart.y()};
        flip = dy < 0.0;  // left of a→b is up
    } else {
        a = {m_shapeStart.x(), box->second[1] - past};
        b = {m_shapeStart.x(), box->second[3] + past};
        flip = dx > 0.0;  // left of a→b is to the left
    }
    return true;
}
