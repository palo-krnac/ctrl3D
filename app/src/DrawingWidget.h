#pragma once

#include <QPointF>
#include <QWidget>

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
    void setSheetNames(const QStringList& names, int current);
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
                           const std::vector<ctrl3d::core::ViewId>& movingToo = {});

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
};
