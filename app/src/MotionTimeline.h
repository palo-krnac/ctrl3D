#pragma once

// The timeline of the motion through an assembly's poses: a row with the poses as keys and what
// they stand, a row for every free joint with its value over time; keys dragged in time and in
// value, poses put in, taken out and set by their menu, the moment shown dragged along the ruler.

#include <QWidget>
#include <optional>
#include <vector>

#include "ctrl3d/core/Assembly.h"

class MotionTimeline : public QWidget {
    Q_OBJECT

public:
    explicit MotionTimeline(QWidget* parent = nullptr);

    void setMotion(std::vector<ctrl3d::core::Joint> joints, std::vector<ctrl3d::core::Pose> poses, std::vector<ctrl3d::core::Component> components);
    void setTool(const ctrl3d::core::ToolPoint& tool) { m_tool = tool; }
    void setTime(double time);
    double time() const { return m_time; }
    const std::vector<ctrl3d::core::Pose>& poses() const { return m_poses; }
    void setSelected(ctrl3d::core::PoseId id);
    ctrl3d::core::PoseId selected() const { return m_selected; }
    // Moments something was hit, shown red on the ruler.
    void setHits(std::vector<std::pair<double, double>> spans);
    const ctrl3d::core::MotionReport& report() const { return m_report; }
    void showAll();
    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

signals:
    void timeChanged(double time, bool finished);
    void poseSelected(ctrl3d::core::PoseId id);
    // The poses as they are edited; 'finished' when the mouse is let go: one step to undo.
    void posesEdited(const std::vector<ctrl3d::core::Pose>& poses, const QString& name, bool finished);
    void insertRequested(double time);
    void takeRequested(ctrl3d::core::PoseId id);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void contextMenuEvent(QContextMenuEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    bool event(QEvent* event) override;

private:
    struct Hit {
        enum class Kind { None, Ruler, Pose, HoldEnd, Key, Row } kind = Kind::None;
        std::size_t pose = 0;
        std::size_t row = 0;  // of the joints on show
    };
    Hit hitAt(const QPointF& at) const;
    void sample();
    double timeAt(double x) const;
    double xAt(double time) const;
    double rowTop(std::size_t row) const;
    double rowHeight() const;
    std::pair<double, double> rangeOf(const ctrl3d::core::Joint& joint) const;
    double yOf(std::size_t row, double value) const;
    const ctrl3d::core::Joint& jointOf(std::size_t row) const { return m_joints[m_rows[row]]; }
    static double* valueIn(ctrl3d::core::Pose& pose, ctrl3d::core::JointId joint);
    void edit(std::vector<ctrl3d::core::Pose> poses, const QString& name, bool finished = true);
    void moveTo(double time, bool finished);
    double snapped(double time) const;
    QString valueText(const ctrl3d::core::Joint& joint, double value) const;

    std::vector<ctrl3d::core::Joint> m_joints;
    std::vector<ctrl3d::core::Pose> m_poses, m_before;
    std::vector<ctrl3d::core::Component> m_components;
    std::vector<std::size_t> m_rows;  // the free joints
    std::vector<double> m_times;      // when each pose is reached
    std::vector<double> m_sampleTimes;
    std::vector<std::vector<double>> m_curves;  // of each row, at the sample times
    ctrl3d::core::MotionReport m_report;
    ctrl3d::core::ToolPoint m_tool;
    std::vector<std::pair<double, double>> m_hits;
    double m_time = 0.0, m_from = 0.0, m_scale = 100.0;  // seconds, pixels a second
    bool m_fitted = true;
    ctrl3d::core::PoseId m_selected = 0;
    Hit m_held;
    bool m_dragged = false, m_panning = false;
    QPointF m_grab;
    double m_grabFrom = 0.0;
    double m_perPixel = 0.0;  // of a key dragged up or down
};
