#include "MotionTimeline.h"

#include <QContextMenuEvent>
#include <QHelpEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QToolTip>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

#include "Theme.h"

using ctrl3d::core::Joint;
using ctrl3d::core::Pose;

namespace {
constexpr double kNames = 150.0;   // the column with the names
constexpr double kRuler = 24.0;    // the ruler's height
constexpr double kPoseRow = 34.0;  // the poses' row
constexpr double kKey = 6.0;       // half a key's size

QPolygonF diamond(const QPointF& at, double size) {
    return QPolygonF({at + QPointF(0, -size), at + QPointF(size, 0), at + QPointF(0, size), at + QPointF(-size, 0)});
}
const QColor kRed(0xd6, 0x45, 0x45);
}  // namespace

MotionTimeline::MotionTimeline(QWidget* parent) : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::ClickFocus);
}

QSize MotionTimeline::sizeHint() const { return {900, 240}; }
QSize MotionTimeline::minimumSizeHint() const {
    return {400, static_cast<int>(kRuler + kPoseRow + 26.0 * static_cast<double>(std::max<std::size_t>(m_rows.size(), 2)))};
}

void MotionTimeline::setMotion(std::vector<Joint> joints, std::vector<Pose> poses, std::vector<ctrl3d::core::Component> components) {
    m_joints = std::move(joints);
    m_poses = std::move(poses);
    m_components = std::move(components);
    m_rows.clear();
    for (std::size_t i = 0; i < m_joints.size(); ++i) {
        if (m_joints[i].driver == 0 && m_joints[i].high != m_joints[i].low) m_rows.push_back(i);
    }
    m_held = {};
    sample();
    updateGeometry();
}

void MotionTimeline::sample() {
    m_times = ctrl3d::core::poseTimes(m_poses);
    const double length = ctrl3d::core::motionSeconds(m_poses);
    m_sampleTimes.clear();
    m_curves.assign(m_rows.size(), {});
    if (!m_poses.empty()) {
        constexpr int kSamples = 240;
        for (int i = 0; i <= kSamples; ++i) m_sampleTimes.push_back(length * i / kSamples);
        m_sampleTimes.insert(m_sampleTimes.end(), m_times.begin(), m_times.end());
        // A short way too has its shape, and shows where it is too fast.
        for (std::size_t i = 1; i < m_poses.size(); ++i) {
            for (int k = 0; k < 16; ++k) m_sampleTimes.push_back(m_times[i] - m_poses[i].seconds * k / 16.0);
        }
        std::sort(m_sampleTimes.begin(), m_sampleTimes.end());
        for (const double t : m_sampleTimes) {
            const auto now = ctrl3d::core::jointsAt(m_joints, m_poses, t, &m_components);
            for (std::size_t r = 0; r < m_rows.size(); ++r) m_curves[r].push_back(now[m_rows[r]].value);
        }
    }
    m_report = ctrl3d::core::checkMotion(m_joints, m_poses, m_components);
    if (m_fitted) showAll();
    update();
}

void MotionTimeline::showAll() {
    m_fitted = true;
    m_from = 0.0;
    m_scale = std::max(20.0, width() - kNames - 40.0) / std::max(ctrl3d::core::motionSeconds(m_poses), 1.0);
    update();
}

void MotionTimeline::resizeEvent(QResizeEvent*) {
    if (m_fitted) showAll();
}

void MotionTimeline::setTime(double time) {
    m_time = std::max(time, 0.0);
    update();
}

void MotionTimeline::setSelected(ctrl3d::core::PoseId id) {
    if (m_selected != id) {
        m_selected = id;
        update();
    }
}

void MotionTimeline::setHits(std::vector<std::pair<double, double>> spans) {
    m_hits = std::move(spans);
    update();
}

double MotionTimeline::timeAt(double x) const { return m_from + (x - kNames - 12.0) / m_scale; }
double MotionTimeline::xAt(double time) const { return kNames + 12.0 + (time - m_from) * m_scale; }
double MotionTimeline::rowHeight() const {
    return std::max(26.0, (height() - kRuler - kPoseRow - 2.0) / static_cast<double>(std::max<std::size_t>(m_rows.size(), 1)));
}
double MotionTimeline::rowTop(std::size_t row) const { return kRuler + kPoseRow + rowHeight() * static_cast<double>(row); }

// What a row spans: the values the motion takes, a joint that hardly moves not blown up.
std::pair<double, double> MotionTimeline::rangeOf(const Joint& joint) const {
    double low = 1e300, high = -1e300;
    for (std::size_t r = 0; r < m_rows.size(); ++r) {
        if (m_joints[m_rows[r]].id != joint.id) continue;
        for (const double v : m_curves[r]) low = std::min(low, v), high = std::max(high, v);
    }
    if (low > high) low = high = joint.value;
    const double least = joint.type == Joint::Type::Revolute ? 20.0 : 10.0;
    const double add = std::max(least - (high - low), 0.0) / 2.0;
    return {low - add, high + add};
}
double MotionTimeline::yOf(std::size_t row, double value) const {
    const auto [low, high] = rangeOf(jointOf(row));
    return rowTop(row) + rowHeight() - 6.0 - (value - low) / (high - low) * (rowHeight() - 12.0);
}
double* MotionTimeline::valueIn(Pose& pose, ctrl3d::core::JointId joint) {
    for (auto& [id, value] : pose.values) {
        if (id == joint) return &value;
    }
    return nullptr;
}

QString MotionTimeline::valueText(const Joint& joint, double value) const {
    if (std::abs(value) < 0.05) value = 0.0;  // no -0.0
    return joint.type == Joint::Type::Revolute ? QStringLiteral("%1°").arg(value, 0, 'f', 1) : QStringLiteral("%1 mm").arg(value, 0, 'f', 1);
}

void MotionTimeline::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QColor ink = Theme::foreground(), faint = Theme::border(), mark = Theme::active();
    p.fillRect(rect(), Theme::panel());
    QFont small = font();
    small.setPointSizeF(std::max(7.0, font().pointSizeF() - 1.0));
    p.setFont(small);
    const double right = width();

    // The ruler: a line at every round step.
    p.save();
    p.setClipRect(QRectF(kNames, 0, right - kNames, height()));
    const double wanted = 70.0 / m_scale;
    double step = std::pow(10.0, std::floor(std::log10(wanted)));
    for (const double k : {1.0, 2.0, 5.0, 10.0}) {
        if (step * k >= wanted) {
            step *= k;
            break;
        }
    }
    for (double t = std::floor(std::max(m_from, 0.0) / step) * step; xAt(t) < right; t += step) {
        const double x = xAt(t);
        p.setPen(QPen(faint, 1));
        p.drawLine(QPointF(x, kRuler - 6), QPointF(x, height()));
        p.setPen(ink);
        p.drawText(QPointF(x + 3, kRuler - 8), tr("%1 s").arg(QString::number(t, 'g', 6)));
    }
    for (const auto& [a, b] : m_hits) p.fillRect(QRectF(xAt(a), kRuler - 5, std::max(3.0, (b - a) * m_scale), 5), kRed);

    // The poses: the ways between them, how long each stands, and the keys.
    const double middle = kRuler + kPoseRow / 2.0 - 4.0;
    for (std::size_t i = 1; i < m_poses.size(); ++i) {
        const bool strays = std::any_of(m_report.strays.begin(), m_report.strays.end(), [&](const auto& s) { return s.pose == m_poses[i].id; });
        QPen way(strays ? kRed : ink, m_poses[i].straight ? 2.5 : 1.0);
        if (!m_poses[i].straight) way.setStyle(Qt::DashLine);
        p.setPen(way);
        p.drawLine(QPointF(xAt(m_times[i - 1] + m_poses[i - 1].hold), middle), QPointF(xAt(m_times[i]), middle));
    }
    double textEnd = -1e9;
    for (std::size_t i = 0; i < m_poses.size(); ++i) {
        const double x = xAt(m_times[i]);
        const QColor fill = m_poses[i].id == m_selected ? mark : ink;
        if (m_poses[i].hold > 0.0) {
            QColor bar = fill;
            bar.setAlpha(90);
            p.fillRect(QRectF(x, middle - 4, m_poses[i].hold * m_scale, 8), bar);
        }
        p.setPen(QPen(fill, 1.4));
        p.setBrush(m_poses[i].arrive == Pose::Arrive::Through ? Theme::panel() : fill);
        p.drawPolygon(diamond({x, middle}, kKey));
        const QString name = QString::fromStdString(m_poses[i].name);
        const double wide = p.fontMetrics().horizontalAdvance(name);
        const double from = std::max(x - wide / 2.0, kNames + 2.0);
        if (from > textEnd + 6.0) {
            p.setPen(fill);
            p.drawText(QPointF(from, kRuler + kPoseRow - 5), name);
            textEnd = from + wide;
        }
    }

    // The joints: their values over time with a key where a pose names them.
    for (std::size_t r = 0; r < m_rows.size(); ++r) {
        const Joint& joint = jointOf(r);
        const auto [low, high] = rangeOf(joint);
        const auto y = [&, low = low, high = high](double v) { return rowTop(r) + rowHeight() - 6.0 - (v - low) / (high - low) * (rowHeight() - 12.0); };
        QPainterPath path;
        for (std::size_t k = 0; k < m_sampleTimes.size(); ++k) {
            const QPointF at(xAt(m_sampleTimes[k]), y(m_curves[r][k]));
            if (k == 0) path.moveTo(at);
            else path.lineTo(at);
        }
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(ink, 1.3));
        p.drawPath(path);
        // Where it goes faster than it may.
        if (joint.speed > 0.0) {
            p.setPen(QPen(kRed, 2.4));
            for (std::size_t k = 1; k < m_sampleTimes.size(); ++k) {
                const double dt = m_sampleTimes[k] - m_sampleTimes[k - 1];
                if (dt > 1e-6 && std::abs(m_curves[r][k] - m_curves[r][k - 1]) / dt > joint.speed * 1.002) {
                    p.drawLine(QPointF(xAt(m_sampleTimes[k - 1]), y(m_curves[r][k - 1])), QPointF(xAt(m_sampleTimes[k]), y(m_curves[r][k])));
                }
            }
        }
        for (std::size_t i = 0; i < m_poses.size(); ++i) {
            const double* value = valueIn(m_poses[i], joint.id);
            if (value == nullptr) continue;
            const QColor fill = m_poses[i].id == m_selected ? mark : ink;
            p.setPen(QPen(fill, 1.2));
            p.setBrush(fill);
            p.drawPolygon(diamond({xAt(m_times[i]), y(std::clamp(*value, std::min(joint.low, joint.high), std::max(joint.low, joint.high)))}, 3.6));
        }
        p.setPen(QPen(faint, 1));
        p.drawLine(QPointF(kNames, rowTop(r)), QPointF(right, rowTop(r)));
    }
    // The moment on show.
    const double at = xAt(m_time);
    p.setPen(QPen(mark, 1.6));
    p.drawLine(QPointF(at, kRuler - 8), QPointF(at, height()));
    p.setBrush(mark);
    p.drawPolygon(QPolygonF({QPointF(at - 6, 4), QPointF(at + 6, 4), QPointF(at + 6, 11), QPointF(at, 17), QPointF(at - 6, 11)}));
    p.restore();

    // The names, with where each joint is and how fast it gets.
    p.setPen(QPen(faint, 1));
    p.drawLine(QPointF(kNames, 0), QPointF(kNames, height()));
    p.setPen(ink);
    p.drawText(QRectF(8, kRuler, kNames - 12, kPoseRow - 4), Qt::AlignVCenter | Qt::AlignLeft, tr("Poses"));
    std::vector<Joint> now;
    if (!m_poses.empty()) now = ctrl3d::core::jointsAt(m_joints, m_poses, m_time, &m_components);
    for (std::size_t r = 0; r < m_rows.size(); ++r) {
        const Joint& joint = jointOf(r);
        const QRectF cell(8, rowTop(r) + 1, kNames - 14, rowHeight() - 2);
        const auto& peak = m_report.peaks[m_rows[r]];
        p.setPen(peak.over ? kRed : ink);
        const QString value = now.empty() ? valueText(joint, joint.value) : valueText(joint, now[m_rows[r]].value);
        const double wide = p.fontMetrics().horizontalAdvance(value) + 6.0;
        p.drawText(cell, Qt::AlignVCenter | Qt::AlignRight, value);
        p.drawText(cell.adjusted(0, 0, -wide, 0), Qt::AlignVCenter | Qt::AlignLeft,
                   p.fontMetrics().elidedText(QString::fromStdString(joint.name), Qt::ElideRight, static_cast<int>(cell.width() - wide)));
        p.setPen(QPen(faint, 1));
        p.drawLine(QPointF(0, rowTop(r)), QPointF(kNames, rowTop(r)));
    }
    if (m_poses.empty()) {
        p.setPen(ink);
        p.setFont(font());
        p.drawText(QRectF(kNames, kRuler, right - kNames, height() - kRuler), Qt::AlignCenter | Qt::TextWordWrap,
                   tr("Move the joints and press Add Pose. Move them again and add the next: the motion goes from one to the other."));
    }
}

MotionTimeline::Hit MotionTimeline::hitAt(const QPointF& at) const {
    Hit hit;
    if (at.x() < kNames) return hit;
    if (at.y() < kRuler) {
        hit.kind = Hit::Kind::Ruler;
        return hit;
    }
    if (at.y() < kRuler + kPoseRow) {
        double best = kKey + 3.0;
        for (std::size_t i = 0; i < m_poses.size(); ++i) {
            if (const double d = std::abs(at.x() - xAt(m_times[i])); d < best) best = d, hit = {Hit::Kind::Pose, i, 0};
        }
        if (hit.kind == Hit::Kind::None) {
            for (std::size_t i = 0; i < m_poses.size(); ++i) {
                if (m_poses[i].hold > 0.0 && std::abs(at.x() - xAt(m_times[i] + m_poses[i].hold)) < 5.0) return {Hit::Kind::HoldEnd, i, 0};
            }
        }
        return hit;
    }
    for (std::size_t r = 0; r < m_rows.size(); ++r) {
        if (at.y() < rowTop(r) || at.y() >= rowTop(r) + rowHeight()) continue;
        hit = {Hit::Kind::Row, 0, r};
        double best = 8.0;
        for (std::size_t i = 0; i < m_poses.size(); ++i) {
            const double* value = valueIn(const_cast<Pose&>(m_poses[i]), jointOf(r).id);
            if (value == nullptr) continue;
            const double d = std::hypot(at.x() - xAt(m_times[i]), at.y() - yOf(r, *value));
            if (d < best) best = d, hit = {Hit::Kind::Key, i, r};
        }
    }
    return hit;
}

// To a tenth of a second or finer, by how close the timeline is looked at.
double MotionTimeline::snapped(double time) const {
    const double step = m_scale > 400.0 ? 0.01 : m_scale > 80.0 ? 0.05 : 0.1;
    return std::round(time / step) * step;
}

void MotionTimeline::moveTo(double time, bool finished) {
    m_time = std::clamp(time, 0.0, ctrl3d::core::motionSeconds(m_poses));
    // Close to a pose it goes to it.
    for (const double t : m_times) {
        if (std::abs(t - m_time) * m_scale < 5.0) m_time = t;
    }
    update();
    emit timeChanged(m_time, finished);
}

void MotionTimeline::edit(std::vector<Pose> poses, const QString& name, bool finished) {
    m_poses = std::move(poses);
    const bool fitted = m_fitted;
    m_fitted = m_fitted && finished;  // the scale stays while the mouse holds a key
    sample();
    m_fitted = fitted;
    emit posesEdited(m_poses, name, finished);
}

void MotionTimeline::mousePressEvent(QMouseEvent* event) {
    const QPointF at = event->position();
    if (event->button() == Qt::MiddleButton) {
        m_panning = true;
        m_grab = at;
        m_grabFrom = m_from;
        return;
    }
    if (event->button() != Qt::LeftButton) return;
    m_held = hitAt(at);
    m_dragged = false;
    m_grab = at;
    m_before = m_poses;
    switch (m_held.kind) {
        case Hit::Kind::Ruler:
        case Hit::Kind::Row:
        case Hit::Kind::None:
            if (at.x() >= kNames && !m_poses.empty()) {
                m_held.kind = Hit::Kind::Ruler;
                moveTo(timeAt(at.x()), false);
            }
            break;
        case Hit::Kind::Pose:
        case Hit::Kind::HoldEnd:
        case Hit::Kind::Key:
            m_selected = m_poses[m_held.pose].id;
            if (m_held.kind == Hit::Kind::Key) {
                const auto [low, high] = rangeOf(jointOf(m_held.row));
                m_perPixel = (high - low) / (rowHeight() - 12.0);
            }
            update();
            emit poseSelected(m_selected);
            break;
    }
}

void MotionTimeline::mouseMoveEvent(QMouseEvent* event) {
    const QPointF at = event->position();
    if (m_panning) {
        m_fitted = false;
        m_from = std::max(0.0, m_grabFrom - (at.x() - m_grab.x()) / m_scale);
        update();
        return;
    }
    if (!event->buttons().testFlag(Qt::LeftButton)) {
        const Hit::Kind over = hitAt(at).kind;
        setCursor(over == Hit::Kind::Pose || over == Hit::Kind::HoldEnd ? Qt::SizeHorCursor
                  : over == Hit::Kind::Key                              ? Qt::SizeVerCursor
                                                                        : Qt::ArrowCursor);
        return;
    }
    if (m_held.kind == Hit::Kind::Ruler) {
        moveTo(timeAt(at.x()), false);
        return;
    }
    if (m_held.kind == Hit::Kind::None || (!m_dragged && (at - m_grab).manhattanLength() < 4.0)) return;
    m_dragged = true;
    std::vector<Pose> poses = m_before;
    const std::size_t i = m_held.pose;
    const std::vector<double> times = ctrl3d::core::poseTimes(m_before);
    if (m_held.kind == Hit::Kind::Pose) {
        // The next one stays where it is; with Shift all that follows goes along.
        ctrl3d::core::movePose(poses, poses[i].id, snapped(times[i] + (at.x() - m_grab.x()) / m_scale), !event->modifiers().testFlag(Qt::ShiftModifier));
        edit(std::move(poses), QStringLiteral("Move pose"), false);
        moveTo(m_times[i], false);
    } else if (m_held.kind == Hit::Kind::HoldEnd) {
        poses[i].hold = std::max(0.0, snapped(poses[i].hold + (at.x() - m_grab.x()) / m_scale));
        edit(std::move(poses), QStringLiteral("Change pose hold"), false);
    } else if (m_held.kind == Hit::Kind::Key) {
        const Joint& joint = jointOf(m_held.row);
        // By the scale it had when it was grabbed; a finer step with Ctrl.
        const double by = m_perPixel * (m_grab.y() - at.y()) * (event->modifiers().testFlag(Qt::ControlModifier) ? 0.1 : 1.0);
        if (double* value = valueIn(poses[i], joint.id)) {
            *value = std::clamp(std::round((*value + by) * 10.0) / 10.0, std::min(joint.low, joint.high), std::max(joint.low, joint.high));
            QToolTip::showText(event->globalPosition().toPoint(), valueText(joint, *value), this);
        }
        edit(std::move(poses), QStringLiteral("Change pose"), false);
        moveTo(m_times[i], false);
    }
}

void MotionTimeline::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton) {
        m_panning = false;
        return;
    }
    if (event->button() != Qt::LeftButton) return;
    const Hit held = std::exchange(m_held, {});
    if (held.kind == Hit::Kind::Ruler) {
        emit timeChanged(m_time, true);
    } else if (m_dragged) {
        m_dragged = false;
        if (m_fitted) showAll();
        emit posesEdited(m_poses, held.kind == Hit::Kind::Pose      ? QStringLiteral("Move pose")
                                  : held.kind == Hit::Kind::HoldEnd ? QStringLiteral("Change pose hold")
                                                                    : QStringLiteral("Change pose"),
                         true);
    } else if (held.kind == Hit::Kind::Pose || held.kind == Hit::Kind::Key) {
        moveTo(m_times[held.pose], true);
    }
}

void MotionTimeline::mouseDoubleClickEvent(QMouseEvent* event) {
    const Hit hit = hitAt(event->position());
    m_held = {};
    if (hit.kind == Hit::Kind::Key) {
        const Joint& joint = jointOf(hit.row);
        std::vector<Pose> poses = m_poses;
        double* value = valueIn(poses[hit.pose], joint.id);
        bool accepted = false;
        const double now = QInputDialog::getDouble(this, QString::fromStdString(joint.name),
                                                   joint.type == Joint::Type::Revolute ? tr("Value (°):") : tr("Value (mm):"), *value,
                                                   std::min(joint.low, joint.high), std::max(joint.low, joint.high), 3, &accepted);
        if (accepted && now != *value) {
            *value = now;
            edit(std::move(poses), QStringLiteral("Change pose"));
        }
    } else if (hit.kind == Hit::Kind::Row || hit.kind == Hit::Kind::Ruler) {
        emit insertRequested(std::max(0.0, snapped(timeAt(event->position().x()))));
    }
}

void MotionTimeline::contextMenuEvent(QContextMenuEvent* event) {
    const Hit hit = hitAt(event->pos());
    QMenu menu(this);
    if (hit.kind == Hit::Kind::Pose || hit.kind == Hit::Kind::HoldEnd || hit.kind == Hit::Kind::Key) {
        const std::size_t i = hit.pose;
        m_selected = m_poses[i].id;
        update();
        emit poseSelected(m_selected);
        const auto set = [this, i](const QString& name, auto change) {
            std::vector<Pose> poses = m_poses;
            change(poses);
            if (!(poses == m_poses)) edit(std::move(poses), name);
        };
        if (hit.kind == Hit::Kind::Key) {
            const auto id = jointOf(hit.row).id;
            menu.addAction(tr("Take %1 out of This Pose").arg(QString::fromStdString(jointOf(hit.row).name)), this, [set, i, id] {
                set(QStringLiteral("Change pose"), [i, id](auto& poses) { std::erase_if(poses[i].values, [id](const auto& v) { return v.first == id; }); });
            });
            menu.addSeparator();
        }
        if (i > 0) {
            const std::pair<QString, Pose::Arrive> ways[] = {{tr("Stop Gently Here"), Pose::Arrive::Stop},
                                                             {tr("Run Through without Stopping"), Pose::Arrive::Through},
                                                             {tr("Even Speed All the Way Here"), Pose::Arrive::Even}};
            for (const auto& [text, arrive] : ways) {
                QAction* action = menu.addAction(text, this, [set, i, arrive = arrive] {
                    set(QStringLiteral("Change pose"), [i, arrive](auto& poses) { poses[i].arrive = arrive; });
                });
                action->setCheckable(true);
                action->setChecked(m_poses[i].arrive == arrive);
            }
            menu.addSeparator();
            QAction* line = menu.addAction(tr("Tool in a Straight Line Here"), this, [this, set, i] {
                set(QStringLiteral("Change pose"), [this, i](auto& poses) {
                    poses[i].straight = !poses[i].straight;
                    if (poses[i].straight) poses[i].tip = m_tool.tip, poses[i].tool = m_tool.frame;
                });
            });
            line->setCheckable(true);
            line->setChecked(m_poses[i].straight);
            line->setEnabled(m_poses[i].straight || m_tool.tip != 0);
        }
        menu.addAction(tr("Stand Here for..."), this, [this, set, i] {
            bool accepted = false;
            const double hold = QInputDialog::getDouble(this, tr("Stand"), tr("Seconds:"), m_poses[i].hold, 0.0, 3600.0, 2, &accepted);
            if (accepted) set(QStringLiteral("Change pose hold"), [i, hold](auto& poses) { poses[i].hold = hold; });
        });
        menu.addSeparator();
        menu.addAction(tr("Take the joints as they are"), this, [this, i] { emit takeRequested(m_poses[i].id); });
        menu.addAction(tr("Repeat at the End"), this, [set, i] {
            set(QStringLiteral("Repeat pose"), [i](auto& poses) {
                Pose copy = poses[i];
                copy.id = 0;
                copy.name.clear();
                copy.hold = 0.0;
                if (copy.seconds <= 0.0) copy.seconds = 1.0;
                poses.push_back(std::move(copy));
            });
        });
        menu.addAction(tr("Delete"), this, [set, i] {
            set(QStringLiteral("Remove pose"), [i](auto& poses) {
                if (i > 0 && i + 1 < poses.size()) poses[i + 1].seconds += poses[i].seconds + poses[i].hold;  // what follows stays in time
                poses.erase(poses.begin() + static_cast<std::ptrdiff_t>(i));
            });
        });
    } else if (event->pos().x() >= kNames) {
        const double time = std::max(0.0, snapped(timeAt(event->pos().x())));
        menu.addAction(tr("Add a Pose Here"), this, [this, time] { emit insertRequested(time); });
        if (hit.kind == Hit::Kind::Row && !m_poses.empty()) {
            // A key for this joint in the nearest pose that leaves it out.
            const auto id = jointOf(hit.row).id;
            std::size_t nearest = m_poses.size();
            for (std::size_t i = 0; i < m_poses.size(); ++i) {
                if (valueIn(m_poses[i], id) == nullptr && (nearest == m_poses.size() || std::abs(m_times[i] - time) < std::abs(m_times[nearest] - time))) nearest = i;
            }
            if (nearest < m_poses.size()) {
                const double value = ctrl3d::core::jointsAt(m_joints, m_poses, m_times[nearest], &m_components)[m_rows[hit.row]].value;
                menu.addAction(tr("Key for %1 in %2").arg(QString::fromStdString(jointOf(hit.row).name), QString::fromStdString(m_poses[nearest].name)), this,
                               [this, nearest, id, value] {
                                   std::vector<Pose> poses = m_poses;
                                   poses[nearest].values.emplace_back(id, value);
                                   edit(std::move(poses), QStringLiteral("Change pose"));
                               });
            }
        }
        menu.addAction(tr("Show the Whole Motion"), this, [this] { showAll(); });
    }
    if (!menu.isEmpty()) menu.exec(event->globalPos());
}

void MotionTimeline::wheelEvent(QWheelEvent* event) {
    const double turns = event->angleDelta().y() / 120.0;
    if (turns == 0.0) return;
    const double x = std::max(event->position().x(), kNames + 12.0), at = timeAt(x);
    m_scale = std::clamp(m_scale * std::pow(1.2, turns), 2.0, 5000.0);
    m_from = std::max(0.0, at - (x - kNames - 12.0) / m_scale);
    m_fitted = false;
    update();
    event->accept();
}

void MotionTimeline::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Delete && m_selected != 0) {
        for (std::size_t i = 0; i < m_poses.size(); ++i) {
            if (m_poses[i].id != m_selected) continue;
            std::vector<Pose> poses = m_poses;
            if (i > 0 && i + 1 < poses.size()) poses[i + 1].seconds += poses[i].seconds + poses[i].hold;
            poses.erase(poses.begin() + static_cast<std::ptrdiff_t>(i));
            edit(std::move(poses), QStringLiteral("Remove pose"));
            return;
        }
    }
    QWidget::keyPressEvent(event);
}

bool MotionTimeline::event(QEvent* event) {
    if (event->type() == QEvent::ToolTip) {
        const auto* help = static_cast<QHelpEvent*>(event);
        const Hit hit = hitAt(help->pos());
        QString text;
        if (hit.kind == Hit::Kind::Pose) {
            text = tr("%1 at %2 s. Drag it in time; with Shift everything after it goes along.").arg(QString::fromStdString(m_poses[hit.pose].name)).arg(m_times[hit.pose], 0, 'f', 2);
            for (const auto& s : m_report.strays) {
                if (s.pose == m_poses[hit.pose].id) {
                    text += QLatin1Char('\n') + tr("The arm cannot follow the straight line here: %1 mm and %2° off at %3 s.").arg(s.distance, 0, 'f', 1).arg(s.angle, 0, 'f', 1).arg(s.time, 0, 'f', 2);
                }
            }
        } else if (hit.kind == Hit::Kind::Key) {
            text = tr("%1: %2. Drag it up or down, or double-click to type the value.")
                       .arg(QString::fromStdString(jointOf(hit.row).name), valueText(jointOf(hit.row), *valueIn(m_poses[hit.pose], jointOf(hit.row).id)));
        } else if (help->pos().x() < kNames && help->pos().y() > rowTop(0) && !m_rows.empty()) {
            const auto row = static_cast<std::size_t>((help->pos().y() - rowTop(0)) / rowHeight());
            if (row < m_rows.size()) {
                const Joint& joint = jointOf(row);
                const auto& peak = m_report.peaks[m_rows[row]];
                const QString unit = joint.type == Joint::Type::Revolute ? tr("°/s") : tr("mm/s");
                text = tr("%1: at most %2 %3, at %4 s").arg(QString::fromStdString(joint.name)).arg(peak.speed, 0, 'f', 1).arg(unit).arg(peak.time, 0, 'f', 2);
                if (joint.speed > 0.0) text += QLatin1Char('\n') + tr("It may go %1 %2.").arg(joint.speed, 0, 'f', 1).arg(unit);
            }
        }
        if (text.isEmpty()) QToolTip::hideText();
        else QToolTip::showText(help->globalPos(), text, this);
        return true;
    }
    return QWidget::event(event);
}
