// The timeline under the 3D view, and the Move Tool window: an arm's tool brought to a place and a
// direction by its joints.
#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSplitter>
#include <QStatusBar>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <memory>

#include "Icons.h"
#include "MotionTimeline.h"
#include "Viewport.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Robot.h"

using ctrl3d::core::ComponentId;
using ctrl3d::core::Joint;
using ctrl3d::core::Pose;
using ctrl3d::core::ToolPoint;
using ctrl3d::core::Transform;

namespace {

// A frame at a point with its Z along a direction, its X as level as can be.
Transform frameAlong(const std::array<double, 3>& at, std::array<double, 3> z) {
    const auto unit = [](std::array<double, 3> v) {
        const double size = std::max(std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]), 1e-12);
        return std::array<double, 3>{v[0] / size, v[1] / size, v[2] / size};
    };
    const auto cross = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    z = unit(z);
    const std::array<double, 3> up = std::abs(z[1]) < 0.9 ? std::array<double, 3>{0, 1, 0} : std::array<double, 3>{0, 0, 1};
    const auto x = unit(cross(up, z)), y = cross(z, x);
    return {{x[0], y[0], z[0], at[0], x[1], y[1], z[1], at[1], x[2], y[2], z[2], at[2]}};
}

}  // namespace

ToolPoint MainWindow::toolPoint() const {
    return ctrl3d::core::toolPointOf(m_document.properties(), m_document.components(), m_document.joints());
}

// ---------------------------------------------------------------------------
// The timeline

QWidget* MainWindow::buildTimeline(QWidget* parent) {
    m_timelinePanel = new QWidget(parent);
    auto* layout = new QVBoxLayout(m_timelinePanel);
    layout->setContentsMargins(4, 2, 4, 2);
    layout->setSpacing(2);
    auto* row = new QHBoxLayout;
    layout->addLayout(row);
    const auto tool = [&](const char* icon, const QString& text, const QString& tip, std::function<void()> run, bool named = false) {
        auto* b = new QToolButton(m_timelinePanel);
        b->setIcon(Icons::get(QString::fromLatin1(icon)));
        b->setProperty("iconName", QString::fromLatin1(icon));
        b->setText(text);
        b->setToolTip(tip);
        b->setAutoRaise(true);
        b->setToolButtonStyle(named ? Qt::ToolButtonTextBesideIcon : Qt::ToolButtonIconOnly);
        connect(b, &QToolButton::clicked, this, std::move(run));
        row->addWidget(b);
        return b;
    };
    tool("player-skip-back", tr("To the start"), tr("To the start"), [this] { timelineTo(0.0, true); });
    m_timelinePlay = tool("player-play", tr("Play"), tr("Play the motion from here, or stop it here"), [this] {
        if (m_motionTime >= 0.0) {
            const double at = m_motionTime;
            stopJointPlay();
            timelineTo(at, true);
        } else {
            playMotion();
        }
    });
    auto* loop = tool("repeat", tr("Over and over"), tr("Over and over"), [] {});
    loop->setCheckable(true);
    connect(loop, &QToolButton::toggled, this, [this](bool on) { m_motionLoop = on; });
    auto* speed = new QComboBox(m_timelinePanel);
    for (const double f : {0.1, 0.25, 0.5, 1.0, 2.0, 4.0}) speed->addItem(QStringLiteral("%1×").arg(f), f);
    speed->setCurrentIndex(3);
    speed->setToolTip(tr("Playing speed"));
    connect(speed, &QComboBox::currentIndexChanged, this, [this, speed] { m_motionFactor = speed->currentData().toDouble(); });
    row->addWidget(speed);
    row->addSpacing(10);
    tool("keyframe", tr("Add Pose"), tr("Keep where the joints stand as a pose at the moment shown; at the end of the motion it is added after it"),
         [this] { addPoseAt(m_timeline->time(), true); }, true);
    tool("clock-bolt", tr("Fit Times to Speeds"),
         tr("Every way between two poses as short as the joints' speeds allow. A joint's speed is set in its parameters."), [this] { fitTimes(); }, true);
    tool("collision", tr("Check Collisions"), tr("The whole motion looked through for components that run into each other; the moments are shown red on the ruler"),
         [this] { checkMotionCollisions(); }, true);
    row->addStretch(1);
    m_timelineLabel = new QLabel(m_timelinePanel);
    row->addWidget(m_timelineLabel);
    tool("x", tr("Close"), tr("Close the timeline"), [this] { showTimeline(false); });

    m_timeline = new MotionTimeline(m_timelinePanel);
    layout->addWidget(m_timeline, 1);
    connect(m_timeline, &MotionTimeline::timeChanged, this, [this](double time, bool finished) { timelineTo(time, finished); });
    connect(m_timeline, &MotionTimeline::poseSelected, this, [this](ctrl3d::core::PoseId id) { selectPose(id); });
    connect(m_timeline, &MotionTimeline::posesEdited, this, [this](const std::vector<Pose>& poses, const QString& name, bool finished) {
        // Once the mouse or the menu is done with the timeline: it is filled anew.
        if (finished) QMetaObject::invokeMethod(this, [this, poses, name] {
            changePoses(poses, name.toUtf8().constData());
            timelineTo(m_timeline->time(), true);  // and the arm stands as the picture has it
        }, Qt::QueuedConnection);
    });
    connect(m_timeline, &MotionTimeline::insertRequested, this, [this](double time) { addPoseAt(time, false); });
    connect(m_timeline, &MotionTimeline::takeRequested, this, [this](ctrl3d::core::PoseId id) {
        std::vector<Pose> poses = m_document.poses();
        for (Pose& each : poses) {
            if (each.id != id) continue;
            each.values.clear();
            for (const Joint& joint : m_document.joints()) each.values.emplace_back(joint.id, joint.value);
        }
        changePoses(std::move(poses), "Update pose");
    });
    m_timelinePanel->hide();
    return m_timelinePanel;
}

void MainWindow::showTimeline(bool on) {
    m_timelineWanted = on;
    if (m_timelineAction != nullptr && m_timelineAction->isChecked() != on) {
        const QSignalBlocker quiet(m_timelineAction);
        m_timelineAction->setChecked(on);
        refreshIcons();
    }
    refreshTimeline();
}

void MainWindow::refreshTimeline() {
    if (m_timelinePanel == nullptr) return;
    const bool on = m_timelineWanted && isAssembly();
    if (m_timelinePanel->isHidden() == on) m_timelinePanel->setVisible(on);
    if (!on) return;
    m_timeline->setTool(toolPoint());
    m_timeline->setMotion(m_document.joints(), m_document.poses(), m_document.components());
    m_timeline->setTime(std::min(m_timeline->time(), ctrl3d::core::motionSeconds(m_document.poses())));
    const auto chosen = selectedPoses();
    m_timeline->setSelected(chosen.size() == 1 ? chosen.front() : 0);
    timelineText();
}

void MainWindow::timelineText() {
    if (m_timelineLabel == nullptr) return;
    m_timelineLabel->setText(tr("%1 of %2 s").arg(m_timeline->time(), 0, 'f', 2).arg(ctrl3d::core::motionSeconds(m_document.poses()), 0, 'f', 2));
}

// Shows the assembly at a moment of the motion; 'stay' leaves its joints there.
void MainWindow::timelineTo(double time, bool stay) {
    if (!isAssembly() || m_document.poses().empty()) return;
    if (m_motionTime >= 0.0) {
        m_motionTime = -1.0;
        m_motionTimer->stop();
        m_timelinePlay->setIcon(Icons::get("player-play"));
    }
    m_timeline->setTime(time);
    timelineText();
    // While a pose is dragged the timeline has it where it is going to be.
    auto joints = ctrl3d::core::jointsAt(m_document.joints(), m_timeline->poses(), time, &m_document.components());
    previewJoints(joints);
    if (!stay) return;
    // Going along the motion is not an edit: the joints stand there without a step to undo.
    if (!(joints == m_document.joints()) && m_document.setJoints(std::move(joints))) {
        QMetaObject::invokeMethod(this, [this] {
            updateProperties();
            updateTitle();
        }, Qt::QueuedConnection);
    }
}

bool MainWindow::changePoses(std::vector<Pose> poses, const char* name) {
    if (poses == m_document.poses()) return true;
    if (!m_history.execute(m_document, std::make_unique<ctrl3d::core::SetPosesCommand>(std::move(poses), name))) return false;
    // Poses do not touch the model: only what lists them is drawn anew.
    refreshTree();
    updateProperties();
    updateActions();
    updateTitle();
    refreshTimeline();
    return true;
}

void MainWindow::selectPose(ctrl3d::core::PoseId id) {
    for (QTreeWidgetItemIterator it(m_tree); *it != nullptr; ++it) {
        const QVariant value = (*it)->data(0, Qt::UserRole + 4);
        if (value.isValid() && value.toULongLong() == id) {
            m_tree->setCurrentItem(*it);
            return;
        }
    }
}

// A pose at a moment: with the joints as they stand, or as the motion has them then.
void MainWindow::addPoseAt(double time, bool standing) {
    if (!isAssembly()) return;
    if (m_document.joints().empty()) {
        savePose();  // says what is missing
        return;
    }
    stopJointPlay();
    std::vector<Pose> poses = m_document.poses();
    const double end = ctrl3d::core::motionSeconds(poses);
    const std::size_t at = ctrl3d::core::insertPose(poses, m_document.joints(), time, &m_document.components());
    if (standing || time >= end) {
        for (auto& [id, value] : poses[at].values) {
            if (const Joint* joint = m_document.findJoint(id)) value = joint->value;
        }
    }
    if (!changePoses(std::move(poses), "Save pose")) return;
    m_timeline->setTime(ctrl3d::core::poseTimes(m_document.poses())[at]);
    selectPose(m_document.poses()[at].id);
    timelineText();
}

void MainWindow::fitTimes() {
    if (m_document.poses().size() < 2) return;
    if (std::none_of(m_document.joints().begin(), m_document.joints().end(), [](const Joint& j) { return j.speed > 0.0; })) {
        statusBar()->showMessage(tr("No joint has a speed yet: click a joint in the tree and set its Fastest in the Parameters panel."), 8000);
        return;
    }
    stopJointPlay();
    const double before = ctrl3d::core::motionSeconds(m_document.poses());
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto poses = ctrl3d::core::fitPoseTimes(m_document.joints(), m_document.poses(), m_document.components());
    QApplication::restoreOverrideCursor();
    changePoses(std::move(poses), "Fit pose times");
    statusBar()->showMessage(tr("The motion takes %1 s, before it took %2 s.").arg(ctrl3d::core::motionSeconds(m_document.poses()), 0, 'f', 2).arg(before, 0, 'f', 2), 8000);
}

void MainWindow::checkMotionCollisions() {
    const double length = ctrl3d::core::motionSeconds(m_document.poses());
    if (m_document.poses().size() < 2 || length <= 0.0) return;
    stopJointPlay();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const int steps = std::clamp(static_cast<int>(std::ceil(length / 0.05)), 20, 600);
    std::vector<std::pair<double, double>> spans;
    QString first;
    for (int k = 0; k <= steps; ++k) {
        const double time = length * k / steps;
        std::vector<ctrl3d::core::Component> now = m_document.components();
        ctrl3d::core::applyJoints(now, ctrl3d::core::jointsAt(m_document.joints(), m_document.poses(), time, &m_document.components()));
        const auto pairs = collisionsAt(now);
        if (pairs.empty()) continue;
        if (first.isEmpty()) {
            const auto* a = m_document.findComponent(pairs.front().a);
            const auto* b = m_document.findComponent(pairs.front().b);
            if (a != nullptr && b != nullptr) {
                first = tr("%1 runs into %2 at %3 s").arg(QString::fromStdString(a->name), QString::fromStdString(b->name)).arg(time, 0, 'f', 2);
            }
        }
        const double half = length / steps / 2.0;
        if (!spans.empty() && time - half <= spans.back().second + 1e-9) spans.back().second = std::min(time + half, length);
        else spans.emplace_back(std::max(time - half, 0.0), std::min(time + half, length));
    }
    QApplication::restoreOverrideCursor();
    statusBar()->showMessage(spans.empty() ? tr("Nothing runs into anything on the way.") : tr("%1. The moments are red on the ruler.").arg(first), 10000);
    m_timeline->setHits(std::move(spans));
}

// ---------------------------------------------------------------------------
// The tool brought to a place

void MainWindow::moveTool() {
    if (!isAssembly()) return;
    if (m_document.joints().empty()) {
        statusBar()->showMessage(tr("There are no joints yet. Add a revolute or a prismatic joint first."), 7000);
        return;
    }
    if (m_toolWindow != nullptr) {
        m_toolWindow->raise();
        m_toolWindow->activateWindow();
        return;
    }
    stopJointPlay();
    auto* dialog = new QDialog(this);
    m_toolWindow = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Move Tool"));
    auto* layout = new QVBoxLayout(dialog);

    auto* toolBox = new QGroupBox(tr("Tool"), dialog);
    auto* toolForm = new QFormLayout(toolBox);
    auto* part = new QComboBox(toolBox);
    for (const Joint& joint : m_document.joints()) {
        if (const auto* c = m_document.findComponent(joint.moving)) {
            part->addItem(QString::fromStdString(c->name), QVariant::fromValue<qulonglong>(c->id));
        }
    }
    part->setCurrentIndex(std::max(0, part->findData(QVariant::fromValue<qulonglong>(toolPoint().tip))));
    toolForm->addRow(tr("Moved part:"), part);
    auto* where = new QLabel(toolBox);
    toolForm->addRow(tr("Tool point:"), where);
    auto* pickTool = new QPushButton(Icons::get("pointer"), tr("Pick on the Part"), toolBox);
    pickTool->setCheckable(true);
    pickTool->setToolTip(tr("Click a face, a round edge or a corner of the moved part: the tool points out of the face or along the axis"));
    toolForm->addRow(QString(), pickTool);
    layout->addWidget(toolBox);

    auto* targetBox = new QGroupBox(tr("Where to, in the assembly"), dialog);
    auto* grid = new QGridLayout(targetBox);
    const QString names[6] = {QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z"), QStringLiteral("A"), QStringLiteral("B"), QStringLiteral("C")};
    const QString tips[6] = {{}, {}, {}, tr("Turned about Z"), tr("Turned about Y"), tr("Turned about X")};
    std::array<QDoubleSpinBox*, 6> value{};
    std::array<QToolButton*, 12> jog{};
    for (int i = 0; i < 6; ++i) {
        const int column = i < 3 ? 0 : 4;
        auto* label = new QLabel(names[i], targetBox);
        label->setToolTip(tips[i]);
        grid->addWidget(label, i % 3, column);
        value[i] = new QDoubleSpinBox(targetBox);
        value[i]->setRange(-1e6, 1e6);
        value[i]->setDecimals(2);
        value[i]->setSuffix(i < 3 ? QStringLiteral(" mm") : QStringLiteral("°"));
        value[i]->setKeyboardTracking(false);
        value[i]->setButtonSymbols(QAbstractSpinBox::NoButtons);
        value[i]->setToolTip(tips[i]);
        grid->addWidget(value[i], i % 3, column + 1);
        for (int s = 0; s < 2; ++s) {
            auto* b = jog[i * 2 + s] = new QToolButton(targetBox);
            b->setText(s == 0 ? QStringLiteral("−") : QStringLiteral("+"));
            b->setAutoRepeat(true);
            b->setAutoRepeatInterval(120);
            grid->addWidget(b, i % 3, column + 2 + s);
        }
    }
    layout->addWidget(targetBox);

    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* steps = new QHBoxLayout;
    auto* stepLength = new QDoubleSpinBox(dialog);
    stepLength->setRange(0.01, 10000.0);
    stepLength->setValue(10.0);
    stepLength->setSuffix(QStringLiteral(" mm"));
    auto* stepAngle = new QDoubleSpinBox(dialog);
    stepAngle->setRange(0.01, 180.0);
    stepAngle->setValue(5.0);
    stepAngle->setSuffix(QStringLiteral("°"));
    auto* frame = new QComboBox(dialog);
    frame->addItem(tr("along the assembly's axes"));
    frame->addItem(tr("along the tool's axes"));
    steps->addWidget(stepLength);
    steps->addWidget(stepAngle);
    steps->addWidget(frame, 1);
    form->addRow(tr("Step of − and +:"), steps);
    auto* hold = new QComboBox(dialog);
    hold->addItem(tr("as given, the whole of it"), static_cast<int>(ctrl3d::core::ReachHold::Frame));
    hold->addItem(tr("the tool's axis as given, turned about it as it comes"), static_cast<int>(ctrl3d::core::ReachHold::Axis));
    hold->addItem(tr("as it comes, only the place counts"), static_cast<int>(ctrl3d::core::ReachHold::Place));
    form->addRow(tr("Direction:"), hold);
    auto* face = new QHBoxLayout;
    auto* onFace = new QPushButton(Icons::get("pointer"), tr("Onto a Clicked Face"), dialog);
    onFace->setCheckable(true);
    onFace->setToolTip(tr("Click a place on the model: the tool comes there square to the face, this far away from it"));
    auto* gap = new QDoubleSpinBox(dialog);
    gap->setRange(-10000.0, 10000.0);
    gap->setSuffix(QStringLiteral(" mm"));
    gap->setToolTip(tr("Distance from the face"));
    face->addWidget(onFace, 1);
    face->addWidget(gap);
    form->addRow(tr("Place:"), face);
    auto* state = new QLabel(dialog);
    state->setWordWrap(true);
    state->setMinimumHeight(state->fontMetrics().height() * 2 + 4);
    layout->addWidget(state);
    auto* buttons = new QHBoxLayout;
    layout->addLayout(buttons);
    auto* straight = new QCheckBox(tr("In a straight line"), dialog);
    straight->setToolTip(tr("The tool goes to the pose in a straight line, turning evenly, not each joint by itself"));
    auto* keep = new QPushButton(Icons::get("keyframe"), tr("Save Pose"), dialog);
    auto* close = new QPushButton(tr("Close"), dialog);
    keep->setAutoDefault(false);
    close->setAutoDefault(false);
    onFace->setAutoDefault(false);
    pickTool->setAutoDefault(false);
    buttons->addWidget(straight);
    buttons->addStretch(1);
    buttons->addWidget(keep);
    buttons->addWidget(close);

    struct State {
        ToolPoint tool;
        std::vector<Joint> shown;  // the joints the fields were filled for
        ctrl3d::core::DocumentType type;
    };
    auto now = std::make_shared<State>();
    now->tool = toolPoint();

    const auto fill = [=, this] {
        const Transform at = ctrl3d::core::carriedFrame(m_document.joints(), m_document.components(), now->tool.tip, now->tool.frame);
        const auto turn = ctrl3d::core::robot::toRpy(at);
        const double now6[6] = {at.m[3], at.m[7], at.m[11], turn[2], turn[1], turn[0]};
        for (int i = 0; i < 6; ++i) {
            const QSignalBlocker quiet(value[i]);
            value[i]->setValue(std::abs(now6[i]) < 0.005 ? 0.0 : now6[i]);
        }
        const auto& f = now->tool.frame.m;
        where->setText(tr("%1, %2, %3 mm in the part").arg(f[3], 0, 'f', 1).arg(f[7], 0, 'f', 1).arg(f[11], 0, 'f', 1));
        now->shown = m_document.joints();
    };
    const auto go = [=, this](const Transform& target) {
        stopJointPlay();
        std::vector<Joint> joints = m_document.joints();
        ctrl3d::core::ReachOptions options;
        options.hold = static_cast<ctrl3d::core::ReachHold>(hold->currentData().toInt());
        // For a pose reached in a line the arm goes there in one, and keeps its stand.
        const bool line = straight->isChecked() && options.hold == ctrl3d::core::ReachHold::Frame;
        const auto left = line ? ctrl3d::core::reachStraight(joints, m_document.components(), now->tool.tip, now->tool.frame, target)
                               : ctrl3d::core::reachFrame(joints, m_document.components(), now->tool.tip, now->tool.frame, target, options);
        if (left.reached) {
            state->setText(tr("There."));
        } else {
            QString text = (line ? tr("The arm does not get there in a straight line: %1 mm") : tr("The arm does not get there: %1 mm")).arg(left.distance, 0, 'f', 2);
            if (options.hold != ctrl3d::core::ReachHold::Place) text += tr(" and %1° short").arg(left.angle, 0, 'f', 2);
            QStringList ends;
            for (const Joint& j : joints) {
                if (j.driver == 0 && j.high > j.low && (j.value <= j.low + 1e-6 || j.value >= j.high - 1e-6)) ends << QString::fromStdString(j.name);
            }
            if (!ends.isEmpty()) text += tr("; at their end: %1").arg(ends.join(QStringLiteral(", ")));
            state->setText(text + QLatin1Char('.'));
        }
        if (!(joints == m_document.joints())) execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Move tool"));
        fill();
    };
    const auto wanted = [=] {
        return ctrl3d::core::robot::fromRpy(value[0]->value(), value[1]->value(), value[2]->value(), value[5]->value(), value[4]->value(), value[3]->value());
    };
    const auto keepTool = [=, this] {
        auto properties = m_document.properties();
        properties[ctrl3d::core::kToolPointProperty] = ctrl3d::core::toolPointText(now->tool);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Tool point"));
        fill();
    };
    for (int i = 0; i < 6; ++i) {
        connect(value[i], &QDoubleSpinBox::valueChanged, dialog, [go, wanted] { go(wanted()); });
        for (int s = 0; s < 2; ++s) {
            connect(jog[i * 2 + s], &QToolButton::clicked, dialog, [=, this] {
                const Transform at = ctrl3d::core::carriedFrame(m_document.joints(), m_document.components(), now->tool.tip, now->tool.frame);
                const double by = (s == 0 ? -1.0 : 1.0) * (i < 3 ? stepLength->value() : stepAngle->value());
                const std::array<double, 3> axis = i == 0 || i == 5 ? std::array<double, 3>{1, 0, 0} : i == 1 || i == 4 ? std::array<double, 3>{0, 1, 0} : std::array<double, 3>{0, 0, 1};
                const Transform step = i < 3 ? Transform::translation(axis[0] * by, axis[1] * by, axis[2] * by)
                                             : Transform::rotation(axis[0], axis[1], axis[2], by * 3.14159265358979323846 / 180.0);
                if (frame->currentIndex() == 1) {
                    go(at * step);
                } else {
                    // About the tool point, not about the assembly's origin.
                    const Transform to = Transform::translation(at.m[3], at.m[7], at.m[11]);
                    go(to * step * to.inverse() * at);
                }
            });
        }
    }
    connect(part, &QComboBox::activated, dialog, [=] {
        now->tool = {part->currentData().toULongLong(), {}};
        keepTool();
    });
    // A click in the view, for the tool point or for where it is to go.
    const auto endPick = [this] {
        m_toolPick = nullptr;
        m_viewport->clearSelection();
    };
    connect(pickTool, &QPushButton::toggled, dialog, [=, this](bool on) {
        if (!on) {
            if (!onFace->isChecked()) endPick();
            return;
        }
        onFace->setChecked(false);
        m_viewport->clearSelection();
        state->setText(tr("Click a face, a round edge or a corner of the moved part."));
        m_toolPick = [=, this] {
            const auto anchor = anchorOfSelection();
            if (!anchor) return;
            if (anchor->component != now->tool.tip) {
                state->setText(tr("That is another part. Click the moved part, or choose it in Moved part."));
                return;
            }
            Transform at = now->tool.frame;
            if (anchor->kind == ctrl3d::core::MateAnchor::Kind::Point) {
                for (int k = 0; k < 3; ++k) at.m[3 + 4 * k] = anchor->point[k];
            } else {
                at = frameAlong(anchor->point, anchor->direction);
            }
            now->tool.frame = at;
            state->setText(tr("The tool point is set."));
            QTimer::singleShot(0, dialog, [=] {
                pickTool->setChecked(false);
                keepTool();
            });
        };
    });
    connect(onFace, &QPushButton::toggled, dialog, [=, this](bool on) {
        if (!on) {
            if (!pickTool->isChecked()) endPick();
            return;
        }
        pickTool->setChecked(false);
        m_viewport->clearSelection();
        state->setText(tr("Click the place on a face the tool is to come to. Click the button again to end."));
        m_toolPick = [=, this] {
            const auto anchor = anchorOfSelection();
            const auto* on = anchor ? m_document.findComponent(anchor->component) : nullptr;
            if (on == nullptr) return;
            if (ctrl3d::core::jointChainLength(m_document.joints(), on->id) > 0 && on->id == now->tool.tip) {
                state->setText(tr("That is the moved part itself."));
                return;
            }
            const auto world = [on](const std::array<double, 3>& p) { return on->placement.apply(p); };
            const auto a = world(anchor->point);
            const auto b = world({anchor->point[0] + anchor->direction[0], anchor->point[1] + anchor->direction[1], anchor->point[2] + anchor->direction[2]});
            std::array<double, 3> out{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            const QVector3D p = m_viewport->pickedPoint();
            std::array<double, 3> at{p.x(), p.y(), p.z()};
            Transform target = ctrl3d::core::carriedFrame(m_document.joints(), m_document.components(), now->tool.tip, now->tool.frame);
            if (anchor->kind == ctrl3d::core::MateAnchor::Kind::Plane) {
                // Into the face, turned the way the tool is turned now as near as that allows.
                const double size = std::max(std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]), 1e-12);
                for (double& v : out) v /= size;
                // On the face itself: the click is known only as finely as the screen.
                const double off = (at[0] - a[0]) * out[0] + (at[1] - a[1]) * out[1] + (at[2] - a[2]) * out[2];
                for (int k = 0; k < 3; ++k) at[k] += out[k] * (gap->value() - off);
                std::array<double, 3> z{-out[0], -out[1], -out[2]}, x{target.m[0], target.m[4], target.m[8]};
                const double along = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
                for (int k = 0; k < 3; ++k) x[k] -= z[k] * along;
                const double flat = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
                if (flat < 0.05) {
                    target = frameAlong(at, z);
                } else {
                    for (double& v : x) v /= flat;
                    const std::array<double, 3> y{z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
                    target = {{x[0], y[0], z[0], at[0], x[1], y[1], z[1], at[1], x[2], y[2], z[2], at[2]}};
                }
            } else {
                // A corner or a round edge: the place, the tool looking as it does.
                if (!m_viewport->selectedEdges().empty()) at = a;
                for (int k = 0; k < 3; ++k) target.m[3 + 4 * k] = at[k];
            }
            QTimer::singleShot(0, dialog, [=, this] {
                m_viewport->clearSelection();
                go(target);
            });
        };
    });
    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        std::vector<Pose> poses = m_document.poses();
        Pose pose;
        for (const Joint& joint : m_document.joints()) pose.values.emplace_back(joint.id, joint.value);
        pose.straight = straight->isChecked() && !poses.empty();
        if (pose.straight) pose.tip = now->tool.tip, pose.tool = now->tool.frame;
        poses.push_back(std::move(pose));
        changePoses(std::move(poses), "Save pose");
        const auto report = ctrl3d::core::checkMotion(m_document.joints(), m_document.poses(), m_document.components());
        QString text = tr("Pose saved: %1 in the motion.").arg(m_document.poses().size());
        for (const auto& stray : report.strays) {
            if (stray.pose == m_document.poses().back().id) {
                text += QLatin1Char(' ') + tr("The arm cannot follow the straight line here: %1 mm and %2° off at %3 s.").arg(stray.distance, 0, 'f', 1).arg(stray.angle, 0, 'f', 1).arg(stray.time, 0, 'f', 2);
            }
        }
        state->setText(text);
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    // The arm moved some other way (dragged, a pose): the fields follow. Another document: away.
    auto* watch = new QTimer(dialog);
    watch->setInterval(300);
    const int slot = m_current;
    connect(watch, &QTimer::timeout, dialog, [=, this] {
        if (slot != m_current || !isAssembly() || m_document.findComponent(now->tool.tip) == nullptr) {
            dialog->close();
        } else if (!(now->shown == m_document.joints()) && m_motionTime < 0.0) {
            fill();
        }
    });
    watch->start();
    connect(dialog, &QObject::destroyed, this, [this] { m_toolPick = nullptr; });
    fill();
    dialog->adjustSize();
    // Beside the arm, not over it.
    dialog->move(m_viewport->mapToGlobal(QPoint(std::max(8, m_viewport->width() - dialog->width() - 12), 60)));
    dialog->show();
}
