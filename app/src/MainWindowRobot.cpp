// Robots in the app: the library (the ROS-Industrial models compiled in, unpacked on first use),
// a robot placed in the assembly, and the Robot window that moves it - axis by axis, or its tool to
// a pose by inverse kinematics, jogged along X, Y, Z and turned about A, B, C.
#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSlider>
#include <QStandardPaths>
#include <QStatusBar>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <memory>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/core/Robot.h"
#include "ctrl3d/io/RobotFiles.h"

namespace rb = ctrl3d::core::robot;

QString MainWindow::robotFolder(const QString& id) {
    // Unpacked from the program's resources the first time, and again when they change.
    const QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/robots/") + id;
    const QDir source(QStringLiteral(":/robots/") + id);
    if (!source.exists()) return QString();
    QDir().mkpath(folder);
    for (const QString& name : source.entryList(QDir::Files)) {
        const QString from = source.filePath(name), to = folder + QLatin1Char('/') + name;
        // Unchanged: the same bytes (a robot's colours may change while its size stays).
        if (QFileInfo(to).size() == QFileInfo(from).size()) {
            QFile a(from), b(to);
            if (a.open(QIODevice::ReadOnly) && b.open(QIODevice::ReadOnly) && a.readAll() == b.readAll()) continue;
        }
        QFile::remove(to);
        QFile::copy(from, to);
        QFile::setPermissions(to, QFile::ReadOwner | QFile::WriteOwner | QFile::ReadUser | QFile::WriteUser);
    }
    return folder;
}

void MainWindow::placeRobot(const QString& id) {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Robot"), tr("A robot is placed in an assembly: open or start one first."));
        return;
    }
    const QString folder = robotFolder(id);
    if (folder.isEmpty()) return;
    int n = 1;
    while (m_document.properties().count(std::string(ctrl3d::io::kRobotProperty) + "R" + std::to_string(n))) ++n;
    const std::string name = "R" + std::to_string(n);
    // Its meshes beside the assembly, so that the assembly opens on another computer too.
    QString meshes = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/robot-meshes");
    if (!m_filePath.isEmpty()) meshes = QFileInfo(m_filePath).dir().filePath(QStringLiteral("robots"));
    std::string error;
    const auto made = ctrl3d::io::placeRobot(m_document, folder.toStdString(), meshes.toStdString(), name, {0, 0, 0}, 0.0, &error);
    if (!made) {
        QMessageBox::warning(this, tr("Robot"), QString::fromStdString(error));
        return;
    }
    auto components = m_document.components();
    components.insert(components.end(), made->components.begin(), made->components.end());
    auto properties = m_document.properties();
    properties[made->property] = made->propertyValue;
    execute(std::make_unique<ctrl3d::core::SetRouteCommand>(std::move(components), m_document.mates(), properties, "Place robot"));
    auto joints = m_document.joints();
    joints.insert(joints.end(), made->joints.begin(), made->joints.end());
    execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Robot joints"));
    statusBar()->showMessage(tr("Robot %1 placed. Motion > Robot moves it.").arg(QString::fromStdString(name)), 6000);
    robotJog(QString::fromStdString(name));
}

void MainWindow::robotJog(const QString& wanted) {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || ctrl3d::io::robotsOf(m_document).empty()) {
        QMessageBox::information(this, tr("Robot"), tr("Place a robot from the Library (Robots) first."));
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Robot"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    auto* top = new QFormLayout;
    layout->addLayout(top);
    auto* which = new QComboBox(dialog);
    for (const auto& r : ctrl3d::io::robotsOf(m_document)) which->addItem(QString::fromStdString(r.name), QString::fromStdString(r.name));
    if (which->findData(wanted) >= 0) which->setCurrentIndex(which->findData(wanted));
    top->addRow(tr("Robot:"), which);
    auto* model = new QLabel(dialog);
    model->setWordWrap(true);
    top->addRow(QString(), model);

    struct State {
        ctrl3d::io::PlacedRobot placed;
        std::optional<rb::RobotModel> robot;
        std::vector<double> axes;
        std::vector<QSlider*> sliders;
        std::vector<QDoubleSpinBox*> boxes;
        bool quiet = false;
    };
    auto state = std::make_shared<State>();
    auto* axesBox = new QGroupBox(tr("Axes"), dialog);
    auto* axesGrid = new QGridLayout(axesBox);
    layout->addWidget(axesBox);
    auto* poseBox = new QGroupBox(tr("Tool (TCP) in the robot's base"), dialog);
    auto* poseGrid = new QGridLayout(poseBox);
    layout->addWidget(poseBox);
    const QStringList poseNames{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z"), QStringLiteral("A"), QStringLiteral("B"), QStringLiteral("C")};
    std::vector<QDoubleSpinBox*> pose;
    auto* step = new QDoubleSpinBox(poseBox);
    step->setRange(0.1, 500);
    step->setValue(10.0);
    step->setSuffix(tr(" mm / °"));
    step->setToolTip(tr("How far one jog moves: millimetres along X, Y, Z; degrees about A, B, C"));
    for (int k = 0; k < 6; ++k) {
        poseGrid->addWidget(new QLabel(poseNames[k], poseBox), k, 0);
        auto* box = new QDoubleSpinBox(poseBox);
        box->setRange(k < 3 ? -100000 : -360, k < 3 ? 100000 : 360);
        box->setDecimals(k < 3 ? 2 : 3);
        box->setSuffix(k < 3 ? QStringLiteral(" mm") : QStringLiteral("°"));
        box->setKeyboardTracking(false);
        poseGrid->addWidget(box, k, 1);
        pose.push_back(box);
        auto* minus = new QPushButton(QStringLiteral("−"), poseBox);
        auto* plus = new QPushButton(QStringLiteral("+"), poseBox);
        minus->setFixedWidth(32);
        plus->setFixedWidth(32);
        minus->setAutoRepeat(true);
        plus->setAutoRepeat(true);
        poseGrid->addWidget(minus, k, 2);
        poseGrid->addWidget(plus, k, 3);
        connect(minus, &QPushButton::clicked, dialog, [box, step] { box->setValue(box->value() - step->value()); });
        connect(plus, &QPushButton::clicked, dialog, [box, step] { box->setValue(box->value() + step->value()); });
    }
    poseGrid->addWidget(new QLabel(tr("Step:"), poseBox), 6, 0);
    poseGrid->addWidget(step, 6, 1);
    // The arm's configuration: the same tool pose reached another way.
    auto* configuration = new QComboBox(poseBox);
    configuration->setToolTip(tr("The arm's configuration (KUKA Status, ABB cfx, FANUC config): the same tool pose with the arm "
                                 "turned to the back, the elbow down or the wrist flipped. Pick one to move the robot to it."));
    for (int k = 0; k < 8; ++k) {
        rb::ArmConfig c;
        c.front = !(k & 4);
        c.elbowUp = !(k & 2);
        c.flip = k & 1;
        configuration->addItem(tr("%1, %2, %3").arg(c.front ? tr("Front") : tr("Back"), c.elbowUp ? tr("elbow up") : tr("elbow down"),
                                                    c.flip ? tr("wrist flipped") : tr("wrist not flipped")),
                               k);
    }
    poseGrid->addWidget(new QLabel(tr("Configuration:"), poseBox), 7, 0);
    poseGrid->addWidget(configuration, 7, 1, 1, 3);
    auto* status = new QLabel(dialog);
    status->setWordWrap(true);
    layout->addWidget(status);
    auto* toolBox = new QGroupBox(tr("Tool on the flange"), dialog);
    auto* toolGrid = new QHBoxLayout(toolBox);
    std::vector<QDoubleSpinBox*> tool;
    for (const QString& t : {QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")}) {
        toolGrid->addWidget(new QLabel(t, toolBox));
        auto* box = new QDoubleSpinBox(toolBox);
        box->setRange(-5000, 5000);
        box->setSuffix(QStringLiteral(" mm"));
        box->setKeyboardTracking(false);
        toolGrid->addWidget(box, 1);
        tool.push_back(box);
    }
    layout->addWidget(toolBox);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, dialog);
    QPushButton* home = buttons->addButton(tr("Home"), QDialogButtonBox::ActionRole);
    home->setToolTip(tr("Every axis to zero"));
    QPushButton* keep = buttons->addButton(tr("Keep Pose"), QDialogButtonBox::ActionRole);
    keep->setToolTip(tr("Keeps where the robot stands as a pose of the assembly, for a motion study through the poses"));
    layout->addWidget(buttons);

    const auto findAxisJoint = [this, state](int k) -> const ctrl3d::core::Joint* {
        const auto main = state->robot->axes();
        if (k >= static_cast<int>(main.size()) || main[k] >= static_cast<int>(state->placed.joints.size())) return nullptr;
        return m_document.findJoint(state->placed.joints[static_cast<std::size_t>(main[k])]);
    };
    // Shows the robot at the state's axes: the view, the sliders, the tool's pose.
    const auto show = [=, this](bool commit) {
        if (!state->robot) return;
        const auto main = state->robot->axes();
        auto joints = m_document.joints();
        for (std::size_t k = 0; k < main.size() && k < state->axes.size(); ++k) {
            const std::size_t index = static_cast<std::size_t>(main[k]);
            if (index < state->placed.joints.size()) ctrl3d::core::driveJoint(joints, state->placed.joints[index], state->axes[k]);
        }
        const auto free = ctrl3d::io::robotFreeLinks(state->placed, *state->robot, state->axes);
        if (commit) {
            execute(std::make_unique<ctrl3d::core::SetJointsCommand>(joints, "Move robot", free));
        } else if (free.empty()) {
            previewJoints(joints);
        } else {
            // A delta: its rods and platform placed by its geometry, not by joints.
            ctrl3d::core::study::Frame f;
            for (const auto& j : joints) f.values.push_back({j.id, j.value});
            for (const auto& [id, placement] : free) f.carried.push_back({id, 0, placement});
            previewFrame(f);
        }
        state->quiet = true;
        for (std::size_t k = 0; k < state->sliders.size() && k < state->axes.size(); ++k) {
            state->sliders[k]->setValue(static_cast<int>(std::lround(state->axes[k] * 10.0)));
            state->boxes[k]->setValue(state->axes[k]);
        }
        const auto tcp = rb::flangePose(*state->robot, state->axes) * state->placed.tool;
        const auto abc = rb::toRpy(tcp);
        const double values[6] = {tcp.m[3], tcp.m[7], tcp.m[11], abc[2], abc[1], abc[0]};
        for (int k = 0; k < 6; ++k) pose[k]->setValue(values[k]);
        const bool arm = !state->robot->delta && state->robot->axes().size() >= 6;
        configuration->setEnabled(arm);
        if (arm) {
            const rb::ArmConfig c = rb::armConfig(*state->robot, state->axes);
            configuration->setCurrentIndex((c.front ? 0 : 4) + (c.elbowUp ? 0 : 2) + (c.flip ? 1 : 0));
        }
        const double m = rb::manipulability(*state->robot, state->axes, state->placed.tool);
        status->setText(m < 0.01 ? tr("<b>Near a singularity</b>: the axes turn fast for small moves of the tool.") : QString());
        state->quiet = false;
    };
    const auto load = [=, this] {
        state->placed = {};
        for (const auto& r : ctrl3d::io::robotsOf(m_document)) {
            if (QString::fromStdString(r.name) == which->currentData().toString()) state->placed = r;
        }
        std::string error;
        state->robot = ctrl3d::io::loadRobot(state->placed.folder, &error);
        // The axes' rows again.
        while (QLayoutItem* item = axesGrid->takeAt(0)) {
            delete item->widget();
            delete item;
        }
        state->sliders.clear();
        state->boxes.clear();
        state->axes.clear();
        if (!state->robot) {
            model->setText(QString::fromStdString(error));
            return;
        }
        const auto& r = *state->robot;
        model->setText(tr("%1 %2 - payload %3 kg, reach %4 mm. Model: %5 (%6).")
                           .arg(QString::fromStdString(r.maker), QString::fromStdString(r.name))
                           .arg(r.payload)
                           .arg(r.reach)
                           .arg(QString::fromStdString(r.source), QString::fromStdString(r.licence)) +
                       (r.notice.empty() ? QString() : QStringLiteral(" ") + QString::fromStdString(r.notice)));
        const auto main = r.axes();
        for (std::size_t k = 0; k < main.size(); ++k) {
            const auto& j = r.joints[static_cast<std::size_t>(main[k])];
            const auto* now = findAxisJoint(static_cast<int>(k));
            state->axes.push_back(now ? now->value : 0.0);
            axesGrid->addWidget(new QLabel(QString::fromStdString(j.name), axesBox), static_cast<int>(k), 0);
            auto* slider = new QSlider(Qt::Horizontal, axesBox);
            slider->setRange(static_cast<int>(std::lround(j.low * 10)), static_cast<int>(std::lround(j.high * 10)));
            slider->setMinimumWidth(220);
            auto* box = new QDoubleSpinBox(axesBox);
            box->setRange(j.low, j.high);
            box->setDecimals(2);
            box->setSuffix(j.revolute ? QStringLiteral("°") : QStringLiteral(" mm"));
            box->setKeyboardTracking(false);
            box->setToolTip(tr("%1 to %2, up to %3 per second").arg(j.low).arg(j.high).arg(j.speed));
            axesGrid->addWidget(slider, static_cast<int>(k), 1);
            axesGrid->addWidget(box, static_cast<int>(k), 2);
            state->sliders.push_back(slider);
            state->boxes.push_back(box);
            connect(slider, &QSlider::valueChanged, dialog, [=](int v) {
                if (state->quiet) return;
                state->axes[k] = v / 10.0;
                show(false);
            });
            connect(slider, &QSlider::sliderReleased, dialog, [=] { show(true); });
            connect(box, &QDoubleSpinBox::valueChanged, dialog, [=](double v) {
                if (state->quiet) return;
                state->axes[k] = v;
                show(true);
            });
        }
        state->quiet = true;
        for (int k = 0; k < 3; ++k) tool[k]->setValue(state->placed.tool.m[k * 4 + 3]);
        state->quiet = false;
        show(false);
    };
    // The tool to the pose in the boxes: inverse kinematics from where it stands.
    for (int k = 0; k < 6; ++k) {
        connect(pose[k], &QDoubleSpinBox::valueChanged, dialog, [=](double) {
            if (state->quiet || !state->robot) return;
            const auto target = rb::fromRpy(pose[0]->value(), pose[1]->value(), pose[2]->value(), pose[5]->value(), pose[4]->value(), pose[3]->value());
            const auto ik = rb::inverse(*state->robot, target, state->axes, state->placed.tool);
            if (!ik.reached) {
                status->setText(tr("<b>Out of reach</b> (%1 mm, %2° away): the robot stays.").arg(ik.positionError, 0, 'f', 1).arg(ik.angleError, 0, 'f', 1));
                show(false);
                return;
            }
            state->axes = ik.axes;
            show(true);
        });
    }
    for (QDoubleSpinBox* box : tool) {
        connect(box, &QDoubleSpinBox::valueChanged, dialog, [=, this](double) {
            if (state->quiet || !state->robot) return;
            state->placed.tool = ctrl3d::core::Transform::translation(tool[0]->value(), tool[1]->value(), tool[2]->value());
            auto properties = m_document.properties();
            properties[std::string(ctrl3d::io::kRobotProperty) + state->placed.name] = ctrl3d::io::placedRobotText(state->placed);
            execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Robot tool"));
            show(false);
        });
    }
    connect(configuration, &QComboBox::activated, dialog, [=](int index) {
        if (state->quiet || !state->robot) return;
        rb::ArmConfig want;
        want.front = !(index & 4);
        want.elbowUp = !(index & 2);
        want.flip = index & 1;
        const auto target = rb::flangePose(*state->robot, state->axes) * state->placed.tool;
        const auto ik = rb::inverseIn(*state->robot, target, state->axes, want, state->placed.tool);
        if (!ik) {
            show(false);
            status->setText(tr("<b>Not reached in that configuration</b>: the robot stays."));
            return;
        }
        state->axes = ik->axes;
        show(true);
    });
    connect(which, &QComboBox::currentIndexChanged, dialog, load);
    connect(home, &QPushButton::clicked, dialog, [=] {
        std::fill(state->axes.begin(), state->axes.end(), 0.0);
        show(true);
    });
    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        show(true);
        auto poses = m_document.poses();
        ctrl3d::core::Pose p;
        for (const auto& existing : poses) p.id = std::max(p.id, existing.id);
        ++p.id;
        p.name = tr("Pose %1").arg(poses.size() + 1).toStdString();
        for (const auto& j : m_document.joints()) p.values.push_back({j.id, j.value});
        poses.push_back(p);
        execute(std::make_unique<ctrl3d::core::SetPosesCommand>(std::move(poses), "Keep pose"));
        statusBar()->showMessage(tr("Pose kept."), 3000);
    });
    connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this] { previewJoints(m_document.joints()); });
    load();
    dialog->show();
}
