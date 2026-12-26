// ROS in the app: a robot or mechanism from a URDF or xacro file, the assembly written as a ROS 2
// description package, and the live link through rosbridge - the assembly following a robot's
// /joint_states, publishing its own, and sending a motion study to a joint trajectory controller.
#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPointer>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTime>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

#include <cmath>
#include <map>
#include <memory>
#include <set>

#include "RosBridge.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Urdf.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/RobotFiles.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

// The factor from ctrl3CAD's joint values (degrees, mm) to ROS's (radians, m).
double toRos(const ctrl3d::core::Joint& j) { return j.type == ctrl3d::core::Joint::Type::Revolute ? kPi / 180.0 : 0.001; }

}  // namespace

void MainWindow::importUrdf() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Import URDF"), tr("A robot is placed in an assembly: open or start one first."));
        return;
    }
    QSettings settings;
    const QString path = QFileDialog::getOpenFileName(this, tr("Import URDF"), settings.value(QStringLiteral("ros/urdfFolder")).toString(),
                                                      tr("ROS robot descriptions (*.urdf *.xacro *.urdf.xacro);;All files (*)"));
    if (path.isEmpty()) return;
    settings.setValue(QStringLiteral("ros/urdfFolder"), QFileInfo(path).absolutePath());
    ctrl3d::geom::UrdfOptions options;
    // Its arguments and where the ROS packages are, when it has arguments or a package cannot be found.
    const auto arguments = ctrl3d::geom::xacroArguments(path.toStdString());
    QString packages = settings.value(QStringLiteral("ros/packages")).toString();
    const auto ask = [&](const QString& problem) {
        QDialog dialog(this);
        dialog.setWindowTitle(tr("Import URDF"));
        auto* layout = new QVBoxLayout(&dialog);
        if (!problem.isEmpty()) {
            auto* note = new QLabel(problem, &dialog);
            note->setWordWrap(true);
            layout->addWidget(note);
        }
        auto* form = new QFormLayout;
        layout->addLayout(form);
        std::vector<std::pair<std::string, QLineEdit*>> edits;
        for (const auto& [name, fallback] : arguments) {
            auto* edit = new QLineEdit(&dialog);
            const auto given = options.args.find(name);
            edit->setText(QString::fromStdString(given != options.args.end() ? given->second : fallback));
            edit->setPlaceholderText(tr("(empty)"));
            form->addRow(QString::fromStdString(name) + QLatin1Char(':'), edit);
            edits.emplace_back(name, edit);
        }
        auto* folderRow = new QHBoxLayout;
        auto* folder = new QLineEdit(packages, &dialog);
        folder->setPlaceholderText(tr("the packages around the file"));
        auto* browse = new QPushButton(tr("Browse..."), &dialog);
        connect(browse, &QPushButton::clicked, &dialog, [&] {
            const QString f = QFileDialog::getExistingDirectory(&dialog, tr("ROS packages (a workspace's src folder)"), folder->text());
            if (!f.isEmpty()) folder->setText(f);
        });
        folderRow->addWidget(folder, 1);
        folderRow->addWidget(browse);
        form->addRow(tr("ROS packages:"), folderRow);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
        connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        layout->addWidget(buttons);
        if (dialog.exec() != QDialog::Accepted) return false;
        for (const auto& [name, edit] : edits) options.args[name] = edit->text().toStdString();
        packages = folder->text();
        settings.setValue(QStringLiteral("ros/packages"), packages);
        return true;
    };
    if (!arguments.empty() && !ask(tr("The description's arguments (xacro):"))) return;
    std::optional<ctrl3d::geom::UrdfRobot> robot;
    for (int attempt = 0; attempt < 4; ++attempt) {
        options.packageFolders.clear();
        if (!packages.isEmpty()) options.packageFolders.push_back(packages.toStdString());
        std::string error;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        robot = ctrl3d::geom::readUrdf(path.toStdString(), options, &error);
        QApplication::restoreOverrideCursor();
        if (robot) break;
        if (!ask(tr("<b>It could not be read:</b> %1").arg(QString::fromStdString(error).toHtmlEscaped()))) return;
    }
    if (!robot) return;
    // Kept beside the assembly, so that it opens on another computer too.
    QString base = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/robot-meshes");
    if (!m_filePath.isEmpty()) base = QFileInfo(m_filePath).dir().filePath(QStringLiteral("robots"));
    const QString keep = base + QStringLiteral("/urdf_") + QString::fromStdString(robot->model.id);
    std::string error;
    if (!ctrl3d::geom::writeRobotMeshes(*robot, keep.toStdString(), &error) || !ctrl3d::io::saveRobot(robot->model, keep.toStdString(), &error)) {
        QMessageBox::warning(this, tr("Import URDF"), QString::fromStdString(error));
        return;
    }
    int n = 1;
    while (m_document.properties().count(std::string(ctrl3d::io::kRobotProperty) + "R" + std::to_string(n))) ++n;
    const std::string name = "R" + std::to_string(n);
    const auto made = ctrl3d::io::placeRobot(m_document, keep.toStdString(), base.toStdString(), name, {0, 0, 0}, 0.0, &error);
    if (!made) {
        QMessageBox::warning(this, tr("Import URDF"), QString::fromStdString(error));
        return;
    }
    auto components = m_document.components();
    components.insert(components.end(), made->components.begin(), made->components.end());
    auto properties = m_document.properties();
    properties[made->property] = made->propertyValue;
    execute(std::make_unique<ctrl3d::core::SetRouteCommand>(std::move(components), m_document.mates(), properties, "Import URDF"));
    auto joints = m_document.joints();
    joints.insert(joints.end(), made->joints.begin(), made->joints.end());
    execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Robot joints"));
    if (!robot->warnings.empty()) {
        QStringList lines;
        for (const auto& w : robot->warnings) lines << QString::fromStdString(w).toHtmlEscaped();
        QMessageBox::information(this, tr("Import URDF"),
                                 tr("%1 is in the assembly as %2. Notes:").arg(QString::fromStdString(robot->model.name), QString::fromStdString(name)) +
                                     QStringLiteral("<ul><li>") + lines.join(QStringLiteral("</li><li>")) + QStringLiteral("</li></ul>"));
    }
    statusBar()->showMessage(tr("%1 imported: %2 bodies, %3 joints.")
                                 .arg(QString::fromStdString(robot->model.name))
                                 .arg(robot->model.links.size())
                                 .arg(robot->model.joints.size()),
                             8000);
    if (!robot->model.joints.empty()) robotJog(QString::fromStdString(name));
}

void MainWindow::exportRos() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || m_document.components().empty()) {
        QMessageBox::information(this, tr("Export to ROS"), tr("An assembly with its joints is written as a ROS 2 package: open one first."));
        return;
    }
    QSettings settings;
    QString suggested = QString::fromStdString(ctrl3d::geom::rosName(m_document.name().empty() ? "ctrl3d_assembly" : m_document.name()));
    suggested = suggested.toLower() + QStringLiteral("_description");
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Export to ROS"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* note = new QLabel(tr("A ROS 2 description package: the URDF (a link per component, a joint per joint, couplings as mimic joints, "
                               "robots keeping their joints' names), the meshes in metres, package.xml, CMakeLists.txt, and launch files "
                               "for RViz and for the live link (rosbridge)."),
                            &dialog);
    note->setWordWrap(true);
    layout->addWidget(note);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* package = new QLineEdit(suggested, &dialog);
    form->addRow(tr("Package:"), package);
    auto* row = new QHBoxLayout;
    auto* folder = new QLineEdit(settings.value(QStringLiteral("ros/exportFolder"), QDir::homePath()).toString(), &dialog);
    auto* browse = new QPushButton(tr("Browse..."), &dialog);
    connect(browse, &QPushButton::clicked, &dialog, [&] {
        const QString f = QFileDialog::getExistingDirectory(&dialog, tr("Where the package goes (a workspace's src folder)"), folder->text());
        if (!f.isEmpty()) folder->setText(f);
    });
    row->addWidget(folder, 1);
    row->addWidget(browse);
    form->addRow(tr("In folder:"), row);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    if (dialog.exec() != QDialog::Accepted) return;
    const QString name = QString::fromStdString(ctrl3d::geom::rosName(package->text().toStdString()));
    settings.setValue(QStringLiteral("ros/exportFolder"), folder->text());
    const QString target = QDir(folder->text()).filePath(name);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
    ctrl3d::geom::RosExportOptions options;
    options.name = name.toStdString();
    const auto names = ctrl3d::io::rosNamesOf(m_document);
    options.linkNames = names.links;
    options.jointNames = names.joints;
    std::string error;
    const auto exported = ctrl3d::geom::writeRosPackage(m_document, built, target.toStdString(), options, &error);
    QApplication::restoreOverrideCursor();
    if (!exported) {
        QMessageBox::warning(this, tr("Export to ROS"), QString::fromStdString(error));
        return;
    }
    QString text = tr("<b>%1</b> written: %2 links, %3 moving joints.").arg(name).arg(exported->links).arg(exported->joints);
    text += tr("<p>In a ROS 2 workspace:</p><pre>colcon build --packages-select %1\nsource install/setup.bash\nros2 launch %1 display.launch.py</pre>").arg(name);
    if (!exported->warnings.empty()) {
        QStringList lines;
        for (const auto& w : exported->warnings) lines << QString::fromStdString(w).toHtmlEscaped();
        text += QStringLiteral("<ul><li>") + lines.join(QStringLiteral("</li><li>")) + QStringLiteral("</li></ul>");
    }
    QMessageBox box(QMessageBox::Information, tr("Export to ROS"), text, QMessageBox::Ok, this);
    auto* open = box.addButton(tr("Open Folder"), QMessageBox::ActionRole);
    box.exec();
    if (box.clickedButton() == open) QDesktopServices::openUrl(QUrl::fromLocalFile(target));
}

void MainWindow::rosLink() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("ROS"), tr("The live link moves an assembly's joints: open one first."));
        return;
    }
    if (m_rosWindow) {
        m_rosWindow->show();
        m_rosWindow->raise();
        m_rosWindow->activateWindow();
        return;
    }
    QSettings settings;
    auto* dialog = new QDialog(this);
    m_rosWindow = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("ROS"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    auto* intro = new QLabel(tr("Through rosbridge (ROS 1 or ROS 2): <code>ros2 launch rosbridge_server rosbridge_websocket_launch.xml</code>. "
                                "Joints go by their ROS names: a robot's own (joint_a1, shoulder_pan_joint...), the others as Export to ROS names them."),
                             dialog);
    intro->setWordWrap(true);
    intro->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(intro);
    auto* top = new QHBoxLayout;
    auto* url = new QLineEdit(settings.value(QStringLiteral("ros/url"), QStringLiteral("ws://localhost:9090")).toString(), dialog);
    auto* connectButton = new QPushButton(tr("Connect"), dialog);
    top->addWidget(new QLabel(tr("rosbridge:"), dialog));
    top->addWidget(url, 1);
    top->addWidget(connectButton);
    layout->addLayout(top);
    auto* state = new QLabel(tr("Not connected"), dialog);
    layout->addWidget(state);

    auto* follow = new QGroupBox(tr("Follow ROS: the assembly moves as the robot does"), dialog);
    follow->setCheckable(true);
    follow->setChecked(settings.value(QStringLiteral("ros/follow"), true).toBool());
    auto* followForm = new QFormLayout(follow);
    auto* followTopic = new QLineEdit(settings.value(QStringLiteral("ros/followTopic"), QStringLiteral("/joint_states")).toString(), follow);
    followForm->addRow(tr("Topic (JointState):"), followTopic);
    layout->addWidget(follow);

    auto* publish = new QGroupBox(tr("Publish: ROS sees the assembly's joints"), dialog);
    publish->setCheckable(true);
    publish->setChecked(settings.value(QStringLiteral("ros/publish"), false).toBool());
    auto* publishForm = new QFormLayout(publish);
    auto* publishTopic = new QLineEdit(settings.value(QStringLiteral("ros/publishTopic"), QStringLiteral("/ctrl3d/joint_states")).toString(), publish);
    publishForm->addRow(tr("Topic (JointState):"), publishTopic);
    layout->addWidget(publish);

    auto* send = new QGroupBox(tr("Send the motion to a controller"), dialog);
    auto* sendForm = new QFormLayout(send);
    auto* way = new QComboBox(send);
    way->addItem(tr("Topic (JointTrajectory)"), QStringLiteral("topic"));
    way->addItem(tr("Action (FollowJointTrajectory)"), QStringLiteral("action"));
    way->setCurrentIndex(settings.value(QStringLiteral("ros/sendWay"), 0).toInt());
    sendForm->addRow(tr("By:"), way);
    auto* controller = new QLineEdit(settings.value(QStringLiteral("ros/controller"), QStringLiteral("/joint_trajectory_controller")).toString(), send);
    sendForm->addRow(tr("Controller:"), controller);
    auto* robot = new QComboBox(send);
    robot->addItem(tr("All joints"), QString());
    for (const auto& r : ctrl3d::io::robotsOf(m_document)) robot->addItem(QString::fromStdString(r.name), QString::fromStdString(r.name));
    sendForm->addRow(tr("Joints of:"), robot);
    auto* sendButtons = new QHBoxLayout;
    auto* sendNow = new QPushButton(tr("Send Where It Stands"), send);
    sendNow->setToolTip(tr("One point: the joints where they are now, reached in the time given"));
    auto* sendStudy = new QPushButton(tr("Send Motion Study"), send);
    sendStudy->setToolTip(tr("The motion study (its drive's move, or through the assembly's poses) as a joint trajectory"));
    auto* seconds = new QLineEdit(QStringLiteral("2"), send);
    seconds->setMaximumWidth(50);
    sendButtons->addWidget(sendNow);
    sendButtons->addWidget(new QLabel(tr("in"), send));
    sendButtons->addWidget(seconds);
    sendButtons->addWidget(new QLabel(QStringLiteral("s"), send));
    sendButtons->addStretch();
    sendButtons->addWidget(sendStudy);
    sendForm->addRow(sendButtons);
    layout->addWidget(send);

    auto* log = new QPlainTextEdit(dialog);
    log->setReadOnly(true);
    log->setMaximumBlockCount(300);
    log->setMinimumHeight(90);
    layout->addWidget(log, 1);
    auto* bottom = new QHBoxLayout;
    auto* keep = new QPushButton(tr("Keep Where It Stands"), dialog);
    keep->setToolTip(tr("Keeps the joints where ROS moved them, as a step that can be undone"));
    auto* close = new QPushButton(tr("Close"), dialog);
    bottom->addWidget(keep);
    bottom->addStretch();
    bottom->addWidget(close);
    layout->addLayout(bottom);
    dialog->resize(560, 620);

    auto* bridge = new RosBridge(dialog);
    struct Link {
        ctrl3d::geom::RosNaming naming;
        std::map<std::string, ctrl3d::core::JointId> byName;
        QString followed, advertised;
        QTimer publisher;
        qint64 lastFollow = 0;
        int received = 0;
    };
    auto link = std::make_shared<Link>();
    const auto note = [log](const QString& text) { log->appendPlainText(QTime::currentTime().toString(QStringLiteral("HH:mm:ss  ")) + text); };
    const auto refreshNames = [this, link] {
        ctrl3d::geom::RosExportOptions options;
        const auto names = ctrl3d::io::rosNamesOf(m_document);
        options.linkNames = names.links;
        options.jointNames = names.joints;
        link->naming = ctrl3d::geom::rosNaming(m_document, options);
        link->byName.clear();
        for (const auto& [id, name] : link->naming.joints) link->byName[name] = id;
    };
    const auto shownJoints = [this] { return m_jointPreview.empty() ? m_document.joints() : m_jointPreview; };
    const auto applyTopics = [=] {
        if (!bridge->isOpen()) return;
        const QString wantFollow = follow->isChecked() ? followTopic->text().trimmed() : QString();
        if (wantFollow != link->followed) {
            if (!link->followed.isEmpty()) bridge->unsubscribe(link->followed);
            if (!wantFollow.isEmpty()) {
                bridge->subscribe(wantFollow, QStringLiteral("sensor_msgs/msg/JointState"), 33);
                note(tr("Following %1").arg(wantFollow));
            }
            link->followed = wantFollow;
        }
        const QString wantPublish = publish->isChecked() ? publishTopic->text().trimmed() : QString();
        if (wantPublish != link->advertised) {
            if (!link->advertised.isEmpty()) bridge->unadvertise(link->advertised);
            if (!wantPublish.isEmpty()) {
                bridge->advertise(wantPublish, QStringLiteral("sensor_msgs/msg/JointState"));
                note(tr("Publishing on %1").arg(wantPublish));
            }
            link->advertised = wantPublish;
        }
        if (wantPublish.isEmpty()) link->publisher.stop();
        else if (!link->publisher.isActive()) link->publisher.start(50);
    };
    connect(connectButton, &QPushButton::clicked, dialog, [=] {
        if (bridge->isOpen()) {
            bridge->close();
            link->followed.clear();
            link->advertised.clear();
            link->publisher.stop();
            state->setText(tr("Not connected"));
            connectButton->setText(tr("Connect"));
            return;
        }
        const QUrl u(url->text().trimmed());
        if (!u.isValid() || (u.scheme() != QStringLiteral("ws"))) {
            state->setText(tr("<b>The address is ws://host:port</b> (rosbridge's own is ws://localhost:9090)"));
            return;
        }
        QSettings().setValue(QStringLiteral("ros/url"), url->text().trimmed());
        refreshNames();
        state->setText(tr("Connecting to %1...").arg(u.toString()));
        connectButton->setText(tr("Disconnect"));
        bridge->open(u);
    });
    connect(bridge, &RosBridge::opened, dialog, [=] {
        state->setText(tr("<b>Connected</b> to %1").arg(url->text()));
        note(tr("Connected"));
        link->followed.clear();
        link->advertised.clear();
        applyTopics();
    });
    connect(bridge, &RosBridge::closed, dialog, [=](const QString& reason) {
        state->setText(tr("Not connected: %1").arg(reason));
        connectButton->setText(tr("Connect"));
        link->publisher.stop();
        note(reason);
    });
    connect(follow, &QGroupBox::toggled, dialog, [=](bool) { applyTopics(); });
    connect(publish, &QGroupBox::toggled, dialog, [=](bool) { applyTopics(); });
    connect(followTopic, &QLineEdit::editingFinished, dialog, applyTopics);
    connect(publishTopic, &QLineEdit::editingFinished, dialog, applyTopics);
    // ROS to ctrl3CAD: each JointState's positions on the joints of those names (a driven joint's
    // driver set so that it gets there).
    connect(bridge, &RosBridge::message, dialog, [=, this](const QString& topic, const QJsonObject& msg) {
        if (topic != link->followed) return;
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (now - link->lastFollow < 25) return;
        link->lastFollow = now;
        const QJsonArray names = msg.value(QStringLiteral("name")).toArray();
        const QJsonArray positions = msg.value(QStringLiteral("position")).toArray();
        auto joints = shownJoints();
        int matched = 0;
        for (int i = 0; i < names.size() && i < positions.size(); ++i) {
            const auto it = link->byName.find(names[i].toString().toStdString());
            if (it == link->byName.end()) continue;
            const ctrl3d::core::Joint* j = nullptr;
            for (const auto& each : joints) {
                if (each.id == it->second) j = &each;
            }
            if (!j) continue;
            ctrl3d::core::driveJoint(joints, it->second, positions[i].toDouble() / toRos(*j));
            ++matched;
        }
        if (matched > 0) previewJoints(joints);
        if (link->received++ == 0) {
            note(matched > 0 ? tr("%1: %2 of its %3 joints are in the assembly").arg(topic).arg(matched).arg(names.size())
                             : tr("%1: none of its joints (%2...) is in the assembly").arg(topic, names.isEmpty() ? QString() : names[0].toString()));
        }
    });
    connect(bridge, &RosBridge::received, dialog, [=](const QJsonObject& op) {
        const QString kind = op.value(QStringLiteral("op")).toString();
        if (kind == QStringLiteral("status")) note(op.value(QStringLiteral("msg")).toString());
        else if (kind == QStringLiteral("action_result")) {
            const QJsonObject values = op.value(QStringLiteral("values")).toObject();
            const int code = values.value(QStringLiteral("error_code")).toInt();
            note(op.value(QStringLiteral("result")).toBool() && code == 0 ? tr("The controller finished the trajectory")
                                                                           : tr("The controller stopped: error %1 %2").arg(code).arg(values.value(QStringLiteral("error_string")).toString()));
        }
    });
    // ctrl3CAD to ROS: the joints where they are shown, 20 times a second.
    connect(&link->publisher, &QTimer::timeout, dialog, [=] {
        if (!bridge->isOpen() || link->advertised.isEmpty()) return;
        const auto joints = shownJoints();
        QJsonArray names, positions;
        for (const auto& j : joints) {
            const auto it = link->naming.joints.find(j.id);
            if (it == link->naming.joints.end()) continue;
            names.append(QString::fromStdString(it->second));
            positions.append(j.value * toRos(j));
        }
        const qint64 ms = QDateTime::currentMSecsSinceEpoch();
        const QJsonObject stamp{{QStringLiteral("sec"), qint64(ms / 1000)}, {QStringLiteral("nanosec"), qint64((ms % 1000) * 1000000)}};
        bridge->publish(link->advertised, {{QStringLiteral("header"), QJsonObject{{QStringLiteral("stamp"), stamp}, {QStringLiteral("frame_id"), QString()}}},
                                           {QStringLiteral("name"), names},
                                           {QStringLiteral("position"), positions},
                                           {QStringLiteral("velocity"), QJsonArray()},
                                           {QStringLiteral("effort"), QJsonArray()}});
    });
    // The joints a trajectory carries: the free ones (a coupled joint follows its driver), of the
    // robot chosen or all.
    const auto trajectoryJoints = [=, this] {
        std::vector<ctrl3d::core::JointId> ids;
        const QString which = robot->currentData().toString();
        std::set<ctrl3d::core::JointId> of;
        if (!which.isEmpty()) {
            for (const auto& r : ctrl3d::io::robotsOf(m_document)) {
                if (QString::fromStdString(r.name) == which) of.insert(r.joints.begin(), r.joints.end());
            }
        }
        for (const auto& j : m_document.joints()) {
            if (j.driver != 0) continue;
            if (!of.empty() && !of.count(j.id)) continue;
            ids.push_back(j.id);
        }
        return ids;
    };
    const auto sendTrajectory = [=, this](const std::vector<std::pair<double, std::vector<ctrl3d::core::Joint>>>& points) {
        if (!bridge->isOpen()) {
            note(tr("Connect first"));
            return;
        }
        refreshNames();
        const auto ids = trajectoryJoints();
        if (ids.empty() || points.empty()) {
            note(tr("No joints to send"));
            return;
        }
        QJsonArray names;
        for (auto id : ids) names.append(QString::fromStdString(link->naming.joints[id]));
        QJsonArray list;
        for (const auto& [t, joints] : points) {
            QJsonArray positions;
            for (auto id : ids) {
                double v = 0.0;
                for (const auto& j : joints) {
                    if (j.id == id) v = j.value * toRos(j);
                }
                positions.append(v);
            }
            const auto ns = static_cast<qint64>(std::llround(t * 1e9));
            list.append(QJsonObject{{QStringLiteral("positions"), positions},
                                    {QStringLiteral("time_from_start"), QJsonObject{{QStringLiteral("sec"), ns / 1000000000}, {QStringLiteral("nanosec"), ns % 1000000000}}}});
        }
        const QJsonObject trajectory{{QStringLiteral("joint_names"), names}, {QStringLiteral("points"), list}};
        QString base = controller->text().trimmed();
        while (base.endsWith(QLatin1Char('/'))) base.chop(1);
        QSettings s;
        s.setValue(QStringLiteral("ros/controller"), base);
        s.setValue(QStringLiteral("ros/sendWay"), way->currentIndex());
        if (way->currentData().toString() == QStringLiteral("action")) {
            bridge->send({{QStringLiteral("op"), QStringLiteral("send_action_goal")},
                          {QStringLiteral("id"), QStringLiteral("ctrl3d_%1").arg(QDateTime::currentMSecsSinceEpoch())},
                          {QStringLiteral("action"), base + QStringLiteral("/follow_joint_trajectory")},
                          {QStringLiteral("action_type"), QStringLiteral("control_msgs/action/FollowJointTrajectory")},
                          {QStringLiteral("args"), QJsonObject{{QStringLiteral("trajectory"), trajectory}}},
                          {QStringLiteral("feedback"), false}});
            note(tr("Sent %1 points to %2/follow_joint_trajectory").arg(list.size()).arg(base));
        } else {
            const QString topic = base + QStringLiteral("/joint_trajectory");
            bridge->advertise(topic, QStringLiteral("trajectory_msgs/msg/JointTrajectory"));
            bridge->publish(topic, trajectory);
            note(tr("Sent %1 points on %2").arg(list.size()).arg(topic));
        }
    };
    connect(sendNow, &QPushButton::clicked, dialog, [=] {
        bool ok = false;
        const double t = std::max(0.1, seconds->text().toDouble(&ok));
        sendTrajectory({{ok ? t : 2.0, shownJoints()}});
    });
    connect(sendStudy, &QPushButton::clicked, dialog, [=, this] {
        namespace st = ctrl3d::core::study;
        std::optional<st::Study> study;
        for (const auto& [key, value] : m_document.properties()) {
            if (key.rfind(st::kStudyProperty, 0) == 0) {
                study = st::studyFromText(value);
                if (study) break;
            }
        }
        st::Timeline line;
        const auto drives = ctrl3d::io::motionModelsOf(m_document);
        const ctrl3d::core::motion::Model* drive = nullptr;
        if (study) {
            for (const auto& d : drives) {
                if (d.name == study->drive) drive = &d;
            }
        }
        if (study && drive) line = st::timeline(*study, *drive);
        else line = st::posesTimeline(m_document.joints(), m_document.poses(), 10.0, &m_document.components());
        if (line.frames.empty()) {
            note(tr("No motion: make a motion study or keep poses first"));
            return;
        }
        // Ten points a second are enough for the controller to interpolate.
        std::vector<std::pair<double, std::vector<ctrl3d::core::Joint>>> points;
        double next = 0.0;
        for (std::size_t k = 0; k < line.frames.size(); ++k) {
            const auto& f = line.frames[k];
            if (f.t + 1e-9 < next && k + 1 != line.frames.size()) continue;
            points.emplace_back(std::max(f.t, 0.05), st::jointsAt(m_document.joints(), f));
            next = f.t + 0.1;
        }
        sendTrajectory(points);
    });
    connect(keep, &QPushButton::clicked, dialog, [this] {
        if (!m_jointPreview.empty()) execute(std::make_unique<ctrl3d::core::SetJointsCommand>(m_jointPreview, "Joints from ROS"));
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, dialog, [=] {
        QSettings s;
        s.setValue(QStringLiteral("ros/follow"), follow->isChecked());
        s.setValue(QStringLiteral("ros/followTopic"), followTopic->text());
        s.setValue(QStringLiteral("ros/publish"), publish->isChecked());
        s.setValue(QStringLiteral("ros/publishTopic"), publishTopic->text());
        bridge->close();
    });
    dialog->show();
}
