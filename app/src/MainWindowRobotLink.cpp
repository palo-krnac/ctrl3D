// The live link with a real robot's controller: KUKA RSI, ABB EGM, FANUC Stream Motion, Universal
// Robots. The assembly follows the robot; a robot program is run on it, slowed down, each cycle the
// next point of the program's own run sent (and each axis's step limited).

#include "MainWindow.h"

#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHostAddress>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTcpSocket>
#include <QTime>
#include <QUdpSocket>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>

#include "ctrl3d/core/RobotDrivers.h"
#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/io/RobotFiles.h"

namespace rb = ctrl3d::core::robot;

void MainWindow::robotLink() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || ctrl3d::io::robotsOf(m_document).empty()) {
        QMessageBox::information(this, tr("Controller Link"), tr("Place a robot from the Library (Robots) first."));
        return;
    }
    if (m_robotLinkWindow) {
        m_robotLinkWindow->show();
        m_robotLinkWindow->raise();
        m_robotLinkWindow->activateWindow();
        return;
    }
    QSettings settings;
    auto* dialog = new QDialog(this);
    m_robotLinkWindow = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Controller Link"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    auto* warning = new QLabel(tr("<b>A real robot moves.</b> Try a new link in T1 / reduced speed with a hand on the stop. These links were "
                                  "tried against simulated controllers, not yet against every real one."),
                               dialog);
    warning->setWordWrap(true);
    layout->addWidget(warning);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* protocol = new QComboBox(dialog);
    protocol->addItem(tr("KUKA RSI (UDP, the robot calls us)"), QStringLiteral("rsi"));
    protocol->addItem(tr("ABB EGM (UDP, the robot calls us)"), QStringLiteral("egm"));
    protocol->addItem(tr("FANUC Stream Motion (UDP)"), QStringLiteral("stream"));
    protocol->addItem(tr("Universal Robots (URScript, TCP)"), QStringLiteral("ur"));
    protocol->setCurrentIndex(std::max(0, protocol->findData(settings.value(QStringLiteral("robotLink/protocol")).toString())));
    form->addRow(tr("Interface:"), protocol);
    auto* robot = new QComboBox(dialog);
    for (const auto& r : ctrl3d::io::robotsOf(m_document)) robot->addItem(QString::fromStdString(r.name));
    form->addRow(tr("Robot:"), robot);
    auto* address = new QLineEdit(settings.value(QStringLiteral("robotLink/address"), QStringLiteral("192.168.1.10")).toString(), dialog);
    form->addRow(tr("Robot's address:"), address);
    auto* port = new QSpinBox(dialog);
    port->setRange(1, 65535);
    form->addRow(tr("Port:"), port);
    auto* program = new QComboBox(dialog);
    form->addRow(tr("Program:"), program);
    auto* speed = new QSpinBox(dialog);
    speed->setRange(1, 100);
    speed->setValue(settings.value(QStringLiteral("robotLink/speed"), 10).toInt());
    speed->setSuffix(QStringLiteral(" %"));
    speed->setToolTip(tr("The program run at this share of its speed"));
    form->addRow(tr("Speed:"), speed);
    const auto fillPrograms = [=, this] {
        program->clear();
        for (const auto& p : ctrl3d::io::programsOf(m_document)) {
            if (QString::fromStdString(p.robot) == robot->currentText()) program->addItem(QString::fromStdString(p.name));
        }
    };
    fillPrograms();
    connect(robot, &QComboBox::currentIndexChanged, dialog, fillPrograms);
    const auto defaultPort = [=] {
        const QString p = protocol->currentData().toString();
        port->setValue(p == QLatin1String("rsi") ? 49152 : p == QLatin1String("egm") ? 6510 : p == QLatin1String("stream") ? 60015 : 30002);
        address->setEnabled(p == QLatin1String("stream") || p == QLatin1String("ur"));
    };
    defaultPort();
    connect(protocol, &QComboBox::currentIndexChanged, dialog, defaultPort);
    auto* state = new QLabel(tr("Not connected"), dialog);
    layout->addWidget(state);
    auto* buttons = new QHBoxLayout;
    auto* connectButton = new QPushButton(tr("Connect"), dialog);
    connectButton->setToolTip(tr("Listen for the robot (RSI, EGM) or call it (Stream Motion, Universal Robots); the assembly follows it"));
    auto* runButton = new QPushButton(tr("Run Program"), dialog);
    auto* stopButton = new QPushButton(tr("Stop"), dialog);
    buttons->addWidget(connectButton);
    buttons->addWidget(runButton);
    buttons->addWidget(stopButton);
    buttons->addStretch();
    layout->addLayout(buttons);
    auto* log = new QPlainTextEdit(dialog);
    log->setReadOnly(true);
    log->setMaximumBlockCount(300);
    layout->addWidget(log, 1);
    dialog->resize(520, 520);

    struct Link {
        QUdpSocket udp;
        QTcpSocket script, realtime;
        QHostAddress peer;
        quint16 peerPort = 0;
        std::optional<rb::RobotModel> model;
        ctrl3d::io::PlacedRobot placed;
        rb::ProgramRun run;
        bool running = false;
        double t = 0.0;              // where in the program's run
        std::vector<double> actual;  // where the robot is
        qint64 lastShown = 0;
        std::uint32_t sequence = 0;
        bool started = false;
        QByteArray buffer;  // the real-time port's bytes not yet read
    };
    auto link = std::make_shared<Link>();
    const auto say = [=](const QString& line) { log->appendPlainText(QTime::currentTime().toString(QStringLiteral("HH:mm:ss.zzz  ")) + line); };
    // The assembly where the robot is (a few times a second at most).
    const auto show = [=, this](const std::vector<double>& axes) {
        link->actual = axes;
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (now - link->lastShown < 40 || !link->model) return;
        link->lastShown = now;
        auto joints = m_document.joints();
        const auto main = link->model->axes();
        for (std::size_t k = 0; k < main.size() && k < axes.size(); ++k) {
            const auto index = static_cast<std::size_t>(main[k]);
            if (index < link->placed.joints.size()) ctrl3d::core::driveJoint(joints, link->placed.joints[index], axes[k]);
        }
        previewJoints(joints);
        QStringList v;
        for (const double a : axes) v << QString::number(a, 'f', 2);
        state->setText(tr("Connected: %1").arg(v.join(QStringLiteral("  "))) + (link->running ? tr("  - running %1 s").arg(link->t, 0, 'f', 2) : QString()));
    };
    // The program's next point: 'cycle' s of the robot's time at the speed set.
    const auto next = [=](double cycle) {
        link->t = std::min(link->run.duration, link->t + cycle * speed->value() / 100.0);
        auto q = link->run.axesAt(link->t);
        q.resize(link->model ? link->model->axes().size() : q.size());
        if (link->t >= link->run.duration - 1e-9 && link->running) {
            link->running = false;
            say(tr("Program at its end."));
        }
        return q;
    };
    // Each axis's step in a cycle: no more than its top speed at the speed set.
    const auto limited = [=](const std::vector<double>& target, double cycle) {
        std::vector<double> out = target;
        if (!link->model || link->actual.size() < target.size()) return out;
        const auto main = link->model->axes();
        for (std::size_t k = 0; k < out.size() && k < main.size(); ++k) {
            const double top = link->model->joints[static_cast<std::size_t>(main[k])].speed;
            const double step = (top > 0 ? top : 90.0) * cycle * speed->value() / 100.0;
            out[k] = std::clamp(out[k], link->actual[k] - step, link->actual[k] + step);
        }
        return out;
    };

    connect(&link->udp, &QUdpSocket::readyRead, dialog, [=] {
        while (link->udp.hasPendingDatagrams()) {
            QByteArray data(static_cast<int>(link->udp.pendingDatagramSize()), Qt::Uninitialized);
            QHostAddress from;
            quint16 fromPort = 0;
            link->udp.readDatagram(data.data(), data.size(), &from, &fromPort);
            const std::string bytes(data.constData(), static_cast<std::size_t>(data.size()));
            const QString p = protocol->currentData().toString();
            if (p == QLatin1String("rsi")) {
                const auto s = rb::rsiParse(bytes);
                if (!s || s->axes.size() < 6) continue;
                show(s->axes);
                std::vector<double> c(6, 0.0);
                if (link->running) c = rb::rsiCorrection(s->axes, limited(next(0.004), 0.004), 1e9);
                const std::string reply = rb::rsiReply(s->ipoc, c);
                link->udp.writeDatagram(reply.data(), static_cast<qint64>(reply.size()), from, fromPort);
            } else if (p == QLatin1String("egm")) {
                const auto r = rb::egmParseRobot(bytes);
                if (!r || r->joints.empty()) continue;
                show(r->joints);
                const std::vector<double> target = link->running ? limited(next(0.004), 0.004) : r->joints;
                const std::string reply = rb::egmSensor(++link->sequence, r->tm, target);
                link->udp.writeDatagram(reply.data(), static_cast<qint64>(reply.size()), from, fromPort);
            } else if (p == QLatin1String("stream")) {
                const auto s = rb::streamParseStatus(bytes);
                if (!s) continue;
                std::vector<double> j(s->joints.begin(), s->joints.begin() + 6);
                show(j);
                if (link->running && (s->status & 1)) {
                    const auto target = limited(next(0.008), 0.008);
                    const std::string cmd = rb::streamCommand(s->sequence, target, !link->running);
                    link->udp.writeDatagram(cmd.data(), static_cast<qint64>(cmd.size()), link->peer, link->peerPort);
                }
            }
        }
    });
    connect(&link->realtime, &QTcpSocket::readyRead, dialog, [=] {
        // Packets are sent at 125 Hz or more: the newest whole one.
        QByteArray& buffer = link->buffer;
        buffer += link->realtime.readAll();
        while (buffer.size() >= 4) {
            const quint32 size = (static_cast<quint8>(buffer[0]) << 24) | (static_cast<quint8>(buffer[1]) << 16) | (static_cast<quint8>(buffer[2]) << 8) | static_cast<quint8>(buffer[3]);
            if (size < 4 || size > 1 << 16) {
                buffer.clear();
                break;
            }
            if (static_cast<quint32>(buffer.size()) < size) break;
            const std::string packet(buffer.constData(), size);
            buffer.remove(0, static_cast<int>(size));
            if (const auto q = rb::urRealtimeJoints(packet)) show(*q);
        }
    });

    connect(connectButton, &QPushButton::clicked, dialog, [=, this] {
        QSettings s;
        s.setValue(QStringLiteral("robotLink/protocol"), protocol->currentData());
        s.setValue(QStringLiteral("robotLink/address"), address->text());
        s.setValue(QStringLiteral("robotLink/speed"), speed->value());
        link->placed = {};
        for (const auto& r : ctrl3d::io::robotsOf(m_document)) {
            if (QString::fromStdString(r.name) == robot->currentText()) link->placed = r;
        }
        std::string error;
        link->model = ctrl3d::io::loadRobot(link->placed.folder, &error);
        if (!link->model) {
            say(QString::fromStdString(error));
            return;
        }
        link->udp.close();
        link->realtime.abort();
        const QString p = protocol->currentData().toString();
        if (p == QLatin1String("rsi") || p == QLatin1String("egm")) {
            if (!link->udp.bind(QHostAddress::AnyIPv4, static_cast<quint16>(port->value()))) {
                say(tr("Cannot listen on port %1: %2").arg(port->value()).arg(link->udp.errorString()));
                return;
            }
            say(tr("Listening on UDP port %1 - start the robot's RSI / EGM program now.").arg(port->value()));
        } else if (p == QLatin1String("stream")) {
            link->peer = QHostAddress(address->text());
            link->peerPort = static_cast<quint16>(port->value());
            link->udp.bind(QHostAddress::AnyIPv4, 0);
            const std::string start = rb::streamStart();
            link->udp.writeDatagram(start.data(), static_cast<qint64>(start.size()), link->peer, link->peerPort);
            say(tr("Stream Motion started with %1:%2 - its status packets show the robot.").arg(address->text()).arg(port->value()));
        } else {
            link->realtime.connectToHost(address->text(), 30003);
            say(tr("Reading the robot's joints from %1:30003.").arg(address->text()));
        }
        state->setText(tr("Waiting for the robot..."));
    });
    connect(runButton, &QPushButton::clicked, dialog, [=, this] {
        if (!link->model) {
            say(tr("Connect first."));
            return;
        }
        std::optional<rb::Program> chosen;
        for (const auto& p : ctrl3d::io::programsOf(m_document)) {
            if (QString::fromStdString(p.name) == program->currentText() && QString::fromStdString(p.robot) == robot->currentText()) chosen = p;
        }
        if (!chosen) {
            say(tr("No program to run."));
            return;
        }
        // The program's own run from where the robot is now.
        std::vector<double> start = link->actual;
        if (start.empty()) start = ctrl3d::io::programAxes(m_document, *chosen, link->placed, *link->model);
        link->run = rb::runProgram(*link->model, *chosen, ctrl3d::io::programsOf(m_document), start, 0.004);
        if (!link->run.ok) {
            say(tr("The program does not run through: %1").arg(link->run.problems.empty() ? QString() : QString::fromStdString(link->run.problems.front())));
            return;
        }
        link->t = 0.0;
        link->running = true;
        if (protocol->currentData().toString() == QLatin1String("ur")) {
            // The whole move as one script: points 8 ms of the robot's time apart at the speed set.
            std::vector<std::vector<double>> points;
            const double dt = 0.008;
            for (double t = 0.0; t <= link->run.duration + 1e-9; t += dt * speed->value() / 100.0) {
                auto q = link->run.axesAt(t);
                q.resize(link->model->axes().size());
                points.push_back(q);
            }
            const std::string script = rb::urServoScript(points, dt);
            link->script.abort();
            link->script.connectToHost(address->text(), static_cast<quint16>(port->value()));
            if (!link->script.waitForConnected(3000)) {
                say(tr("Cannot reach %1:%2: %3").arg(address->text()).arg(port->value()).arg(link->script.errorString()));
                link->running = false;
                return;
            }
            link->script.write(script.data(), static_cast<qint64>(script.size()));
            link->script.flush();
            say(tr("Script of %1 points sent (%2 s at %3 %).").arg(points.size()).arg(link->run.duration * 100.0 / speed->value(), 0, 'f', 1).arg(speed->value()));
            return;
        }
        say(tr("Running %1 at %2 % (%3 s).").arg(program->currentText()).arg(speed->value()).arg(link->run.duration * 100.0 / speed->value(), 0, 'f', 1));
    });
    connect(stopButton, &QPushButton::clicked, dialog, [=] {
        link->running = false;
        const QString p = protocol->currentData().toString();
        if (p == QLatin1String("stream") && !link->peer.isNull()) {
            const std::string stop = rb::streamStop();
            link->udp.writeDatagram(stop.data(), static_cast<qint64>(stop.size()), link->peer, link->peerPort);
        } else if (p == QLatin1String("ur") && link->script.state() == QAbstractSocket::ConnectedState) {
            const std::string stop = "stopj(2.0)\n";
            link->script.write(stop.data(), static_cast<qint64>(stop.size()));
        }
        say(tr("Stopped: the robot holds where it is."));
    });
    connect(dialog, &QDialog::finished, this, [this, link] {
        link->running = false;
        previewJoints(m_document.joints());
    });
    dialog->show();
}
