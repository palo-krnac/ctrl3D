// The virtual commissioning window: the machine served to the real PLC over Modbus TCP and OPC UA.
// The PLC reads its sensors (from the geometry, as the axes stand) and its drives' status and writes
// the drives' control words and set-points - at the signal bus's Modbus addresses, or as OPC UA
// nodes ns=2;s=ctrl3CAD.<name> (encrypted if it likes, with a login); the virtual drives move the
// joints in the view as the PLC program runs.

#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QLineEdit>
#include <QSettings>
#include <QStandardPaths>
#include <QDialog>
#include <QElapsedTimer>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QStatusBar>
#include <QSpinBox>
#include <QTableWidget>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <map>
#include <memory>

#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/Commissioning.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/SignalFiles.h"
#ifdef CTRL3D_HAS_OPCUA
#include "ctrl3d/net/OpcUa.h"
#endif

namespace bus = ctrl3d::core::bus;
namespace mb = ctrl3d::core::modbus;

void MainWindow::virtualCommissioning() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Virtual Commissioning"), tr("Virtual commissioning runs an assembly: open one first."));
        return;
    }
    const bus::Bus signalBus = ctrl3d::io::busOf(m_document);
    std::vector<std::string> drives;
    for (const auto& s : signalBus.list) {
        const std::string tail = "_ControlWord";
        if (s.name.size() > tail.size() && s.name.compare(s.name.size() - tail.size(), tail.size(), tail) == 0)
            drives.push_back(s.name.substr(0, s.name.size() - tail.size()));
    }
    if (signalBus.list.empty()) {
        QMessageBox::information(this, tr("Virtual Commissioning"),
                                 tr("The PLC finds the machine's signals on its signal bus: make it first (Motion > Signal Bus), with Modbus "
                                    "TCP addresses for a Modbus PLC."));
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Virtual Commissioning"));
    dialog->setModal(false);
    dialog->resize(720, 640);
    auto* layout = new QVBoxLayout(dialog);
    auto* serverBox = new QGroupBox(tr("Modbus TCP server (the PLC connects as client)"), dialog);
    auto* serverRow = new QHBoxLayout(serverBox);
    auto* port = new QSpinBox(serverBox);
    port->setRange(1, 65535);
    port->setValue(1502);
    auto* startStop = new QPushButton(tr("Start"), serverBox);
    auto* serverState = new QLabel(tr("Stopped"), serverBox);
    serverRow->addWidget(new QLabel(tr("Port:"), serverBox));
    serverRow->addWidget(port);
    serverRow->addWidget(startStop);
    serverRow->addWidget(serverState, 1);
    auto* ctrl32Button = new QPushButton(tr("ctrl32 PLC Project..."), serverBox);
    ctrl32Button->setToolTip(tr("A ctrl32 project that is this machine's PLC: every signal over Modbus TCP at this port, a starter "
                                "program powering the drives up and moving them, a web screen"));
    serverRow->addWidget(ctrl32Button);
    layout->addWidget(serverBox);
#ifdef CTRL3D_HAS_OPCUA
    QSettings settings;
    auto* uaBox = new QGroupBox(tr("OPC UA server"), dialog);
    uaBox->setCheckable(true);
    uaBox->setChecked(settings.value(QStringLiteral("commissioning/opcua"), true).toBool());
    auto* uaLayout = new QVBoxLayout(uaBox);
    auto* uaRow = new QHBoxLayout;
    auto* uaPort = new QSpinBox(uaBox);
    uaPort->setRange(1, 65535);
    uaPort->setValue(settings.value(QStringLiteral("commissioning/opcuaPort"), 4840).toInt());
    auto* uaApply = new QPushButton(tr("Restart"), uaBox);
    auto* uaState = new QLabel(uaBox);
    uaState->setWordWrap(true);
    uaRow->addWidget(new QLabel(tr("Port:"), uaBox));
    uaRow->addWidget(uaPort);
    uaRow->addWidget(uaApply);
    uaRow->addWidget(uaState, 1);
    uaLayout->addLayout(uaRow);
    auto* uaSecurity = new QHBoxLayout;
    auto* allowNone = new QCheckBox(tr("Endpoint without security (None)"), uaBox);
    allowNone->setChecked(settings.value(QStringLiteral("commissioning/opcuaNone"), true).toBool());
    allowNone->setToolTip(tr("Off: only Basic256Sha256, Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss, signed or signed and encrypted"));
    auto* trustAll = new QCheckBox(tr("Trust every client certificate"), uaBox);
    trustAll->setChecked(settings.value(QStringLiteral("commissioning/opcuaTrustAll"), true).toBool());
    auto* trustButton = new QPushButton(tr("Trusted Clients..."), uaBox);
    auto* exportButton = new QPushButton(tr("Export Server Certificate..."), uaBox);
    uaSecurity->addWidget(allowNone);
    uaSecurity->addWidget(trustAll);
    uaSecurity->addStretch();
    uaLayout->addLayout(uaSecurity);
    auto* uaCertificates = new QHBoxLayout;
    uaCertificates->addWidget(trustButton);
    uaCertificates->addWidget(exportButton);
    uaCertificates->addStretch();
    uaLayout->addLayout(uaCertificates);
    auto* uaLogin = new QHBoxLayout;
    auto* anonymous = new QCheckBox(tr("Anonymous login"), uaBox);
    anonymous->setChecked(settings.value(QStringLiteral("commissioning/opcuaAnonymous"), true).toBool());
    auto* user = new QLineEdit(settings.value(QStringLiteral("commissioning/opcuaUser")).toString(), uaBox);
    user->setPlaceholderText(tr("user name"));
    auto* password = new QLineEdit(uaBox);
    password->setEchoMode(QLineEdit::Password);
    password->setPlaceholderText(tr("password (not saved)"));
    uaLogin->addWidget(anonymous);
    uaLogin->addWidget(new QLabel(tr("User:"), uaBox));
    uaLogin->addWidget(user);
    uaLogin->addWidget(password);
    uaLayout->addLayout(uaLogin);
    layout->addWidget(uaBox);
#endif

    auto* driveBox = new QGroupBox(tr("Drives"), dialog);
    auto* driveForm = new QFormLayout(driveBox);
    std::vector<QComboBox*> driveJoints;
    for (const auto& d : drives) {
        auto* combo = new QComboBox(driveBox);
        combo->addItem(tr("(none)"), 0ull);
        for (const auto& j : m_document.joints()) combo->addItem(QString::fromStdString(j.name), static_cast<qulonglong>(j.id));
        if (combo->count() > 1) combo->setCurrentIndex(1);
        driveForm->addRow(tr("%1 moves:").arg(QString::fromStdString(d)), combo);
        driveJoints.push_back(combo);
    }
    const auto spin = [&](double low, double high, double value, const QString& suffix, int decimals) {
        auto* b = new QDoubleSpinBox(driveBox);
        b->setRange(low, high);
        b->setDecimals(decimals);
        b->setValue(value);
        b->setSuffix(suffix);
        return b;
    };
    auto* unit = spin(1e-6, 1000, 0.001, tr(" per increment"), 6);
    auto* maxSpeed = spin(0.001, 1e6, 200, tr(" /s"), 1);
    auto* accel = spin(0.001, 1e7, 1000, tr(" /s²"), 1);
    driveForm->addRow(tr("Position unit:"), unit);
    driveForm->addRow(tr("Top speed:"), maxSpeed);
    driveForm->addRow(tr("Acceleration:"), accel);
    if (drives.empty()) driveForm->addRow(new QLabel(tr("No drives on the bus: only the sensors are served."), driveBox));
    layout->addWidget(driveBox);

    auto* table = new QTableWidget(dialog);
    table->setColumnCount(5);
    table->setHorizontalHeaderLabels({tr("Signal"), tr("Direction"), tr("Modbus"), tr("OPC UA node"), tr("Value")});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->verticalHeader()->setVisible(false);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setRowCount(static_cast<int>(signalBus.list.size()));
    for (int r = 0; r < table->rowCount(); ++r) {
        const auto& s = signalBus.list[static_cast<std::size_t>(r)];
        table->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(s.name)));
        table->setItem(r, 1, new QTableWidgetItem(s.direction == "input" ? tr("to PLC") : tr("from PLC")));
        const auto a = s.address.find("modbus");
        table->setItem(r, 2, new QTableWidgetItem(a == s.address.end() ? QString() : QString::fromStdString(a->second)));
        table->setItem(r, 3, new QTableWidgetItem(QStringLiteral("ns=2;s=ctrl3CAD.") + QString::fromStdString(s.name)));
        table->setItem(r, 4, new QTableWidgetItem);
    }
    layout->addWidget(table, 1);
    auto* problems = new QLabel(dialog);
    problems->setWordWrap(true);
    layout->addWidget(problems);
    auto* bottom = new QHBoxLayout;
    auto* keep = new QPushButton(tr("Keep Where It Stands"), dialog);
    auto* close = new QPushButton(tr("Close"), dialog);
    bottom->addWidget(keep);
    bottom->addStretch();
    bottom->addWidget(close);
    layout->addLayout(bottom);

    connect(ctrl32Button, &QPushButton::clicked, dialog, [=, this] {
        const QString path = QFileDialog::getSaveFileName(dialog, tr("ctrl32 PLC Project"), QStringLiteral("machine_plc.yaml"),
                                                          tr("ctrl32 project (*.yaml)"));
        if (path.isEmpty()) return;
        ctrl3d::core::bus::Ctrl32Link link;
        link.name = QFileInfo(path).completeBaseName().toStdString();
        link.port = port->value();
        std::string error;
        if (!ctrl3d::io::writeBus(signalBus, path.toStdString(), "ctrl32-project", &error, link))
            QMessageBox::warning(dialog, tr("ctrl32 PLC Project"), QString::fromStdString(error));
        else
            statusBar()->showMessage(tr("ctrl32 project written: %1").arg(QFileInfo(path).fileName()), 6000);
    });

    struct Live {
        ctrl3d::geom::AssemblyResult built;
        std::unique_ptr<ctrl3d::geom::Commissioning> machine;
        QTcpServer server;
        std::map<QTcpSocket*, std::string> buffers;
#ifdef CTRL3D_HAS_OPCUA
        std::unique_ptr<ctrl3d::net::OpcUaServer> opcua;
#endif
        QTimer timer;
        QElapsedTimer clock;
        long requests = 0;
    };
    auto live = std::make_shared<Live>();
    live->built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
    const auto rebuild = [=, this] {
        std::vector<ctrl3d::geom::DriveLink> links;
        for (std::size_t i = 0; i < drives.size(); ++i) {
            const auto id = driveJoints[i]->currentData().toULongLong();
            const auto* j = m_document.findJoint(id);
            if (!j) continue;
            ctrl3d::geom::DriveLink l;
            l.prefix = drives[i];
            l.joint = id;
            l.setup.low = j->low;
            l.setup.high = j->high;
            l.setup.unitsPerIncrement = unit->value();
            l.setup.maxSpeed = maxSpeed->value();
            l.setup.accel = accel->value();
            l.setup.referenceSpeed = maxSpeed->value();
            links.push_back(l);
        }
        std::map<ctrl3d::core::ComponentId, std::string> materials;
        for (const auto& c : m_document.components()) materials[c.id] = ctrl3d::io::materialOf(m_document, c.id);
        // The tables the PLC already wrote stay.
        std::unique_ptr<ctrl3d::geom::Commissioning> next = std::make_unique<ctrl3d::geom::Commissioning>(
            live->built, m_document.components(), m_document.joints(), signalBus, ctrl3d::io::sensorsOf(m_document), materials, links);
        if (live->machine) {
            for (const auto& s : signalBus.list) {
                if (s.direction != "input") next->setValue(s.name, live->machine->value(s.name));
            }
        }
        live->machine = std::move(next);
#ifdef CTRL3D_HAS_OPCUA
        if (live->opcua) live->opcua->setMachine(*live->machine);
#endif
        QStringList p;
        for (const auto& s : live->machine->problems()) p << QString::fromStdString(s);
        problems->setText(p.join(QStringLiteral("\n")));
    };
    rebuild();
    for (auto* c : driveJoints) connect(c, &QComboBox::currentIndexChanged, dialog, rebuild);
    for (auto* b : {unit, maxSpeed, accel}) connect(b, &QDoubleSpinBox::valueChanged, dialog, rebuild);

    const auto showServer = [=] {
        serverState->setText(live->server.isListening()
                                 ? tr("Listening on port %1 - %2 PLC connection(s), %3 requests").arg(live->server.serverPort()).arg(live->buffers.size()).arg(live->requests)
                                 : tr("Stopped"));
    };
    connect(&live->server, &QTcpServer::newConnection, dialog, [=] {
        while (QTcpSocket* socket = live->server.nextPendingConnection()) {
            live->buffers[socket];
            connect(socket, &QTcpSocket::readyRead, dialog, [=] {
                auto& buffer = live->buffers[socket];
                buffer += socket->readAll().toStdString();
                for (const auto& f : mb::frames(buffer)) {
                    bool wrote = false;
                    const std::string reply = mb::answer(f, live->machine->tables(), &wrote);
                    if (wrote) live->machine->fromModbus();
                    socket->write(reply.data(), static_cast<qint64>(reply.size()));
                    ++live->requests;
                }
            });
            connect(socket, &QTcpSocket::disconnected, dialog, [=] {
                live->buffers.erase(socket);
                socket->deleteLater();
                showServer();
            });
        }
        showServer();
    });
    connect(startStop, &QPushButton::clicked, dialog, [=, this] {
        if (live->server.isListening()) {
            for (auto& [socket, buffer] : live->buffers) socket->abort();
            live->buffers.clear();
            live->server.close();
            startStop->setText(tr("Start"));
        } else if (live->server.listen(QHostAddress::Any, static_cast<quint16>(port->value()))) {
            startStop->setText(tr("Stop"));
        } else {
            QMessageBox::warning(dialog, tr("Virtual Commissioning"), tr("Cannot listen on port %1: %2").arg(port->value()).arg(live->server.errorString()));
        }
        showServer();
    });
#ifdef CTRL3D_HAS_OPCUA
    // The server's own certificate, made once and kept; the clients it trusts in a folder.
    const QString pki = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/opcua");
    QDir().mkpath(pki + QStringLiteral("/trusted"));
    const auto readFile = [](const QString& path) {
        QFile f(path);
        return f.open(QIODevice::ReadOnly) ? f.readAll().toStdString() : std::string();
    };
    const auto ownCertificate = [=] {
        ctrl3d::net::Certificate c{readFile(pki + QStringLiteral("/server.der")), readFile(pki + QStringLiteral("/server-key.der"))};
        if (c.certificate.empty() || c.privateKey.empty()) {
            c = ctrl3d::net::makeCertificate("urn:ctrl3D:commissioning", QSysInfo::machineHostName().toStdString());
            for (const auto& [name, data] : {std::pair{QStringLiteral("/server.der"), c.certificate}, std::pair{QStringLiteral("/server-key.der"), c.privateKey}}) {
                QFile f(pki + name);
                if (f.open(QIODevice::WriteOnly)) f.write(data.data(), static_cast<qint64>(data.size()));
                f.setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
            }
        }
        return c;
    };
    const auto startOpcua = [=] {
        live->opcua.reset();
        QSettings s;
        s.setValue(QStringLiteral("commissioning/opcua"), uaBox->isChecked());
        s.setValue(QStringLiteral("commissioning/opcuaPort"), uaPort->value());
        s.setValue(QStringLiteral("commissioning/opcuaNone"), allowNone->isChecked());
        s.setValue(QStringLiteral("commissioning/opcuaTrustAll"), trustAll->isChecked());
        s.setValue(QStringLiteral("commissioning/opcuaAnonymous"), anonymous->isChecked());
        s.setValue(QStringLiteral("commissioning/opcuaUser"), user->text());
        if (!uaBox->isChecked()) {
            uaState->setText(tr("Off"));
            return;
        }
        ctrl3d::net::OpcUaSetup setup;
        setup.port = uaPort->value();
        setup.allowNone = allowNone->isChecked();
        setup.anonymous = anonymous->isChecked();
        if (!user->text().isEmpty() && !password->text().isEmpty()) setup.users.push_back({user->text().toStdString(), password->text().toStdString()});
        setup.trustAll = trustAll->isChecked();
        for (const QFileInfo& f : QDir(pki + QStringLiteral("/trusted")).entryInfoList(QDir::Files)) setup.trusted.push_back(readFile(f.absoluteFilePath()));
        setup.own = ownCertificate();
        if (!setup.anonymous && setup.users.empty()) {
            uaState->setText(tr("No login possible: allow anonymous login or give a user name and password"));
            return;
        }
        live->opcua = std::make_unique<ctrl3d::net::OpcUaServer>(*live->machine, setup);
        std::string error;
        if (!live->opcua->start(&error)) {
            live->opcua.reset();
            uaState->setText(tr("Not running: %1").arg(QString::fromStdString(error)));
        }
    };
    connect(uaApply, &QPushButton::clicked, dialog, startOpcua);
    connect(uaBox, &QGroupBox::toggled, dialog, startOpcua);
    connect(trustButton, &QPushButton::clicked, dialog, [=] {
        const QStringList files = QFileDialog::getOpenFileNames(dialog, tr("Trusted Clients"), QString(), tr("Certificates (*.der *.pem *.crt *.cer)"));
        for (const QString& f : files) QFile::copy(f, pki + QStringLiteral("/trusted/") + QFileInfo(f).fileName());
        if (!files.isEmpty()) {
            trustAll->setChecked(false);
            startOpcua();
        }
    });
    connect(exportButton, &QPushButton::clicked, dialog, [=] {
        const QString path = QFileDialog::getSaveFileName(dialog, tr("Export Server Certificate"), QStringLiteral("ctrl3CAD-commissioning.der"),
                                                          tr("Certificates (*.der)"));
        if (path.isEmpty()) return;
        const auto c = ownCertificate();
        QFile f(path);
        if (f.open(QIODevice::WriteOnly)) f.write(c.certificate.data(), static_cast<qint64>(c.certificate.size()));
    });
    const auto showOpcua = [=] {
        if (!live->opcua) return;
        QStringList sessions;
        for (const auto& s : live->opcua->sessionInfo()) sessions << QString::fromStdString(s);
        uaState->setText(tr("%1 - %2 session(s), %3 writes; None%4, Basic256Sha256, Aes128_Sha256_RsaOaep, Aes256_Sha256_RsaPss")
                             .arg(QString::fromStdString(live->opcua->endpointUrl()))
                             .arg(live->opcua->sessions())
                             .arg(live->opcua->writes())
                             .arg(allowNone->isChecked() ? QString() : tr(" (discovery only)")) +
                         (sessions.isEmpty() ? QString() : QStringLiteral("\n") + sessions.join(QStringLiteral("; "))));
    };
#endif
    const auto tick = [=, this] {
        if (!live->machine) return;
        // The machine in real time: as many 1 ms cycles as went by (a slow picture does not slow the axes down).
#ifdef CTRL3D_HAS_OPCUA
        if (live->opcua) live->opcua->iterate();
#endif
        const qint64 ms = std::min<qint64>(live->clock.restart(), 100);
        for (qint64 k = 0; k < ms; ++k) live->machine->cycle(0.001);
        previewJoints(live->machine->joints());
        const auto values = live->machine->values();
        for (int r = 0; r < table->rowCount(); ++r) {
            const auto& s = signalBus.list[static_cast<std::size_t>(r)];
            const auto v = values.find(s.name);
            QString text;
            if (v != values.end()) {
                if (s.type == "BOOL") text = v->second != 0.0 ? QStringLiteral("● 1") : QStringLiteral("○ 0");
                else if (s.type == "WORD") text = QStringLiteral("16#%1").arg(static_cast<unsigned>(v->second), 4, 16, QLatin1Char('0')).toUpper();
                else text = QString::number(v->second, 'g', 10);
            }
            auto* item = table->item(r, 4);
            item->setText(text);
            item->setForeground(s.type == "BOOL" && v != values.end() && v->second != 0.0 ? QColor(0x2c, 0xa0, 0x2c) : palette().color(QPalette::Text));
        }
        showServer();
#ifdef CTRL3D_HAS_OPCUA
        showOpcua();
#endif
    };
    connect(&live->timer, &QTimer::timeout, dialog, tick);
    live->clock.start();
    live->timer.start(10);
    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        if (live->machine) execute(std::make_unique<ctrl3d::core::SetJointsCommand>(live->machine->joints(), "Virtual commissioning"));
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this, live] {
        live->timer.stop();
        for (auto& [socket, buffer] : live->buffers) socket->abort();
        live->server.close();
#ifdef CTRL3D_HAS_OPCUA
        live->opcua.reset();
#endif
        previewJoints(m_document.joints());
    });
    // Started at once: the PLC can connect while the window is open.
    startStop->click();
#ifdef CTRL3D_HAS_OPCUA
    startOpcua();
#endif
    dialog->show();
}
