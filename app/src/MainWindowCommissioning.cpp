// The virtual commissioning window: the machine served over Modbus TCP to the real PLC. The PLC
// reads its sensors (from the geometry, as the axes stand) and its drives' status and writes the
// drives' control words and set-points, at the signal bus's Modbus addresses; the virtual drives
// move the joints in the view as the PLC program runs.

#include "MainWindow.h"

#include <QComboBox>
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

namespace bus = ctrl3d::core::bus;
namespace mb = ctrl3d::core::modbus;

void MainWindow::virtualCommissioning() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Virtual Commissioning"), tr("Virtual commissioning runs an assembly: open one first."));
        return;
    }
    const bus::Bus signalBus = ctrl3d::io::busOf(m_document);
    bool addressed = false;
    std::vector<std::string> drives;
    for (const auto& s : signalBus.list) {
        addressed = addressed || s.address.count("modbus");
        const std::string tail = "_ControlWord";
        if (s.name.size() > tail.size() && s.name.compare(s.name.size() - tail.size(), tail.size(), tail) == 0)
            drives.push_back(s.name.substr(0, s.name.size() - tail.size()));
    }
    if (!addressed) {
        QMessageBox::information(this, tr("Virtual Commissioning"),
                                 tr("The PLC finds the machine's signals at their Modbus addresses: make the signal bus and give it "
                                    "Modbus TCP addresses first (Motion > Signal Bus)."));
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
    layout->addWidget(serverBox);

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
    table->setColumnCount(4);
    table->setHorizontalHeaderLabels({tr("Signal"), tr("Direction"), tr("Modbus"), tr("Value")});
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
        table->setItem(r, 3, new QTableWidgetItem);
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

    struct Live {
        ctrl3d::geom::AssemblyResult built;
        std::unique_ptr<ctrl3d::geom::Commissioning> machine;
        QTcpServer server;
        std::map<QTcpSocket*, std::string> buffers;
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
            next->tables().coils = live->machine->tables().coils;
            next->tables().holding = live->machine->tables().holding;
        }
        live->machine = std::move(next);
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
                    const std::string reply = mb::answer(f, live->machine->tables());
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
    const auto tick = [=, this] {
        if (!live->machine) return;
        // The machine in real time: as many 1 ms cycles as went by (a slow picture does not slow the axes down).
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
            auto* item = table->item(r, 3);
            item->setText(text);
            item->setForeground(s.type == "BOOL" && v != values.end() && v->second != 0.0 ? QColor(0x2c, 0xa0, 0x2c) : palette().color(QPalette::Text));
        }
        showServer();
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
        previewJoints(m_document.joints());
    });
    // Started at once: the PLC can connect while the window is open.
    startStop->click();
    dialog->show();
}
