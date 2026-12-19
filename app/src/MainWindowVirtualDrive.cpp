// The virtual drive window: a CiA 402 or PROFIdrive drive driven by hand, as a PLC would - its
// control word, mode and set-points - moving a joint of the assembly, its status word bit by bit.

#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>
#include <memory>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/VirtualDrive.h"

namespace dr = ctrl3d::core::drive;

void MainWindow::virtualDrive() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || m_document.joints().empty()) {
        QMessageBox::information(this, tr("Virtual Drive"), tr("The virtual drive moves a joint: open an assembly with joints first."));
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Virtual Drive"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* joint = new QComboBox(dialog);
    for (const auto& j : m_document.joints()) joint->addItem(QString::fromStdString(j.name), static_cast<qulonglong>(j.id));
    form->addRow(tr("Joint:"), joint);
    auto* profile = new QComboBox(dialog);
    profile->addItem(QStringLiteral("CiA 402 (CANopen, EtherCAT)"));
    profile->addItem(QStringLiteral("PROFIdrive"));
    form->addRow(tr("Drive profile:"), profile);
    const auto spin = [&](double low, double high, double value, const QString& suffix, int decimals = 3) {
        auto* b = new QDoubleSpinBox(dialog);
        b->setRange(low, high);
        b->setDecimals(decimals);
        b->setValue(value);
        b->setSuffix(suffix);
        return b;
    };
    auto* unit = spin(1e-6, 1000, 0.001, tr(" per increment"), 6);
    auto* maxSpeed = spin(0.001, 1e6, 200, tr(" /s"), 1);
    auto* accel = spin(0.001, 1e7, 1000, tr(" /s²"), 1);
    form->addRow(tr("Position unit:"), unit);
    form->addRow(tr("Top speed:"), maxSpeed);
    form->addRow(tr("Acceleration:"), accel);

    auto* commandBox = new QGroupBox(tr("PLC command"), dialog);
    auto* commandLayout = new QVBoxLayout(commandBox);
    auto* words = new QHBoxLayout;
    auto* shutdown = new QPushButton(tr("Shutdown (6)"), commandBox);
    auto* switchOn = new QPushButton(tr("Switch On (7)"), commandBox);
    auto* enable = new QPushButton(tr("Enable (15)"), commandBox);
    auto* quickStop = new QPushButton(tr("Quick Stop (2)"), commandBox);
    auto* reset = new QPushButton(tr("Fault Reset (128)"), commandBox);
    for (auto* b : {shutdown, switchOn, enable, quickStop, reset}) words->addWidget(b);
    commandLayout->addLayout(words);
    auto* moveRow = new QHBoxLayout;
    auto* mode = new QComboBox(commandBox);
    mode->addItem(tr("1 Profile position"), 1);
    mode->addItem(tr("3 Profile velocity"), 3);
    mode->addItem(tr("6 Homing"), 6);
    mode->addItem(tr("9 Cyclic synchronous velocity"), 9);
    auto* target = spin(-1e9, 1e9, 100, QString(), 3);
    auto* relative = new QCheckBox(tr("Relative"), commandBox);
    auto* start = new QPushButton(tr("New Set-point (bit 4)"), commandBox);
    auto* halt = new QCheckBox(tr("Halt (bit 8)"), commandBox);
    moveRow->addWidget(new QLabel(tr("Mode:"), commandBox));
    moveRow->addWidget(mode);
    moveRow->addWidget(new QLabel(tr("Target:"), commandBox));
    moveRow->addWidget(target);
    moveRow->addWidget(relative);
    moveRow->addWidget(start);
    moveRow->addWidget(halt);
    commandLayout->addLayout(moveRow);
    auto* cwLabel = new QLabel(commandBox);
    commandLayout->addWidget(cwLabel);
    layout->addWidget(commandBox);

    auto* statusBox = new QGroupBox(tr("Drive status"), dialog);
    auto* statusLayout = new QVBoxLayout(statusBox);
    auto* stateLabel = new QLabel(statusBox);
    statusLayout->addWidget(stateLabel);
    auto* bits = new QGridLayout;
    const QStringList cia{tr("Ready to switch on"), tr("Switched on"), tr("Operation enabled"), tr("Fault"), tr("Voltage enabled"), tr("Quick stop"),
                          tr("Switch on disabled"), tr("Warning"), QString(), tr("Remote"), tr("Target reached"), tr("Internal limit"),
                          tr("Set-point ack. / homed"), tr("Following error"), QString(), QString()};
    std::vector<QLabel*> leds;
    for (int k = 0; k < 16; ++k) {
        auto* l = new QLabel(statusBox);
        l->setTextFormat(Qt::RichText);
        bits->addWidget(l, k / 4, k % 4);
        leds.push_back(l);
    }
    statusLayout->addLayout(bits);
    layout->addWidget(statusBox);
    auto* bottom = new QHBoxLayout;
    auto* keep = new QPushButton(tr("Keep Where It Stands"), dialog);
    auto* close = new QPushButton(tr("Close"), dialog);
    bottom->addWidget(keep);
    bottom->addStretch();
    bottom->addWidget(close);
    layout->addLayout(bottom);

    struct Live {
        std::unique_ptr<dr::VirtualDrive> drive;
        dr::DriveCommand command;
        bool pulse = false;  // bit 4 for one cycle and a little
        int pulseCycles = 0;
        QTimer timer;
    };
    auto live = std::make_shared<Live>();
    const auto rebuild = [=, this] {
        dr::DriveSetup setup;
        setup.unitsPerIncrement = unit->value();
        setup.maxSpeed = maxSpeed->value();
        setup.accel = accel->value();
        setup.referenceSpeed = maxSpeed->value();
        if (const auto* j = m_document.findJoint(joint->currentData().toULongLong())) {
            setup.low = j->low;
            setup.high = j->high;
            live->drive = std::make_unique<dr::VirtualDrive>(setup, profile->currentIndex() == 1);
            live->drive->setPosition(j->value);
        }
        live->command = {};
        live->command.controlWord = profile->currentIndex() == 1 ? 0x0400 : 0;
    };
    rebuild();
    connect(joint, &QComboBox::currentIndexChanged, dialog, rebuild);
    connect(profile, &QComboBox::currentIndexChanged, dialog, rebuild);
    for (auto* b : {unit, maxSpeed, accel}) connect(b, &QDoubleSpinBox::valueChanged, dialog, rebuild);
    const auto word = [=](std::uint16_t cw) {
        // PROFIdrive: the same bits with control by PLC (10) and the ramp generator's (4-6).
        live->command.controlWord = profile->currentIndex() == 1 ? static_cast<std::uint16_t>(cw | 0x0470) : cw;
    };
    connect(shutdown, &QPushButton::clicked, dialog, [=] { word(dr::kShutdown); });
    connect(switchOn, &QPushButton::clicked, dialog, [=] { word(dr::kSwitchOn); });
    connect(enable, &QPushButton::clicked, dialog, [=] { word(dr::kEnableOperation); });
    connect(quickStop, &QPushButton::clicked, dialog, [=] { word(dr::kQuickStop); });
    connect(reset, &QPushButton::clicked, dialog, [=] { word(dr::kFaultReset); });
    connect(start, &QPushButton::clicked, dialog, [=] {
        live->pulse = true;
        live->pulseCycles = 0;
    });
    const auto tick = [=, this] {
        if (!live->drive) return;
        auto c = live->command;
        c.mode = static_cast<std::int8_t>(mode->currentData().toInt());
        const double incs = target->value() / unit->value();
        c.targetPosition = static_cast<std::int32_t>(std::lround(incs));
        c.targetVelocity = profile->currentIndex() == 1 ? static_cast<std::int32_t>(std::lround(target->value() / maxSpeed->value() * 16384.0))
                                                        : c.targetPosition;
        if (relative->isChecked()) c.controlWord |= 0x40;
        if (halt->isChecked()) c.controlWord |= 0x100;
        if (live->pulse) {
            c.controlWord |= 0x10;
            if (++live->pulseCycles > 3) live->pulse = false;
        }
        dr::DriveStatus s;
        for (int k = 0; k < 10; ++k) s = live->drive->step(c, 0.001);  // 10 ms of drive cycles each tick
        // The joint where the drive is.
        auto joints = m_document.joints();
        for (auto& j : joints) {
            if (j.id == joint->currentData().toULongLong()) j.value = live->drive->position();
        }
        previewJoints(joints);
        cwLabel->setText(tr("Control word 0x%1   mode %2   target %3 increments").arg(c.controlWord, 4, 16, QLatin1Char('0')).arg(c.mode).arg(c.targetPosition));
        stateLabel->setText(QStringLiteral("<b>%1</b>   %2   0x%3   %4 %5")
                                .arg(QString::fromStdString(dr::stateName(s.state)))
                                .arg(tr("status word"))
                                .arg(s.statusWord, 4, 16, QLatin1Char('0'))
                                .arg(tr("position %1, speed %2").arg(live->drive->position(), 0, 'f', 3).arg(live->drive->velocity(), 0, 'f', 2))
                                .arg(s.fault.empty() ? QString() : tr(" - fault: %1").arg(QString::fromStdString(s.fault))));
        for (int k = 0; k < 16; ++k) {
            const bool on = s.statusWord & (1u << k);
            leds[static_cast<std::size_t>(k)]->setText(QStringLiteral("<span style='color:%1'>&#9679;</span> %2 %3")
                                                           .arg(on ? QStringLiteral("#2ca02c") : QStringLiteral("#9aa0a6"))
                                                           .arg(k)
                                                           .arg(cia[k]));
        }
    };
    connect(&live->timer, &QTimer::timeout, dialog, tick);
    live->timer.start(10);
    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        if (!live->drive) return;
        auto joints = m_document.joints();
        for (auto& j : joints) {
            if (j.id == joint->currentData().toULongLong()) j.value = live->drive->position();
        }
        execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Virtual drive"));
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this, live] {
        live->timer.stop();
        previewJoints(m_document.joints());
    });
    dialog->show();
}
