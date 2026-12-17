// The Linear Axis dialog: profile rails with their carriages, a table, a ball screw in its supports and
// its nut on a bracket, laid out at once and checked: the guide's and the screw's life, speed, buckling.
#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QVBoxLayout>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace piping = ctrl3d::core::piping;

void MainWindow::linearAxis() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Linear Axis"), tr("A linear axis is laid out in an assembly."));
        return;
    }
    const auto kept = ctrl3d::io::linearAxesOf(m_document);
    piping::LinearAxisSpec start = kept.empty() ? piping::LinearAxisSpec{} : kept.front();
    if (kept.empty()) start.name = "X";
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Linear Axis"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* name = new QLineEdit(QString::fromStdString(start.name), &dialog);
    form->addRow(tr("Axis:"), name);
    auto* direction = new QComboBox(&dialog);
    for (const char* d : {"x", "y", "z"}) direction->addItem(QString::fromLatin1(d).toUpper(), QString::fromLatin1(d));
    direction->setCurrentIndex(std::max(0, direction->findData(QString::fromStdString(start.direction))));
    form->addRow(tr("Direction:"), direction);
    auto* size = new QComboBox(&dialog);
    for (const auto& g : piping::linearGuideSizes()) size->addItem(QString::number(g.size), g.size);
    size->setCurrentIndex(std::max(0, size->findData(start.size)));
    form->addRow(tr("Guide size:"), size);
    auto* carriage = new QComboBox(&dialog);
    carriage->addItem(tr("Flanged"), QStringLiteral("flange"));
    carriage->addItem(tr("Narrow"), QStringLiteral("narrow"));
    carriage->setCurrentIndex(start.carriage == "narrow" ? 1 : 0);
    form->addRow(tr("Carriage:"), carriage);
    auto* longer = new QCheckBox(tr("Long carriages"), &dialog);
    longer->setChecked(start.longCarriage);
    form->addRow(QString(), longer);
    auto* rails = new QSpinBox(&dialog);
    rails->setRange(1, 2);
    rails->setValue(start.rails);
    form->addRow(tr("Rails:"), rails);
    auto* cars = new QSpinBox(&dialog);
    cars->setRange(1, 4);
    cars->setValue(start.carriages);
    form->addRow(tr("Carriages on each rail:"), cars);
    const auto mm = [&](double low, double high, double value, const QString& special = QString()) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setRange(low, high);
        box->setDecimals(0);
        box->setSuffix(QStringLiteral(" mm"));
        if (!special.isEmpty()) box->setSpecialValueText(special);
        box->setValue(value);
        return box;
    };
    auto* stroke = mm(10, 6000, start.stroke);
    form->addRow(tr("Stroke:"), stroke);
    auto* railSpacing = mm(0, 2000, start.railSpacing, tr("auto"));
    form->addRow(tr("Rail spacing:"), railSpacing);
    auto* carSpacing = mm(0, 2000, start.carriageSpacing, tr("auto"));
    form->addRow(tr("Carriage spacing:"), carSpacing);
    auto* screw = new QComboBox(&dialog);
    screw->addItem(tr("auto"), 0.0);
    for (const auto& b : piping::ballScrewSizes()) screw->addItem(QString::number(b.diameter) + QStringLiteral(" mm"), b.diameter);
    screw->setCurrentIndex(std::max(0, screw->findData(start.screw)));
    form->addRow(tr("Ball screw:"), screw);
    auto* lead = new QComboBox(&dialog);
    for (const double l : {4.0, 5.0, 10.0, 16.0, 20.0, 25.0, 32.0, 40.0}) lead->addItem(QString::number(l) + QStringLiteral(" mm"), l);
    lead->setCurrentIndex(std::max(0, lead->findData(start.lead)));
    form->addRow(tr("Lead:"), lead);
    auto* load = new QDoubleSpinBox(&dialog);
    load->setRange(0, 1e6);
    load->setDecimals(0);
    load->setSuffix(QStringLiteral(" N"));
    load->setValue(start.load);
    form->addRow(tr("Load on the table:"), load);
    auto* along = mm(-5000, 5000, start.atAlong);
    form->addRow(tr("Its offset along:"), along);
    auto* across = mm(-5000, 5000, start.atAcross);
    form->addRow(tr("Its offset across:"), across);
    auto* speed = new QDoubleSpinBox(&dialog);
    speed->setRange(0.001, 10);
    speed->setDecimals(3);
    speed->setSuffix(QStringLiteral(" m/s"));
    speed->setValue(start.speed);
    form->addRow(tr("Speed:"), speed);
    auto* cycles = new QDoubleSpinBox(&dialog);
    cycles->setRange(0, 1000);
    cycles->setDecimals(1);
    cycles->setSuffix(tr(" /min"));
    cycles->setValue(start.cyclesPerMinute);
    form->addRow(tr("Cycles (there and back):"), cycles);
    auto* sensors = new QCheckBox(tr("Limit switches and home sensor"), &dialog);
    sensors->setToolTip(tr("Inductive M12 sensors on brackets beside the table and a steel flag under its edge: the minus limit "
                           "switch, the home sensor, the plus limit switch"));
    sensors->setChecked(start.sensors);
    form->addRow(QString(), sensors);
    auto* decel = new QDoubleSpinBox(&dialog);
    decel->setRange(0.1, 100);
    decel->setDecimals(1);
    decel->setSuffix(QStringLiteral(" m/s²"));
    decel->setValue(start.decel);
    decel->setToolTip(tr("How hard the axis brakes at a limit switch"));
    form->addRow(tr("Stop at a limit switch:"), decel);
    auto* result = new QLabel(&dialog);
    result->setWordWrap(true);
    result->setTextFormat(Qt::RichText);
    layout->addWidget(result);
    const auto spec = [&] {
        piping::LinearAxisSpec s = start;
        s.name = name->text().trimmed().toStdString();
        s.size = size->currentData().toInt();
        s.direction = direction->currentData().toString().toStdString();
        s.carriage = carriage->currentData().toString().toStdString();
        s.longCarriage = longer->isChecked();
        s.rails = rails->value();
        s.carriages = cars->value();
        s.stroke = stroke->value();
        s.railSpacing = railSpacing->value();
        s.carriageSpacing = carSpacing->value();
        s.screw = screw->currentData().toDouble();
        s.lead = lead->currentData().toDouble();
        s.load = load->value();
        s.atAlong = along->value();
        s.atAcross = across->value();
        s.speed = speed->value();
        s.cyclesPerMinute = cycles->value();
        s.sensors = sensors->isChecked();
        s.decel = decel->value();
        return s;
    };
    // The checks shown as they change.
    const auto check = [&] {
        const auto plan = piping::planLinearAxis(spec());
        if (!plan.plan.problems.empty()) {
            result->setText(QString::fromStdString(plan.plan.problems.front()).toHtmlEscaped());
            return;
        }
        QString text = tr("Rails %1 mm, screw %2 mm (span %3 mm), table %4 x %5 mm, height %6 mm.")
                           .arg(plan.railLength)
                           .arg(plan.screwLength)
                           .arg(qRound(plan.span))
                           .arg(plan.tableLength)
                           .arg(plan.tableWidth)
                           .arg(plan.height);
        text += QStringLiteral("<br>") + tr("Guide: the most loaded carriage %1 N, life %2 km (%3 h), static safety %4.")
                                              .arg(qRound(plan.guide.maxLoad))
                                              .arg(plan.guide.life > 1e8 ? QStringLiteral("∞") : QString::number(qRound64(plan.guide.life)))
                                              .arg(plan.guide.hours > 1e8 ? QStringLiteral("∞") : QString::number(qRound64(plan.guide.hours)))
                                              .arg(plan.guide.staticSafety > 1e8 ? QStringLiteral("∞") : QString::number(plan.guide.staticSafety, 'f', 1));
        text += QStringLiteral("<br>") + tr("Screw: %1 min⁻¹ (%2 allowed), %3 Nm, buckling at %4 N.")
                                              .arg(qRound(plan.screw.rpm))
                                              .arg(qRound(plan.screw.allowedSpeed))
                                              .arg(plan.screw.torque, 0, 'f', 2)
                                              .arg(qRound(plan.screw.bucklingLoad));
        for (const auto& w : plan.guide.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
        for (const auto& w : plan.screw.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
        if (!plan.sensorSetup.sensors.empty()) {
            double lo = 0.0, hi = 0.0;
            for (const auto& c : plan.sensorCheck.sensors) {
                if (c.role == "limit-") lo = c.margin;
                if (c.role == "limit+") hi = c.margin;
            }
            text += QStringLiteral("<br>") + tr("Sensors: the axis stops %1 mm before its start's end and %2 mm before the other.")
                                                  .arg(lo, 0, 'f', 1)
                                                  .arg(hi, 0, 'f', 1);
            for (const auto& w : plan.sensorCheck.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
        }
        result->setText(text);
    };
    for (QComboBox* box : {size, carriage, screw, lead}) connect(box, &QComboBox::currentIndexChanged, &dialog, check);
    for (QSpinBox* box : {rails, cars}) connect(box, &QSpinBox::valueChanged, &dialog, check);
    for (QDoubleSpinBox* box : {stroke, railSpacing, carSpacing, load, along, across, speed, cycles, decel}) {
        connect(box, &QDoubleSpinBox::valueChanged, &dialog, check);
    }
    connect(longer, &QCheckBox::toggled, &dialog, check);
    connect(sensors, &QCheckBox::toggled, &dialog, check);
    check();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, &dialog);
    buttons->addButton(tr("Lay Out"), QDialogButtonBox::AcceptRole)->setDefault(true);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted) return;
    const piping::LinearAxisSpec axis = spec();
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto made = ctrl3d::io::makeLinearAxis(m_document, axis, folder.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!made) {
        QMessageBox::warning(this, tr("Linear Axis"), tr("The axis cannot be laid out:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                  "Linear axis " + axis.name));
    refreshAll(true);
    statusBar()->showMessage(tr("Linear axis %1 - rails %2 mm, screw %3 mm.").arg(QString::fromStdString(axis.name)).arg(made->plan.railLength).arg(made->plan.screwLength),
                             10000);
}
