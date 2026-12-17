// The Sensors dialog: every sensor in the assembly with what it senses now from the geometry, each
// axis's limit switches and home sensor checked, and the PLC signals they give.
#include "MainWindow.h"

#include <QApplication>
#include <QClipboard>
#include <QDialog>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <cmath>
#include <map>

#include "ctrl3d/core/Sensor.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace se = ctrl3d::core::sensor;

namespace {

[[maybe_unused]] const char* const kSensorWords[] = {
    QT_TRANSLATE_NOOP("Sensors", "limit"),       QT_TRANSLATE_NOOP("Sensors", "inductive"), QT_TRANSLATE_NOOP("Sensors", "capacitive"),
    QT_TRANSLATE_NOOP("Sensors", "optical"),     QT_TRANSLATE_NOOP("Sensors", "magnetic"),  QT_TRANSLATE_NOOP("Sensors", "encoder"),
    QT_TRANSLATE_NOOP("Sensors", "distance"),    QT_TRANSLATE_NOOP("Sensors", "load cell"), QT_TRANSLATE_NOOP("Sensors", "limit-"),
    QT_TRANSLATE_NOOP("Sensors", "limit+"),      QT_TRANSLATE_NOOP("Sensors", "home"),      QT_TRANSLATE_NOOP("Sensors", "position")};

QString word(const std::string& text) { return QCoreApplication::translate("Sensors", text.c_str()); }

}  // namespace

void MainWindow::sensorsDialog() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Sensors"), tr("Sensors are read in an assembly."));
        return;
    }
    if (!m_assemblyBuilder) rebuildModel(false);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Sensors"));
    dialog.resize(980, 520);
    auto* layout = new QVBoxLayout(&dialog);
    auto* table = new QTableWidget(&dialog);
    table->setColumnCount(8);
    table->setHorizontalHeaderLabels({tr("Tag"), tr("Role"), tr("Type"), tr("Sensor"), tr("Assured"), tr("Target"), tr("Distance"), tr("State")});
    table->verticalHeader()->setVisible(false);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setAlternatingRowColors(true);
    table->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(5, QHeaderView::Stretch);
    layout->addWidget(table, 1);
    auto* axes = new QLabel(&dialog);
    axes->setWordWrap(true);
    axes->setTextFormat(Qt::RichText);
    axes->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(axes);
    QStringList signalLines;

    const auto fill = [&] {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto placed = ctrl3d::io::sensorsOf(m_document);
        const auto setups = ctrl3d::io::sensorSetupsOf(m_document);
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        std::map<ctrl3d::core::ComponentId, QString> names;
        std::map<ctrl3d::core::ComponentId, std::string> materials;
        for (const auto& c : m_document.components()) names[c.id] = QString::fromStdString(c.name);
        std::map<std::string, std::string> roles;
        for (const auto& s : setups) {
            for (const auto& a : s.sensors) roles[a.sensor.component] = a.role;
        }
        table->setRowCount(static_cast<int>(placed.size()));
        signalLines.clear();
        signalLines << QStringLiteral("Name\tType\tDirection\tComment");
        int row = 0;
        for (const auto& p : placed) {
            const auto& s = p.sensor;
            ctrl3d::geom::Sensed seen;
            const double range = se::lookRange(s);
            if (range > 0.0) seen = ctrl3d::geom::senseAlong(built, p.origin, p.direction, se::lookRadius(s), range, p.component);
            std::string material;
            if (seen.target != 0) {
                if (!materials.count(seen.target)) materials[seen.target] = ctrl3d::io::materialOf(m_document, seen.target);
                material = materials[seen.target];
            }
            const auto reading = se::readAt(p, seen.distance, seen.target, material, false);
            const auto d = se::distancesOf(s, material.empty() ? "steel" : material);
            const std::string role = roles.count(p.componentName) ? roles[p.componentName] : std::string();
            const auto cell = [&](int column, const QString& text) {
                auto* item = new QTableWidgetItem(text);
                table->setItem(row, column, item);
                return item;
            };
            cell(0, QString::fromStdString(s.tag));
            cell(1, role.empty() ? QString() : word(role));
            cell(2, word(se::typeName(s.type)));
            cell(3, QString::fromStdString(s.name))->setToolTip(names[p.component]);
            const bool switching = s.switching();
            cell(4, switching ? QStringLiteral("%1 mm").arg(d.assured, 0, 'f', 2) : QString());
            cell(5, seen.target != 0 ? names[seen.target] + (material.empty() ? QString() : QStringLiteral(" (%1)").arg(QString::fromStdString(material)))
                                     : QString());
            QString distance;
            if (s.type == se::SensorType::Limit && seen.distance >= 0.0) distance = tr("pressed %1 mm").arg(reading.value, 0, 'f', 2);
            else if (seen.distance >= 0.0) distance = QStringLiteral("%1 mm").arg(seen.distance, 0, 'f', 2);
            cell(6, distance);
            QTableWidgetItem* state = cell(7, switching ? (reading.on ? tr("on") : tr("off")) : QStringLiteral("-"));
            if (switching) {
                state->setForeground(reading.on ? QColor(0x2E, 0x9E, 0x4F) : palette().color(QPalette::PlaceholderText));
                QFont bold = state->font();
                bold.setBold(reading.on);
                state->setFont(bold);
            }
            for (const auto& g : se::signalsOf(s, role)) {
                signalLines << QStringLiteral("%1\t%2\t%3\t%4")
                                   .arg(QString::fromStdString(g.name), QString::fromStdString(g.type), QString::fromStdString(g.direction),
                                        QString::fromStdString(g.comment));
            }
            ++row;
        }
        table->resizeColumnsToContents();
        QString text;
        for (const auto& setup : setups) {
            const auto check = se::checkAxis(setup);
            text += QStringLiteral("<b>%1</b> ").arg(tr("Axis %1").arg(QString::fromStdString(setup.axis)).toHtmlEscaped());
            text += tr("travel %1 to %2 mm, ends at %3 and %4 mm; stopping distance %5 mm at %6 m/s.")
                        .arg(setup.softMin)
                        .arg(setup.softMax)
                        .arg(setup.hardMin)
                        .arg(setup.hardMax)
                        .arg(check.stoppingDistance, 0, 'f', 1)
                        .arg(setup.speed);
            for (std::size_t i = 0; i < check.sensors.size(); ++i) {
                const auto& c = check.sensors[i];
                if (c.role == "limit-" || c.role == "limit+") {
                    text += QStringLiteral("<br>") + tr("%1 (%2): switches at %3 mm, the axis stops at %4 mm, %5 mm before its end.")
                                                         .arg(QString::fromStdString(c.tag), word(c.role))
                                                         .arg(c.role == "limit-" ? c.onMinus : c.onPlus, 0, 'f', 1)
                                                         .arg(c.stop, 0, 'f', 1)
                                                         .arg(c.margin, 0, 'f', 1);
                } else if (c.role == "home") {
                    text += QStringLiteral("<br>") + tr("%1 (%2): switches at %3 mm moving toward minus.")
                                                         .arg(QString::fromStdString(c.tag), word(c.role))
                                                         .arg(c.onMinus, 0, 'f', 1);
                }
            }
            for (const auto& w : check.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
            text += QStringLiteral("<br>");
        }
        if (placed.empty()) text = tr("No sensors in the assembly: place them from the Toolbox (Sensors) or lay out a linear axis with its sensors.");
        axes->setText(text);
        QApplication::restoreOverrideCursor();
    };
    fill();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QPushButton* again = buttons->addButton(tr("Read Again"), QDialogButtonBox::ActionRole);
    QPushButton* copy = buttons->addButton(tr("Copy PLC Signals"), QDialogButtonBox::ActionRole);
    copy->setToolTip(tr("The signals as a table (name, type, direction, comment) for the PLC's tag table"));
    connect(again, &QPushButton::clicked, &dialog, fill);
    connect(copy, &QPushButton::clicked, &dialog, [&] {
        QApplication::clipboard()->setText(signalLines.join(QLatin1Char('\n')) + QLatin1Char('\n'));
        copy->setText(tr("Copied"));
    });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}
