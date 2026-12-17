// The Panel Layout dialog: an electrical enclosure, its DIN rails and wiring ducts, its devices along the rails.
#include "MainWindow.h"

#include <algorithm>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QPlainTextEdit>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/DocumentFile.h"

namespace piping = ctrl3d::core::piping;

void MainWindow::panelLayout() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Panel Layout"), tr("Electrical panels are laid out in an assembly."));
        return;
    }
    const std::vector<piping::PanelSpec> kept = ctrl3d::io::panelsOf(m_document);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Panel Layout"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* nameBox = new QComboBox(&dialog);
    nameBox->setEditable(true);
    for (const auto& p : kept) nameBox->addItem(QString::fromStdString(p.name));
    if (kept.empty()) nameBox->addItem(QStringLiteral("=RM1"));
    form->addRow(tr("Panel:"), nameBox);
    // The enclosure, field by field as the Toolbox has it.
    std::map<std::string, QComboBox*> boxes;
    for (const char* id : {"mounting", "width", "height", "depth", "door"}) {
        auto* box = new QComboBox(&dialog);
        boxes[id] = box;
    }
    const auto fill = [&](const piping::PipingChoice& chosen) {
        const auto fields = piping::pipingFields(piping::PipingKind::PanelEnclosure, chosen);
        for (const auto& f : fields) {
            QComboBox* box = boxes[f.id];
            const QSignalBlocker block(box);
            box->clear();
            for (const auto& o : f.options) {
                const std::string name = piping::pipingOptionName(f.id, o);
                box->addItem(f.unit.empty() ? pipingText(name) : QString::fromStdString(o) + QStringLiteral(" mm"), QString::fromStdString(o));
            }
            box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(f.value))));
        }
    };
    const auto chosen = [&] {
        piping::PipingChoice c;
        for (const auto& [id, box] : boxes) c[id] = box->currentData().toString().toStdString();
        return c;
    };
    fill(kept.empty() ? piping::PipingChoice{} : kept.front().enclosure);
    form->addRow(tr("Mounting:"), boxes["mounting"]);
    form->addRow(tr("Width:"), boxes["width"]);
    form->addRow(tr("Height:"), boxes["height"]);
    form->addRow(tr("Depth:"), boxes["depth"]);
    form->addRow(tr("Door:"), boxes["door"]);
    connect(boxes["mounting"], &QComboBox::currentIndexChanged, &dialog, [&] { fill(chosen()); });
    auto* reserve = new QSpinBox(&dialog);
    reserve->setRange(0, 90);
    reserve->setSuffix(QStringLiteral(" %"));
    reserve->setValue(kept.empty() ? 20 : static_cast<int>(kept.front().reserve * 100.0 + 0.5));
    form->addRow(tr("Rail kept free:"), reserve);
    // The devices.
    auto* table = new QTableWidget(0, 5, &dialog);
    table->setHorizontalHeaderLabels({tr("Tag"), tr("Device"), tr("Count"), tr("Modules"), tr("Product")});
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    const auto ids = piping::panelDeviceIds();
    const auto addRow = [&](const piping::PanelDeviceEntry& entry) {
        const int row = table->rowCount();
        table->insertRow(row);
        table->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(entry.tag)));
        auto* device = new QComboBox(table);
        for (const auto& id : ids) device->addItem(pipingText(piping::pipingOptionName("device", id)), QString::fromStdString(id));
        const auto d = entry.device.find("device");
        device->setCurrentIndex(std::max(0, device->findData(QString::fromStdString(d == entry.device.end() ? "mcb_1p" : d->second))));
        table->setCellWidget(row, 1, device);
        table->setItem(row, 2, new QTableWidgetItem(QString::number(entry.count)));
        const auto m = entry.device.find("modules");
        table->setItem(row, 3, new QTableWidgetItem(m == entry.device.end() ? QString() : QString::fromStdString(m->second)));
        auto* product = new QComboBox(table);
        product->addItem(QString(), QString());
        for (const char* p : {"inoCORE", "inoNODE", "inoMOTION", "inoLED", "inoSWITCH", "inoNET", "inoCAM"}) product->addItem(QString::fromLatin1(p), QString::fromLatin1(p));
        const auto pr = entry.device.find("product");
        product->setCurrentIndex(std::max(0, product->findData(pr == entry.device.end() ? QString() : QString::fromStdString(pr->second))));
        table->setCellWidget(row, 4, product);
    };
    if (!kept.empty()) {
        for (const auto& d : kept.front().devices) addRow(d);
    } else {
        addRow({"-Q1", {{"device", "switch_3p"}}, 1});
        addRow({"-F1", {{"device", "mcb_1p"}}, 6});
        addRow({"-X1", {{"device", "terminal"}}, 20});
    }
    layout->addWidget(new QLabel(tr("The devices along the rails in this order (terminals from the bottom rail up); with a count "
                                    "the tags go on: -F1, -F2... Modules: the width of a PLC, power supply, inovaea or other module "
                                    "in modules of 17.5 mm."),
                                 &dialog));
    layout->addWidget(table);
    auto* rowButtons = new QHBoxLayout;
    auto* add = new QPushButton(tr("Add"), &dialog);
    auto* remove = new QPushButton(tr("Remove"), &dialog);
    rowButtons->addWidget(add);
    rowButtons->addWidget(remove);
    rowButtons->addStretch();
    layout->addLayout(rowButtons);
    connect(add, &QPushButton::clicked, &dialog, [&] { addRow({"-F" + std::to_string(table->rowCount() + 1), {{"device", "mcb_1p"}}, 1}); });
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        if (table->currentRow() >= 0) table->removeRow(table->currentRow());
    });
    // The wires, one a line: from, to, mm², colour.
    layout->addWidget(new QLabel(tr("Wires, one a line: from, to, cross-section (mm²), colour - as \"-Q1:2 -X1:4 1.5 BK\". Odd terminals "
                                    "are at a device's top, even ones at its bottom; a terminal block's 1 is its upper clamp, 2 its lower."),
                                 &dialog));
    auto* wires = new QPlainTextEdit(&dialog);
    wires->setMaximumHeight(120);
    {
        QStringList lines;
        if (!kept.empty()) {
            for (const auto& w : kept.front().wires) {
                lines << QString::fromStdString(w.from + " " + w.to + " " + w.section + " " + w.color);
            }
        }
        wires->setPlainText(lines.join(QLatin1Char('\n')));
    }
    layout->addWidget(wires);
    const auto spec = [&] {
        piping::PanelSpec panel;
        panel.name = nameBox->currentText().trimmed().toStdString();
        panel.enclosure = chosen();
        panel.reserve = reserve->value() / 100.0;
        for (const auto& p : kept) {
            if (p.name == panel.name) panel.at = p.at;
        }
        for (int r = 0; r < table->rowCount(); ++r) {
            piping::PanelDeviceEntry entry;
            entry.tag = table->item(r, 0) ? table->item(r, 0)->text().trimmed().toStdString() : std::string();
            entry.device["device"] = qobject_cast<QComboBox*>(table->cellWidget(r, 1))->currentData().toString().toStdString();
            entry.count = std::max(1, table->item(r, 2) ? table->item(r, 2)->text().toInt() : 1);
            const QString modules = table->item(r, 3) ? table->item(r, 3)->text().trimmed() : QString();
            if (!modules.isEmpty()) entry.device["modules"] = modules.toStdString();
            const QString product = qobject_cast<QComboBox*>(table->cellWidget(r, 4))->currentData().toString();
            if (!product.isEmpty()) entry.device["product"] = product.toStdString();
            panel.devices.push_back(entry);
        }
        for (const QString& line : wires->toPlainText().split(QLatin1Char('\n'))) {
            const QStringList f = line.simplified().split(QLatin1Char(' '), Qt::SkipEmptyParts);
            if (f.size() < 2) continue;
            piping::PanelWire wire;
            wire.from = f[0].toStdString();
            wire.to = f[1].toStdString();
            if (f.size() > 2) wire.section = f[2].toStdString();
            if (f.size() > 3) wire.color = f[3].toStdString();
            panel.wires.push_back(wire);
        }
        return panel;
    };
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, &dialog);
    QPushButton* lay = buttons->addButton(tr("Lay Out"), QDialogButtonBox::AcceptRole);
    QPushButton* plan32 = buttons->addButton(tr("Save for plan32..."), QDialogButtonBox::ActionRole);
    QPushButton* drawingButton = buttons->addButton(tr("Panel Drawing..."), QDialogButtonBox::ActionRole);
    lay->setDefault(true);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(plan32, &QPushButton::clicked, &dialog, [&] {
        const piping::PanelSpec panel = spec();
        const piping::PanelPlan plan = piping::planPanel(panel);
        if (!plan.plan.problems.empty()) {
            QMessageBox::warning(&dialog, tr("Panel Layout"), QString::fromStdString(plan.plan.problems.front()));
            return;
        }
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Save for plan32"), QString::fromStdString(panel.name) + QStringLiteral(".json"),
                                                          tr("plan32 panel (*.json)"));
        if (path.isEmpty()) return;
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) return;
        file.write(QByteArray::fromStdString(piping::panelPlan32(panel, plan)));
    });
    QString toOpen;
    connect(drawingButton, &QPushButton::clicked, &dialog, [&] {
        const piping::PanelSpec panel = spec();
        const piping::PanelPlan plan = piping::planPanel(panel);
        if (!plan.plan.problems.empty()) {
            QMessageBox::warning(&dialog, tr("Panel Layout"), QString::fromStdString(plan.plan.problems.front()));
            return;
        }
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Panel Drawing"),
                                                          (m_filePath.isEmpty() ? QDir::homePath() : QFileInfo(m_filePath).dir().path()) + QLatin1Char('/') +
                                                              QString::fromStdString(panel.name) + QStringLiteral(".ctrl3ddrw"),
                                                          tr("Drawings (*.ctrl3ddrw)"));
        if (path.isEmpty()) return;
        const auto drawing = piping::panelDrawing(panel, plan, tr("%1 - panel").arg(QString::fromStdString(panel.name)).toStdString());
        std::string error;
        if (!ctrl3d::io::save(drawing, path.toStdString(), error)) {
            QMessageBox::warning(&dialog, tr("Panel Drawing"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        if (!plan.warnings.empty()) QMessageBox::information(&dialog, tr("Panel Drawing"), QString::fromStdString(plan.warnings.front()));
        toOpen = path;
        dialog.reject();
    });
    dialog.resize(760, 760);
    if (dialog.exec() != QDialog::Accepted) {
        if (!toOpen.isEmpty()) openFile(toOpen);
        return;
    }
    const piping::PanelSpec panel = spec();
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto made = ctrl3d::io::makePanel(m_document, panel, folder.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!made) {
        QMessageBox::warning(this, tr("Panel Layout"), tr("The panel cannot be laid out:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    for (auto& component : made->components) {
        if (component.id == 0) component.fixed = true;
    }
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                  "Panel " + panel.name));
    refreshAll(true);
    QStringList used;
    for (std::size_t i = 0; i < made->plan.railUsed.size(); ++i) {
        used << QString::number(100.0 * made->plan.railUsed[i] / std::max(1.0, made->plan.railLength), 'f', 0) + QStringLiteral(" %");
    }
    if (!made->plan.warnings.empty()) QMessageBox::information(this, tr("Panel Layout"), QString::fromStdString(made->plan.warnings.front()));
    statusBar()->showMessage(tr("Panel %1 - devices: %2, rails: %3 (%4 taken).")
                                 .arg(QString::fromStdString(panel.name))
                                 .arg(made->plan.places.size())
                                 .arg(made->plan.rails)
                                 .arg(used.join(QStringLiteral(", "))),
                             10000);
}
