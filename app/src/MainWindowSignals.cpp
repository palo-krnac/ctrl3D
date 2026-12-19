// The signal bus window: every signal between the machine and its PLC, its addresses in each
// target, generated from the model and written for TIA Portal, PLCopen, ctrl32 and plan32.

#include "MainWindow.h"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <memory>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Signals.h"
#include "ctrl3d/io/SignalFiles.h"

namespace sg = ctrl3d::core::bus;

void MainWindow::signalBus() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Signal Bus"), tr("The signal bus belongs to an assembly: open one first."));
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Signal Bus"));
    dialog.resize(1180, 640);
    auto* layout = new QVBoxLayout(&dialog);
    auto* intro = new QLabel(tr("The signals between the machine and its PLC, as the PLC sees them: an input comes from the machine. Names, "
                                "comments and addresses can be changed here; From Model keeps them."),
                             &dialog);
    intro->setWordWrap(true);
    layout->addWidget(intro);
    const QStringList targetNames{QStringLiteral("SIMATIC (S7)"), QStringLiteral("CODESYS"), QStringLiteral("Modbus TCP"), QStringLiteral("OPC UA"),
                                  QStringLiteral("ctrl32")};
    auto* table = new QTableWidget(0, 5 + static_cast<int>(sg::targets().size()), &dialog);
    QStringList headings{tr("Name"), tr("Type"), tr("Direction"), tr("Source"), tr("Comment")};
    headings << targetNames;
    table->setHorizontalHeaderLabels(headings);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    table->horizontalHeader()->setStretchLastSection(false);
    table->setColumnWidth(0, 170);
    table->setColumnWidth(4, 300);
    table->verticalHeader()->hide();
    layout->addWidget(table, 1);
    auto* problems = new QLabel(&dialog);
    problems->setWordWrap(true);
    layout->addWidget(problems);

    auto bus = std::make_shared<sg::Bus>(ctrl3d::io::busOf(m_document));
    // The table from the bus, and back.
    const auto fill = [=, this] {
        table->setRowCount(0);
        for (const auto& s : bus->list) {
            const int r = table->rowCount();
            table->insertRow(r);
            table->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(s.name)));
            auto* type = new QComboBox(table);
            for (const char* t : {"BOOL", "BYTE", "WORD", "INT", "UINT", "DWORD", "DINT", "UDINT", "REAL"}) type->addItem(QString::fromLatin1(t));
            type->setCurrentText(QString::fromStdString(s.type));
            table->setCellWidget(r, 1, type);
            auto* dir = new QComboBox(table);
            dir->addItem(tr("Input"), QStringLiteral("input"));
            dir->addItem(tr("Output"), QStringLiteral("output"));
            dir->setCurrentIndex(s.direction == "output" ? 1 : 0);
            table->setCellWidget(r, 2, dir);
            auto* source = new QTableWidgetItem(QString::fromStdString(s.source) + (s.kept ? tr(" (no longer in the model)") : QString()));
            source->setFlags(source->flags() & ~Qt::ItemIsEditable);
            table->setItem(r, 3, source);
            table->setItem(r, 4, new QTableWidgetItem(QString::fromStdString(s.comment)));
            for (std::size_t t = 0; t < sg::targets().size(); ++t) {
                const auto a = s.address.find(sg::targets()[t]);
                table->setItem(r, 5 + static_cast<int>(t), new QTableWidgetItem(a == s.address.end() ? QString() : QString::fromStdString(a->second)));
            }
        }
        QStringList wrong;
        for (const auto& p : sg::check(*bus)) wrong << QString::fromStdString(p).toHtmlEscaped();
        problems->setText(wrong.isEmpty() ? tr("%1 signals, no clashes.").arg(bus->list.size())
                                          : QStringLiteral("<span style='color:#d33'>") + wrong.join(QStringLiteral("<br>")) + QStringLiteral("</span>"));
    };
    const auto read = [=] {
        sg::Bus out;
        for (int r = 0; r < table->rowCount(); ++r) {
            sg::Signal s;
            s.name = table->item(r, 0) ? table->item(r, 0)->text().trimmed().toStdString() : std::string();
            if (s.name.empty()) continue;
            s.type = static_cast<QComboBox*>(table->cellWidget(r, 1))->currentText().toStdString();
            s.direction = static_cast<QComboBox*>(table->cellWidget(r, 2))->currentData().toString().toStdString();
            if (r < static_cast<int>(bus->list.size())) s.source = bus->list[static_cast<std::size_t>(r)].source, s.kept = bus->list[static_cast<std::size_t>(r)].kept;
            s.comment = table->item(r, 4) ? table->item(r, 4)->text().toStdString() : std::string();
            for (std::size_t t = 0; t < sg::targets().size(); ++t) {
                const auto* item = table->item(r, 5 + static_cast<int>(t));
                if (item && !item->text().trimmed().isEmpty()) s.address[sg::targets()[t]] = item->text().trimmed().toStdString();
            }
            out.list.push_back(s);
        }
        *bus = out;
    };
    fill();

    auto* row = new QHBoxLayout;
    auto* fromModel = new QPushButton(tr("From Model"), &dialog);
    fromModel->setToolTip(tr("The signals of the sensors, drives (CiA 402 / PROFIdrive) and robots' programs; what was changed here stays"));
    auto* target = new QComboBox(&dialog);
    target->addItem(tr("All targets"), QString());
    for (std::size_t t = 0; t < sg::targets().size(); ++t) target->addItem(targetNames[static_cast<int>(t)], QString::fromStdString(sg::targets()[t]));
    auto* assign = new QPushButton(tr("Give Addresses"), &dialog);
    assign->setToolTip(tr("Addresses for the signals without one, after those given: bits packed, words on even bytes, inputs and outputs apart"));
    auto* add = new QPushButton(tr("Add"), &dialog);
    auto* remove = new QPushButton(tr("Delete"), &dialog);
    auto* importButton = new QPushButton(tr("Import..."), &dialog);
    auto* exportButton = new QPushButton(tr("Export..."), &dialog);
    for (QWidget* w : std::initializer_list<QWidget*>{fromModel, target, assign, add, remove}) row->addWidget(w);
    row->addStretch();
    row->addWidget(importButton);
    row->addWidget(exportButton);
    layout->addLayout(row);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    connect(fromModel, &QPushButton::clicked, &dialog, [=, this] {
        read();
        *bus = sg::merge(*bus, ctrl3d::io::modelSignals(m_document));
        fill();
    });
    connect(assign, &QPushButton::clicked, &dialog, [=] {
        read();
        const QString t = target->currentData().toString();
        for (const auto& name : sg::targets()) {
            if (t.isEmpty() || t == QString::fromStdString(name)) sg::assignAddresses(*bus, name);
        }
        fill();
    });
    connect(add, &QPushButton::clicked, &dialog, [=] {
        read();
        sg::Signal s;
        s.name = "Signal" + std::to_string(bus->list.size() + 1);
        s.source = "by hand";
        bus->list.push_back(s);
        fill();
        table->setCurrentCell(table->rowCount() - 1, 0);
    });
    connect(remove, &QPushButton::clicked, &dialog, [=] {
        const int r = table->currentRow();
        if (r < 0) return;
        read();
        if (r < static_cast<int>(bus->list.size())) bus->list.erase(bus->list.begin() + r);
        fill();
    });
    connect(importButton, &QPushButton::clicked, &dialog, [=, &dialog] {
        const QString path = QFileDialog::getOpenFileName(&dialog, tr("Import Signals"), QString(),
                                                          tr("Signal tables (*.xlsx *.xml *.csv);;TIA Portal tag table (*.xlsx);;PLCopen XML (*.xml);;CSV (*.csv)"));
        if (path.isEmpty()) return;
        std::string error;
        const auto in = ctrl3d::io::readBus(path.toStdString(), &error);
        if (!in) {
            QMessageBox::warning(&dialog, tr("Import Signals"), QString::fromStdString(error));
            return;
        }
        read();
        for (const auto& s : in->list) {
            auto it = std::find_if(bus->list.begin(), bus->list.end(), [&](const sg::Signal& x) { return x.name == s.name; });
            if (it == bus->list.end()) {
                bus->list.push_back(s);
            } else {
                for (const auto& [t, a] : s.address) it->address[t] = a;
                if (!s.comment.empty()) it->comment = s.comment;
                it->type = s.type;
            }
        }
        fill();
    });
    connect(exportButton, &QPushButton::clicked, &dialog, [=, &dialog] {
        read();
        QString filter;
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export Signals"), QStringLiteral("signals.xlsx"),
                                                          tr("TIA Portal tag table (*.xlsx);;PLCopen XML (*.xml);;ctrl32 project for virtual commissioning (*.yaml);;ctrl32 I/O list (*.json);;plan32 signals (*.json);;CSV (*.csv)"),
                                                          &filter);
        if (path.isEmpty()) return;
        const std::string format = filter.startsWith(QStringLiteral("TIA")) ? "tia"
                                   : filter.startsWith(QStringLiteral("PLCopen")) ? "plcopen"
                                   : filter.startsWith(QStringLiteral("ctrl32 project")) ? "ctrl32-project"
                                   : filter.startsWith(QStringLiteral("ctrl32")) ? "ctrl32"
                                   : filter.startsWith(QStringLiteral("plan32")) ? "plan32"
                                                                                  : std::string();
        std::string error;
        if (!ctrl3d::io::writeBus(*bus, path.toStdString(), format, &error)) QMessageBox::warning(&dialog, tr("Export Signals"), QString::fromStdString(error));
        else statusBar()->showMessage(tr("Signals written: %1").arg(QFileInfo(path).fileName()), 6000);
    });
    if (dialog.exec() != QDialog::Accepted) return;
    read();
    auto properties = m_document.properties();
    properties[sg::kBusProperty] = sg::busText(*bus);
    execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Signal bus"));
}
