// Evaluate > Clashes: routes, ducts, trays, racks, platforms, panels and equipment that run into
// each other or stand closer than a clearance.
#include "MainWindow.h"

#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include "ctrl3d/geom/AssemblyModel.h"

void MainWindow::showClashes() {
    if (!isAssembly()) {
        statusBar()->showMessage(tr("Clashes are checked in an assembly."), 5000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Clashes"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    auto* clearance = new QDoubleSpinBox(&dialog);
    clearance->setRange(0.0, 1000.0);
    clearance->setDecimals(0);
    clearance->setSuffix(QStringLiteral(" mm"));
    clearance->setValue(50.0);
    form->addRow(tr("Clearance:"), clearance);
    layout->addLayout(form);
    layout->addWidget(new QLabel(tr("Components of different routes, racks, panels or pieces of equipment that run into each other "
                                    "(red) or stand closer than the clearance, measured between their outer boxes along the axes. "
                                    "Touching ones - a flange on its nozzle, a pipe on its rack - are left out. Click a row to show "
                                    "the pair."),
                                 &dialog));
    auto* table = new QTableWidget(0, 3, &dialog);
    table->setHorizontalHeaderLabels({tr("Component"), tr("Component"), tr("Gap (mm)")});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    layout->addWidget(table);
    auto* summary = new QLabel(&dialog);
    layout->addWidget(summary);
    std::vector<ctrl3d::geom::Clash> found;
    const auto check = [&] {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto built = m_assemblyBuilder->build(m_document);
        found = ctrl3d::geom::findClashes(m_document, built, clearance->value());
        QApplication::restoreOverrideCursor();
        table->setRowCount(0);
        int hard = 0;
        std::vector<ctrl3d::geom::CollisionPair> pairs;
        for (const auto& clash : found) {
            const int row = table->rowCount();
            table->insertRow(row);
            table->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(clash.nameA)));
            table->setItem(row, 1, new QTableWidgetItem(QString::fromStdString(clash.nameB)));
            auto* gap = new QTableWidgetItem(clash.gap < 0.0 ? tr("runs in") : QString::number(clash.gap, 'f', 0));
            if (clash.gap < 0.0) {
                gap->setForeground(QColor(0xE0, 0x30, 0x30));
                ++hard;
                pairs.push_back({clash.a, clash.b});
            }
            table->setItem(row, 2, gap);
        }
        summary->setText(tr("Running into each other: %1, closer than the clearance: %2.").arg(hard).arg(static_cast<int>(found.size()) - hard));
        showCollisions(pairs);
    };
    connect(table, &QTableWidget::currentCellChanged, &dialog, [&](int row) {
        if (row < 0 || row >= static_cast<int>(found.size())) return;
        showCollisions({{found[static_cast<std::size_t>(row)].a, found[static_cast<std::size_t>(row)].b}});
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QPushButton* again = buttons->addButton(tr("Check"), QDialogButtonBox::ActionRole);
    connect(again, &QPushButton::clicked, &dialog, check);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.resize(820, 520);
    check();
    dialog.exec();
}
