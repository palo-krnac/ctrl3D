#include "NestDialog.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>

#include <cmath>
#include <map>

#include "DrawingWidget.h"
#include "Icons.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/Nesting.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Dxf.h"

namespace {

enum PartColumn { Name, Quantity, Rotate, Mirror, Thickness, Material, PartColumns };
enum StockColumn { Width, Height, Count, StockColumns };

// The usual stock sizes of sheet in Europe, mm.
const std::vector<std::array<int, 2>>& usualSheets() {
    static const std::vector<std::array<int, 2>> sizes{{3000, 1500}, {2500, 1250}, {2000, 1000}, {4000, 2000}, {6000, 2000}, {1250, 2500}};
    return sizes;
}

QDoubleSpinBox* millimetres(double value, QWidget* parent, double top = 100.0) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(0.0, top);
    spin->setDecimals(1);
    spin->setSuffix(QStringLiteral(" mm"));
    spin->setValue(value);
    return spin;
}

}  // namespace

NestDialog::NestDialog(ctrl3d::geom::Kernel& kernel, QWidget* parent) : QDialog(parent), m_kernel(kernel) {
    setWindowTitle(tr("Nesting for Laser and Plasma"));
    resize(1280, 820);
    auto* layout = new QHBoxLayout(this);
    auto* splitter = new QSplitter(Qt::Horizontal, this);
    layout->addWidget(splitter);

    auto* left = new QWidget(splitter);
    auto* column = new QVBoxLayout(left);
    column->setContentsMargins(0, 0, 0, 0);

    // The parts.
    auto* partsBox = new QGroupBox(tr("Parts"), left);
    auto* partsLayout = new QVBoxLayout(partsBox);
    m_parts = new QTableWidget(0, PartColumns, partsBox);
    m_parts->setHorizontalHeaderLabels({tr("Part"), tr("Pieces"), tr("Turn"), tr("Flip"), tr("Thickness"), tr("Material")});
    m_parts->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_parts->horizontalHeader()->setSectionResizeMode(Name, QHeaderView::Stretch);
    m_parts->verticalHeader()->hide();
    m_parts->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_parts->setToolTip(tr("Turn: the part may be turned as the job allows. Flip: it may be laid face down "
                           "(only where both faces of the sheet are alike)."));
    partsLayout->addWidget(m_parts);
    auto* partButtons = new QHBoxLayout;
    auto* add = new QPushButton(Icons::get("file-plus"), tr("Add Parts…"), partsBox);
    auto* remove = new QPushButton(Icons::get("trash"), tr("Remove"), partsBox);
    partButtons->addWidget(add);
    partButtons->addWidget(remove);
    partButtons->addStretch(1);
    partsLayout->addLayout(partButtons);
    column->addWidget(partsBox, 3);
    connect(add, &QPushButton::clicked, this, &NestDialog::addFiles);
    connect(remove, &QPushButton::clicked, this, [this] {
        const int row = m_parts->currentRow();
        if (row >= 0 && row < static_cast<int>(m_entries.size())) {
            m_parts->removeRow(row);
            m_entries.erase(m_entries.begin() + row);
        }
    });

    // The sheets in stock.
    auto* stockBox = new QGroupBox(tr("Sheets in stock"), left);
    auto* stockLayout = new QVBoxLayout(stockBox);
    m_stock = new QTableWidget(0, StockColumns, stockBox);
    m_stock->setHorizontalHeaderLabels({tr("Length"), tr("Width"), tr("Pieces")});
    m_stock->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    m_stock->verticalHeader()->hide();
    m_stock->setToolTip(tr("Used in this order; pieces 0: as many as needed. The length lies along x: the rest "
                           "of the last sheet is left at its right end, in one piece."));
    stockLayout->addWidget(m_stock);
    auto* stockButtons = new QHBoxLayout;
    auto* sizes = new QComboBox(stockBox);
    sizes->addItem(tr("Add a sheet…"));
    for (const auto& size : usualSheets()) {
        sizes->addItem(QStringLiteral("%1 × %2").arg(size[0]).arg(size[1]));
    }
    sizes->addItem(tr("Of my own size"));
    auto* removeStock = new QPushButton(Icons::get("trash"), tr("Remove"), stockBox);
    stockButtons->addWidget(sizes, 1);
    stockButtons->addWidget(removeStock);
    stockLayout->addLayout(stockButtons);
    column->addWidget(stockBox, 2);
    connect(sizes, &QComboBox::activated, this, [this, sizes](int index) {
        if (index >= 1 && index <= static_cast<int>(usualSheets().size())) {
            addStock(usualSheets()[static_cast<std::size_t>(index - 1)][0], usualSheets()[static_cast<std::size_t>(index - 1)][1], 0);
        } else if (index > static_cast<int>(usualSheets().size())) {
            addStock(1000.0, 1000.0, 0);
        }
        sizes->setCurrentIndex(0);
    });
    connect(removeStock, &QPushButton::clicked, this, [this] {
        if (m_stock->currentRow() >= 0) {
            m_stock->removeRow(m_stock->currentRow());
        }
    });

    // How.
    auto* howBox = new QGroupBox(tr("Cutting"), left);
    auto* form = new QFormLayout(howBox);
    m_process = new QComboBox(howBox);
    m_process->addItem(tr("Laser"));
    m_process->addItem(tr("Plasma"));
    m_process->addItem(tr("Water jet"));
    m_process->addItem(tr("Of my own"));
    form->addRow(tr("Machine:"), m_process);
    m_gap = millimetres(3.0, howBox);
    m_gap->setToolTip(tr("Between two parts: the kerf and the bridge of sheet the machine needs between cuts."));
    form->addRow(tr("Gap between parts:"), m_gap);
    m_margin = millimetres(10.0, howBox);
    form->addRow(tr("Margin to the edge:"), m_margin);
    m_turns = new QComboBox(howBox);
    m_turns->addItem(tr("Never (as drawn)"), 1);
    m_turns->addItem(tr("Upside down (180°)"), 2);
    m_turns->addItem(tr("Every quarter turn (90°)"), 4);
    m_turns->addItem(tr("Every 45°"), 8);
    m_turns->addItem(tr("Every 15°"), 24);
    m_turns->addItem(tr("Every 5°"), 72);
    m_turns->setToolTip(tr("Finer turns fit odd shapes closer and take longer. Sheet with a grain (brushed) "
                           "is turned upside down at most."));
    form->addRow(tr("Turn parts:"), m_turns);
    m_seconds = new QDoubleSpinBox(howBox);
    m_seconds->setRange(0.0, 120.0);
    m_seconds->setDecimals(0);
    m_seconds->setSuffix(tr(" s"));
    m_seconds->setToolTip(tr("How long to try other orders of the parts for a better layout."));
    form->addRow(tr("Look for better:"), m_seconds);
    m_labels = new QCheckBox(tr("Part names in the DXF (layer LABEL)"), howBox);
    form->addRow(m_labels);
    column->addWidget(howBox);
    connect(m_process, &QComboBox::activated, this, [this](int index) {
        // What the machines usually need: a laser's kerf is a few tenths, a plasma's a couple of mm.
        const double gaps[] = {3.0, 8.0, 4.0};
        const double margins[] = {10.0, 15.0, 10.0};
        if (index >= 0 && index < 3) {
            m_gap->setValue(gaps[index]);
            m_margin->setValue(margins[index]);
        }
    });

    auto* nestButton = new QPushButton(Icons::get("nesting"), tr("Nest"), left);
    nestButton->setDefault(true);
    column->addWidget(nestButton);
    connect(nestButton, &QPushButton::clicked, this, &NestDialog::run);

    // The result.
    auto* right = new QWidget(splitter);
    auto* rightColumn = new QVBoxLayout(right);
    rightColumn->setContentsMargins(0, 0, 0, 0);
    m_view = new DrawingWidget(right);
    rightColumn->addWidget(m_view, 1);
    m_summary = new QLabel(tr("Add the parts, choose the sheets and click Nest."), right);
    m_summary->setWordWrap(true);
    m_summary->setTextInteractionFlags(Qt::TextSelectableByMouse);
    rightColumn->addWidget(m_summary);
    auto* outputs = new QHBoxLayout;
    m_dxf = new QPushButton(Icons::get("file-export"), tr("Save DXF for the Machine…"), right);
    m_pdf = new QPushButton(Icons::get("printer"), tr("Save PDF of the Layout…"), right);
    auto* close = new QPushButton(tr("Close"), right);
    m_dxf->setEnabled(false);
    m_pdf->setEnabled(false);
    outputs->addWidget(m_dxf);
    outputs->addWidget(m_pdf);
    outputs->addStretch(1);
    outputs->addWidget(close);
    rightColumn->addLayout(outputs);
    connect(m_dxf, &QPushButton::clicked, this, &NestDialog::saveDxf);
    connect(m_pdf, &QPushButton::clicked, this, &NestDialog::savePdf);
    connect(close, &QPushButton::clicked, this, &QDialog::accept);
    connect(m_view, &DrawingWidget::sheetChosen, this, &NestDialog::showSheet);
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    left->setMinimumWidth(500);
    splitter->setSizes({540, 740});

    // What was used last time.
    QSettings store;
    m_process->setCurrentIndex(store.value("nesting/process", 0).toInt());
    m_gap->setValue(store.value("nesting/gap", 3.0).toDouble());
    m_margin->setValue(store.value("nesting/margin", 10.0).toDouble());
    m_turns->setCurrentIndex(std::max(0, m_turns->findData(store.value("nesting/turns", 4).toInt())));
    m_seconds->setValue(store.value("nesting/seconds", 3.0).toDouble());
    m_labels->setChecked(store.value("nesting/labels", true).toBool());
    const QStringList sheets = store.value("nesting/sheets", QStringLiteral("3000x1500x0")).toString().split(QLatin1Char(';'));
    for (const QString& sheet : sheets) {
        const QStringList size = sheet.split(QLatin1Char('x'));
        if (size.size() == 3) {
            addStock(size[0].toDouble(), size[1].toDouble(), size[2].toInt());
        }
    }
}

void NestDialog::remember() const {
    QSettings store;
    store.setValue("nesting/process", m_process->currentIndex());
    store.setValue("nesting/gap", m_gap->value());
    store.setValue("nesting/margin", m_margin->value());
    store.setValue("nesting/turns", m_turns->currentData().toInt());
    store.setValue("nesting/seconds", m_seconds->value());
    store.setValue("nesting/labels", m_labels->isChecked());
    QStringList sheets;
    for (const auto& kind : stock()) {
        sheets << QStringLiteral("%1x%2x%3").arg(kind.width).arg(kind.height).arg(kind.count);
    }
    store.setValue("nesting/sheets", sheets.join(QLatin1Char(';')));
}

void NestDialog::addStock(double width, double height, int count) {
    const int row = m_stock->rowCount();
    m_stock->insertRow(row);
    auto* w = millimetres(width, m_stock, 20000.0);
    auto* h = millimetres(height, m_stock, 20000.0);
    auto* n = new QSpinBox(m_stock);
    n->setRange(0, 9999);
    n->setValue(count);
    n->setSpecialValueText(tr("any"));
    m_stock->setCellWidget(row, Width, w);
    m_stock->setCellWidget(row, Height, h);
    m_stock->setCellWidget(row, Count, n);
}

std::vector<ctrl3d::core::NestStock> NestDialog::stock() const {
    std::vector<ctrl3d::core::NestStock> out;
    for (int row = 0; row < m_stock->rowCount(); ++row) {
        ctrl3d::core::NestStock kind;
        kind.width = static_cast<QDoubleSpinBox*>(m_stock->cellWidget(row, Width))->value();
        kind.height = static_cast<QDoubleSpinBox*>(m_stock->cellWidget(row, Height))->value();
        kind.count = static_cast<QSpinBox*>(m_stock->cellWidget(row, Count))->value();
        kind.name = QStringLiteral("%1 × %2").arg(kind.width).arg(kind.height).toStdString();
        if (kind.width > 0.0 && kind.height > 0.0) {
            out.push_back(kind);
        }
    }
    return out;
}

void NestDialog::addFiles() {
    const QStringList paths = QFileDialog::getOpenFileNames(this, tr("Parts to Nest"), QString(), tr("ctrl3CAD parts (*.ctrl3d)"));
    for (const QString& path : paths) {
        addPart(path);
    }
}

void NestDialog::addPart(const QString& path) {
    for (std::size_t i = 0; i < m_entries.size(); ++i) {
        if (QFileInfo(m_entries[i].path) == QFileInfo(path)) {
            auto* count = static_cast<QSpinBox*>(m_parts->cellWidget(static_cast<int>(i), Quantity));
            count->setValue(count->value() + 1);
            return;
        }
    }
    ctrl3d::core::Document document;
    std::string error;
    if (!ctrl3d::io::load(path.toStdString(), document, error)) {
        QMessageBox::warning(this, tr("Nesting"), tr("%1 could not be read:\n%2").arg(path, QString::fromStdString(error)));
        return;
    }
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const ctrl3d::geom::NestSource source =
        ctrl3d::geom::nestSourceOf(m_kernel, document, QFileInfo(path).completeBaseName().toStdString());
    QApplication::restoreOverrideCursor();
    if (!source.error.empty()) {
        QMessageBox::warning(this, tr("Nesting"),
                             tr("%1 has no flat sheet to cut: %2").arg(QFileInfo(path).fileName(), QString::fromStdString(source.error)));
        return;
    }
    Entry entry;
    entry.path = path;
    entry.part = source.part;
    entry.thickness = source.thickness;
    entry.material = QString::fromStdString(source.material);
    const int row = m_parts->rowCount();
    m_parts->insertRow(row);
    auto* name = new QTableWidgetItem(QString::fromStdString(source.part.name));
    name->setToolTip(path);
    name->setFlags(name->flags() & ~Qt::ItemIsEditable);
    m_parts->setItem(row, Name, name);
    auto* count = new QSpinBox(m_parts);
    count->setRange(0, 99999);
    count->setValue(1);
    m_parts->setCellWidget(row, Quantity, count);
    for (const int c : {static_cast<int>(Rotate), static_cast<int>(Mirror)}) {
        auto* check = new QTableWidgetItem;
        check->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
        check->setCheckState(c == Rotate ? Qt::Checked : Qt::Unchecked);
        m_parts->setItem(row, c, check);
    }
    auto* thickness = new QTableWidgetItem(entry.thickness > 0.0 ? QStringLiteral("%1 mm").arg(entry.thickness) : QStringLiteral("–"));
    thickness->setFlags(thickness->flags() & ~Qt::ItemIsEditable);
    m_parts->setItem(row, Thickness, thickness);
    auto* material = new QTableWidgetItem(entry.material);
    material->setFlags(material->flags() & ~Qt::ItemIsEditable);
    m_parts->setItem(row, Material, material);
    m_parts->resizeColumnToContents(Quantity);
    m_entries.push_back(std::move(entry));
}

void NestDialog::run() {
    remember();
    std::vector<ctrl3d::core::NestPart> parts;
    QStringList mixed;
    double thickness = 0.0;
    QString material;
    for (std::size_t i = 0; i < m_entries.size(); ++i) {
        ctrl3d::core::NestPart part = m_entries[i].part;
        const int row = static_cast<int>(i);
        part.quantity = static_cast<QSpinBox*>(m_parts->cellWidget(row, Quantity))->value();
        part.rotate = m_parts->item(row, Rotate)->checkState() == Qt::Checked;
        part.mirror = m_parts->item(row, Mirror)->checkState() == Qt::Checked;
        if (part.quantity <= 0) {
            continue;
        }
        if (m_entries[i].thickness > 0.0) {
            if (thickness > 0.0 && std::abs(thickness - m_entries[i].thickness) > 1e-6) {
                mixed << tr("%1 is %2 mm thick").arg(QString::fromStdString(part.name)).arg(m_entries[i].thickness);
            }
            thickness = thickness > 0.0 ? thickness : m_entries[i].thickness;
        }
        if (!m_entries[i].material.isEmpty()) {
            if (!material.isEmpty() && material != m_entries[i].material) {
                mixed << tr("%1 is of %2").arg(QString::fromStdString(part.name), m_entries[i].material);
            }
            material = material.isEmpty() ? m_entries[i].material : material;
        }
        parts.push_back(std::move(part));
    }
    const std::vector<ctrl3d::core::NestStock> sheets = stock();
    if (parts.empty() || sheets.empty()) {
        m_summary->setText(tr("Add at least one part and one sheet."));
        return;
    }
    if (!mixed.isEmpty()) {
        const auto answer = QMessageBox::question(
            this, tr("Nesting"),
            tr("The parts are not all of one sheet (%1). Nest them on one sheet anyway?").arg(mixed.join(QStringLiteral(", "))));
        if (answer != QMessageBox::Yes) {
            return;
        }
    }
    ctrl3d::core::NestSettings settings;
    settings.gap = m_gap->value();
    settings.margin = m_margin->value();
    settings.turns = m_turns->currentData().toInt();
    settings.seconds = m_seconds->value();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    m_summary->setText(tr("Nesting…"));
    m_summary->repaint();
    m_result = ctrl3d::core::nest(parts, sheets, settings);
    QApplication::restoreOverrideCursor();
    m_nested = std::move(parts);
    m_nestedStock = sheets;
    m_done = !m_result.sheets.empty();
    m_dxf->setEnabled(m_done);
    m_pdf->setEnabled(m_done);

    QString text = tr("%n sheet(s), %1 % of the sheet used", nullptr, static_cast<int>(m_result.sheets.size()))
                       .arg(m_result.utilisation * 100.0, 0, 'f', 1);
    if (!m_result.sheets.empty()) {
        const auto& last = m_result.sheets.back();
        const auto& kind = m_nestedStock[last.stock];
        // How full the sheet is as far as it is used: what is left is a remnant to keep.
        const double used = last.usedLength > 0.0 ? last.partArea / (last.usedLength * kind.height) : 0.0;
        text += QStringLiteral(" · ") + tr("the last one to %1 mm of its length (%2 % full there), %3 × %4 mm left")
                                            .arg(last.usedLength, 0, 'f', 0)
                                            .arg(used * 100.0, 0, 'f', 0)
                                            .arg(kind.width - last.usedLength, 0, 'f', 0)
                                            .arg(kind.height, 0, 'f', 0);
    }
    text += QStringLiteral(" · ") + tr("cut %1 m, %2 pierces").arg(m_result.cutLength / 1000.0, 0, 'f', 2).arg(m_result.pierces);
    if (thickness > 0.0 && !material.isEmpty()) {
        text += QStringLiteral(" · ") + tr("%1, %2 mm").arg(material).arg(thickness);
    }
    if (!m_result.unplaced.empty()) {
        std::map<std::string, int> left;
        for (const std::size_t part : m_result.unplaced) {
            ++left[m_nested[part].name];
        }
        QStringList names;
        for (const auto& [name, count] : left) {
            names << QStringLiteral("%1 × %2").arg(count).arg(QString::fromStdString(name));
        }
        text += QStringLiteral("<br><b>") + tr("Left over (no sheet fits them): %1").arg(names.join(QStringLiteral(", "))) +
                QStringLiteral("</b>");
    }
    m_summary->setText(text);
    QStringList names;
    for (std::size_t i = 0; i < m_result.sheets.size(); ++i) {
        names << QStringLiteral("%1 · %2 %").arg(i + 1).arg(m_result.sheets[i].utilisation * 100.0, 0, 'f', 0);
    }
    m_view->setSheetNames(names, 0, false);
    showSheet(0);
}

void NestDialog::showSheet(int index) {
    if (!m_done || index < 0 || index >= static_cast<int>(m_result.sheets.size())) {
        m_view->setSheet({}, {}, 0);
        return;
    }
    const auto& sheet = m_result.sheets[static_cast<std::size_t>(index)];
    const QString caption = tr("%1 / %2   %3   %4 parts   %5 %")
                                .arg(index + 1)
                                .arg(m_result.sheets.size())
                                .arg(QString::fromStdString(m_nestedStock[sheet.stock].name))
                                .arg(sheet.placements.size())
                                .arg(sheet.utilisation * 100.0, 0, 'f', 1);
    m_view->setSheet(ctrl3d::geom::nestedSheetPicture(m_nested, m_result, static_cast<std::size_t>(index), m_nestedStock,
                                                      caption.toStdString()),
                     {}, index);
}

void NestDialog::saveDxf() {
    if (!m_done) {
        return;
    }
    QString base = QFileDialog::getSaveFileName(this, tr("Save DXF for the Machine"), tr("nest"), tr("DXF (*.dxf)"));
    if (base.isEmpty()) {
        return;
    }
    if (base.endsWith(QStringLiteral(".dxf"), Qt::CaseInsensitive)) {
        base.chop(4);
    }
    QStringList written;
    for (std::size_t i = 0; i < m_result.sheets.size(); ++i) {
        const QString path = m_result.sheets.size() == 1 ? base + QStringLiteral(".dxf")
                                                         : QStringLiteral("%1_%2.dxf").arg(base).arg(i + 1);
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly)) {
            QMessageBox::warning(this, tr("Nesting"), tr("%1 could not be written.").arg(path));
            return;
        }
        const auto& sheet = m_result.sheets[i];
        file.write(QByteArray::fromStdString(
            ctrl3d::io::nestedDxfText(m_nested, sheet, m_nestedStock[sheet.stock], m_labels->isChecked())));
        written << QFileInfo(path).fileName();
    }
    m_summary->setText(m_summary->text() + QStringLiteral("<br>") + tr("Written: %1").arg(written.join(QStringLiteral(", "))));
}

void NestDialog::savePdf() {
    if (!m_done) {
        return;
    }
    QString path = QFileDialog::getSaveFileName(this, tr("Save PDF of the Layout"), tr("nest.pdf"), tr("PDF (*.pdf)"));
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QStringLiteral(".pdf"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".pdf");
    }
    std::vector<ctrl3d::geom::SheetPicture> pictures;
    for (std::size_t i = 0; i < m_result.sheets.size(); ++i) {
        const auto& sheet = m_result.sheets[i];
        const QString caption = tr("%1 / %2   %3   %4 parts   %5 %")
                                    .arg(i + 1)
                                    .arg(m_result.sheets.size())
                                    .arg(QString::fromStdString(m_nestedStock[sheet.stock].name))
                                    .arg(sheet.placements.size())
                                    .arg(sheet.utilisation * 100.0, 0, 'f', 1);
        pictures.push_back(ctrl3d::geom::nestedSheetPicture(m_nested, m_result, i, m_nestedStock, caption.toStdString()));
    }
    std::string error;
    if (!ctrl3d::geom::writeDrawing(pictures, path.toStdString(), error)) {
        QMessageBox::warning(this, tr("Nesting"), tr("The file could not be written:\n%1").arg(QString::fromStdString(error)));
    }
}
