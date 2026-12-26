// Welded frames: end caps and gussets, and what the frame is made of: its bill, how the bars are
// cut out of the lengths they are sold in, the welds, and the frame as an assembly of its parts.

#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "Units.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/Weldment.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Xlsx.h"

namespace core = ctrl3d::core;
namespace geom = ctrl3d::geom;
using core::FeatureType;

namespace {

double given(const std::map<std::string, double>& params, const char* key, double fallback) {
    const auto found = params.find(key);
    return found == params.end() ? fallback : found->second;
}

LengthSpin* lengthBox(QWidget* parent, double value, double least = 0.0) {
    auto* box = new LengthSpin(parent);
    box->setRange(least, 10000.0);
    box->setValue(value);
    return box;
}

void okCancel(QDialog& dialog, QFormLayout* form) {
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
}

QString one(double value, int decimals = 1) { return QLocale().toString(value, 'f', decimals); }

// The bars bought, each with the pieces cut out of it drawn to scale.
class CuttingView : public QWidget {
public:
    explicit CuttingView(QWidget* parent) : QWidget(parent) {}
    void show(std::vector<geom::WeldCutting> cutting, std::vector<QString> heads) {
        m_cutting = std::move(cutting), m_heads = std::move(heads);
        int high = 8;
        for (const geom::WeldCutting& each : m_cutting) high += 30 + static_cast<int>(each.bars.size()) * 34;
        setMinimumHeight(high);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        double longest = 1.0;
        for (const geom::WeldCutting& each : m_cutting)
            for (const core::BarStock& bar : each.bars) longest = std::max(longest, bar.length);
        const double wide = width() - 16.0;
        int y = 8;
        for (std::size_t i = 0; i < m_cutting.size(); ++i) {
            p.setPen(palette().color(QPalette::Text));
            QFont bold = font();
            bold.setBold(true);
            p.setFont(bold);
            p.drawText(QRectF(8, y, wide, 22), Qt::AlignVCenter, m_heads[i]);
            p.setFont(font());
            y += 26;
            for (const core::BarStock& bar : m_cutting[i].bars) {
                double x = 8.0;
                p.setPen(QPen(palette().color(QPalette::Mid), 1.0));
                p.setBrush(Qt::NoBrush);
                p.drawRect(QRectF(8.0, y, wide * bar.length / longest, 26.0));
                for (const auto& [name, length] : bar.cuts) {
                    const QRectF box(x, y, wide * length / longest, 26.0);
                    p.setBrush(palette().color(QPalette::Button));
                    p.setPen(QPen(palette().color(QPalette::Text), 1.0));
                    p.drawRect(box);
                    const QString number = QString::fromStdString(name).section(QLatin1Char(' '), 0, 0);
                    const QString full = number + QStringLiteral(": ") + Units::format(length);
                    p.drawText(box, Qt::AlignCenter, p.fontMetrics().horizontalAdvance(full) + 6 < box.width() ? full : p.fontMetrics().horizontalAdvance(number) + 2 < box.width() ? number : QString());
                    x += box.width() + wide * 3.0 / longest;
                }
                const QRectF rest(x, y, 8.0 + wide * bar.length / longest - x, 26.0);
                const QString left = Units::format(bar.rest);
                if (rest.width() > p.fontMetrics().horizontalAdvance(left) + 6) {
                    p.setPen(palette().color(QPalette::Mid));
                    p.drawText(rest, Qt::AlignCenter, left);
                }
                y += 34;
            }
            y += 4;
        }
    }

private:
    std::vector<geom::WeldCutting> m_cutting;
    std::vector<QString> m_heads;
};

QTableWidget* tableOf(QWidget* parent, const QStringList& heads) {
    auto* table = new QTableWidget(0, static_cast<int>(heads.size()), parent);
    table->setHorizontalHeaderLabels(heads);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->verticalHeader()->setVisible(false);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table->horizontalHeader()->setStretchLastSection(true);
    return table;
}
void rowOf(QTableWidget* table, const QStringList& cells) {
    const int row = table->rowCount();
    table->insertRow(row);
    for (int i = 0; i < cells.size(); ++i) table->setItem(row, i, new QTableWidgetItem(cells[i]));
}

}  // namespace

bool MainWindow::askEndCap(std::map<std::string, double>& params) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("End Cap"));
    auto* form = new QFormLayout(&dialog);
    auto* thickness = lengthBox(&dialog, given(params, geom::kParamThickness, 3.0), 0.01);
    form->addRow(tr("Thickness:"), thickness);
    auto* position = new QComboBox(&dialog);
    position->addItems({tr("On the end of the bar"), tr("Flush: the bar is cut shorter"), tr("Inside the hollow bar")});
    position->setCurrentIndex(std::clamp(static_cast<int>(std::lround(given(params, geom::kParamPosition, 0.0))), 0, 2));
    form->addRow(tr("Position:"), position);
    auto* inset = lengthBox(&dialog, given(params, geom::kParamInset, 0.0));
    auto* insetLabel = new QLabel(&dialog);
    form->addRow(insetLabel, inset);
    auto* setback = lengthBox(&dialog, given(params, geom::kParamSetback, 3.0));
    form->addRow(tr("Set back from the end:"), setback);
    const auto refresh = [=] {
        const bool inside = position->currentIndex() == 2;
        insetLabel->setText(inside ? tr("Play around it:") : tr("Edge inside the outline by:"));
        setback->setEnabled(inside);
    };
    connect(position, &QComboBox::currentIndexChanged, &dialog, refresh);
    refresh();
    okCancel(dialog, form);
    if (dialog.exec() != QDialog::Accepted) return false;
    params[geom::kParamThickness] = thickness->value();
    params[geom::kParamPosition] = position->currentIndex();
    params[geom::kParamInset] = inset->value();
    params[geom::kParamSetback] = setback->value();
    return true;
}

bool MainWindow::askGusset(std::map<std::string, double>& params) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Gusset"));
    auto* form = new QFormLayout(&dialog);
    auto* thickness = lengthBox(&dialog, given(params, geom::kParamThickness, 5.0), 0.01);
    form->addRow(tr("Thickness:"), thickness);
    auto* first = lengthBox(&dialog, given(params, geom::kParamLeg1, 80.0), 0.01);
    form->addRow(tr("Along the first face:"), first);
    auto* second = lengthBox(&dialog, given(params, geom::kParamLeg2, given(params, geom::kParamLeg1, 80.0)), 0.01);
    form->addRow(tr("Along the second face:"), second);
    auto* toe = lengthBox(&dialog, given(params, geom::kParamToe, 10.0));
    form->addRow(tr("Height of its ends:"), toe);
    auto* notch = lengthBox(&dialog, given(params, geom::kParamNotch, 8.0));
    form->addRow(tr("Cut off in the corner (for the weld):"), notch);
    auto* offset = lengthBox(&dialog, 0.0);
    offset->setRange(-10000.0, 10000.0);
    offset->setValue(given(params, geom::kParamOffset, 0.0));
    form->addRow(tr("From the middle of the corner:"), offset);
    auto* count = new QSpinBox(&dialog);
    count->setRange(1, 100);
    count->setValue(static_cast<int>(std::lround(given(params, geom::kParamCount, 1.0))));
    form->addRow(tr("How many:"), count);
    auto* spacing = lengthBox(&dialog, given(params, geom::kParamSpacing, 20.0));
    form->addRow(tr("Spacing:"), spacing);
    spacing->setEnabled(count->value() > 1);
    connect(count, &QSpinBox::valueChanged, spacing, [spacing](int n) { spacing->setEnabled(n > 1); });
    okCancel(dialog, form);
    if (dialog.exec() != QDialog::Accepted) return false;
    params[geom::kParamThickness] = thickness->value();
    params[geom::kParamLeg1] = first->value();
    params[geom::kParamLeg2] = second->value();
    params[geom::kParamToe] = toe->value();
    params[geom::kParamNotch] = notch->value();
    params[geom::kParamOffset] = offset->value();
    params[geom::kParamCount] = count->value();
    params[geom::kParamSpacing] = spacing->value();
    return true;
}

void MainWindow::addWeldPlate(bool gusset) {
    if (isAssembly()) return;
    const std::vector<int> faces = m_viewport->selectedFaces();
    if (gusset ? faces.size() != 2 : faces.empty()) {
        statusBar()->showMessage(gusset ? tr("Select the two flat faces that meet in the corner (the second one with Shift).")
                                        : tr("Select the end faces of the bars to close (more of them with Shift)."), 9000);
        return;
    }
    std::map<std::string, double> params;
    if (!(gusset ? askGusset(params) : askEndCap(params))) return;
    auto command = std::make_unique<core::AddFeatureCommand>(gusset ? FeatureType::Gusset : FeatureType::EndCap, "", std::move(params));
    command->setFaces(faces);
    core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) selectFeature(added->featureId(), false);
}

// What the frame is made of.
void MainWindow::showCutList() {
    if (isAssembly()) {
        statusBar()->showMessage(tr("There is nothing to cut: make a structural member first."), 7000);
        return;
    }
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const geom::WeldList list = geom::weldList(*m_kernel, m_document);
    QApplication::restoreOverrideCursor();
    if (list.items.empty()) {
        statusBar()->showMessage(tr("There is nothing to cut: make a structural member first."), 7000);
        return;
    }
    // The names the pieces go by are looked up by their English text; these are not used elsewhere.
    static const QStringList words = {tr("End cap"), tr("Other part")};
    const auto said = [](const char* text) { return tr(text).toStdString(); };
    const std::vector<std::string> names = geom::weldNames(list, said);
    QDialog dialog(this);
    const QString title = tr("Cut List");
    dialog.setWindowTitle(title);
    auto* layout = new QVBoxLayout(&dialog);
    auto* tabs = new QTabWidget(&dialog);
    layout->addWidget(tabs);

    // --- The bill -------------------------------------------------------------------------------
    auto* bill = tableOf(&dialog, {tr("No."), tr("Piece"), tr("Size (mm)"), Units::retag(tr("Length (mm)")), tr("End cuts"), tr("Pieces"), tr("One, kg"), tr("Together, kg")});
    const auto ends = [](const geom::WeldItem& item) {
        if (item.kind != geom::WeldBody::Kind::Bar) return QString();
        const auto end = [&](int k) { return item.shaped[k] ? tr("shaped") : QLocale().toString(item.angle[k], 'g', 4) + QStringLiteral("°"); };
        return end(0) + QStringLiteral(" / ") + end(1);
    };
    double length = 0.0;
    for (std::size_t i = 0; i < list.items.size(); ++i) {
        const geom::WeldItem& item = list.items[i];
        const bool bar = item.kind == geom::WeldBody::Kind::Bar;
        const double count = static_cast<double>(item.pieces.size());
        rowOf(bill, {QString::number(i + 1), tr(geom::kindName(item)), QString::fromStdString(geom::sizeText(item)), bar ? Units::format(item.length) : QString(), ends(item),
                     QString::number(item.pieces.size()), one(item.mass, 2), one(item.mass * count, 2)});
        if (bar) length += item.length * count;
    }
    tabs->addTab(bill, tr("Bill of the frame"));

    // --- The bars cut out of stock --------------------------------------------------------------
    QSettings kept;
    auto* cuts = new QWidget(&dialog);
    auto* cutsLayout = new QVBoxLayout(cuts);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel(tr("Bars are sold in lengths of (mm):"), cuts));
    auto* stock = new QLineEdit(kept.value(QStringLiteral("weldment/stock"), QStringLiteral("6000")).toString(), cuts);
    stock->setToolTip(tr("Several lengths with a space between them: the ones that waste least are used."));
    top->addWidget(stock, 1);
    top->addWidget(new QLabel(tr("Saw cut:"), cuts));
    auto* saw = lengthBox(cuts, kept.value(QStringLiteral("weldment/saw"), 3.0).toDouble());
    top->addWidget(saw);
    cutsLayout->addLayout(top);
    auto* scroll = new QScrollArea(cuts);
    scroll->setWidgetResizable(true);
    auto* view = new CuttingView(scroll);
    scroll->setWidget(view);
    cutsLayout->addWidget(scroll, 1);
    tabs->addTab(cuts, tr("Cutting plan"));
    std::vector<geom::WeldCutting> cutting;
    const auto recut = [&] {
        std::vector<double> lengths;
        for (const QString& each : stock->text().split(QRegularExpression(QStringLiteral("[\\s;,]+")), Qt::SkipEmptyParts))
            if (const double value = each.toDouble(); value > 0.0) lengths.push_back(value);
        cutting = geom::weldCutting(m_document, list, names, lengths, saw->value());
        std::vector<QString> heads;
        for (const geom::WeldCutting& each : cutting) {
            double bought = 0.0, rest = 0.0;
            for (const core::BarStock& bar : each.bars) bought += bar.length, rest += bar.rest;
            heads.push_back(tr("%1 %2: %3 bars, %4 m, %5 kg, waste %6 %")
                                .arg(tr(core::memberKindName(each.profile.kind)), QString::fromStdString(core::sizeText(each.profile)))
                                .arg(each.bars.size())
                                .arg(one(bought / 1000.0), one(bought / 1000.0 * each.massPerMetre), one(bought > 0.0 ? rest / bought * 100.0 : 0.0)));
        }
        view->show(cutting, heads);
    };
    connect(stock, &QLineEdit::textChanged, &dialog, recut);
    connect(saw, &LengthSpin::valueChanged, &dialog, recut);
    recut();

    // --- The welds ------------------------------------------------------------------------------
    auto* welds = new QWidget(&dialog);
    auto* weldsLayout = new QVBoxLayout(welds);
    auto* throatRow = new QHBoxLayout;
    throatRow->addWidget(new QLabel(tr("Throat of the fillet welds a (0: 0.7 of the thinner wall):"), welds));
    auto* throat = lengthBox(welds, 0.0);
    throatRow->addWidget(throat);
    throatRow->addStretch(1);
    weldsLayout->addLayout(throatRow);
    auto* seamsTable = tableOf(welds, {tr("Weld"), tr("Throat, mm"), Units::retag(tr("Length (mm)")), tr("How many"), tr("Between"), tr("And")});
    weldsLayout->addWidget(seamsTable, 1);
    auto* weldSum = new QLabel(welds);
    weldsLayout->addWidget(weldSum);
    tabs->addTab(welds, tr("Welds"));
    std::vector<geom::WeldSeam> seams;
    std::vector<geom::WeldRow> weldRows;
    const auto reweld = [&] {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        seams = geom::weldSeams(*m_kernel, list, throat->value());
        QApplication::restoreOverrideCursor();
        weldRows = geom::weldRows(list, seams);
        seamsTable->setRowCount(0);
        double total = 0.0;
        for (const geom::WeldRow& row : weldRows) {
            total += row.length * row.count;
            rowOf(seamsTable, {row.fillet ? tr("Fillet weld") : tr("Flush (butt weld)"), QLocale().toString(row.throat, 'g', 4), Units::format(row.length), QString::number(row.count),
                               QString::fromStdString(names[row.itemA]), QString::fromStdString(names[row.itemB])});
        }
        weldSum->setText(tr("Welds together: %1 m, about %2 kg of weld metal").arg(one(total / 1000.0, 2), one(geom::weldMetal(seams), 2)));
    };
    bool welded = false;
    connect(tabs, &QTabWidget::currentChanged, &dialog, [&](int index) {
        if (index == 2 && !welded) welded = true, reweld();
    });
    connect(throat, &LengthSpin::editingFinished, &dialog, reweld);

    layout->addWidget(new QLabel(tr("Total length: %1").arg(Units::format(length) + QStringLiteral(" ") + Units::suffix()) + QStringLiteral("    ") + tr("Mass: %1 kg").arg(one(list.mass, 2)), &dialog));
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QPushButton* save = buttons->addButton(tr("Save Workbook…"), QDialogButtonBox::ActionRole);
    QPushButton* parts = buttons->addButton(tr("Make an Assembly…"), QDialogButtonBox::ActionRole);
    parts->setToolTip(tr("Every bar, cap and gusset becomes a part of its own, placed in an assembly"));
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    const auto suggested = [&](const QString& end) {
        const QString base = m_filePath.isEmpty() ? QString::fromStdString(m_document.name()) : QFileInfo(m_filePath).completeBaseName();
        const QDir folder = m_filePath.isEmpty() ? QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)) : QFileInfo(m_filePath).dir();
        return folder.filePath(base + end);
    };
    const auto ending = [](QString path, const QString& end) { return path.endsWith(end, Qt::CaseInsensitive) ? path : path + end; };
    connect(save, &QPushButton::clicked, &dialog, [&] {
        QString path = QFileDialog::getSaveFileName(&dialog, title, suggested(QStringLiteral(" - ") + title + QStringLiteral(".xlsx")), tr("Excel workbook (*.xlsx)"));
        if (path.isEmpty()) return;
        path = ending(path, QStringLiteral(".xlsx"));
        if (!welded) welded = true, reweld();
        const auto text = [](const QString& each) { return each.toStdString(); };
        ctrl3d::io::XlsxSheet first{text(tr("Bill of the frame")), {{text(tr("No.")), text(tr("Piece")), text(tr("Size (mm)")), text(tr("Length (mm)")), text(tr("End cuts")), text(tr("Pieces")), text(tr("One, kg")), text(tr("Together, kg"))}}, {0, -1, -1, 1, -1, 0, 2, 2}, {}};
        for (std::size_t i = 0; i < list.items.size(); ++i) {
            const geom::WeldItem& item = list.items[i];
            const std::string at = std::to_string(i + 2);
            const double count = static_cast<double>(item.pieces.size()), mass = std::round(item.mass * 1000.0) / 1000.0;
            first.rows.push_back({static_cast<double>(i + 1), text(tr(geom::kindName(item))), geom::sizeText(item),
                                  item.kind == geom::WeldBody::Kind::Bar ? ctrl3d::io::XlsxCell(item.length) : ctrl3d::io::XlsxCell(std::string()), text(ends(item)), count, mass,
                                  ctrl3d::io::XlsxFormula{"F" + at + "*G" + at, count * mass}});
        }
        const std::string last = std::to_string(first.rows.size());
        double sum = 0.0;
        for (const geom::WeldItem& item : list.items) sum += static_cast<double>(item.pieces.size()) * std::round(item.mass * 1000.0) / 1000.0;
        first.bold.push_back(first.rows.size());
        first.rows.push_back({std::string(), text(tr("Together")), std::string(), std::string(), std::string(), std::string(), std::string(), ctrl3d::io::XlsxFormula{"SUM(H2:H" + last + ")", sum}});
        ctrl3d::io::XlsxSheet second{text(tr("Cutting plan")), {{text(tr("Profile")), text(tr("Bar")), text(tr("Length (mm)")), text(tr("Rest")) + ", mm", text(tr("Pieces"))}}, {-1, 0, 0, 0, -1}, {}};
        for (const geom::WeldCutting& each : cutting) {
            const std::string profile = text(tr(core::memberKindName(each.profile.kind))) + " " + core::sizeText(each.profile);
            for (std::size_t b = 0; b < each.bars.size(); ++b) {
                std::string pieces;
                for (const auto& [name, long_] : each.bars[b].cuts) pieces += (pieces.empty() ? "" : " + ") + name;
                second.rows.push_back({profile, static_cast<double>(b + 1), each.bars[b].length, std::round(each.bars[b].rest), pieces});
            }
        }
        ctrl3d::io::XlsxSheet third{text(tr("Welds")), {{text(tr("Weld")), text(tr("Throat, mm")), text(tr("Length (mm)")), text(tr("How many")), text(tr("Between")), text(tr("And"))}}, {-1, 1, 1, 0, -1, -1}, {}};
        for (const geom::WeldRow& row : weldRows) third.rows.push_back({text(row.fillet ? tr("Fillet weld") : tr("Flush (butt weld)")), row.throat, row.length, static_cast<double>(row.count), names[row.itemA], names[row.itemB]});
        std::string why;
        if (!ctrl3d::io::writeXlsx(path.toStdString(), {first, second, third}, why)) {
            QMessageBox::warning(&dialog, title, tr("The file could not be saved:\n%1").arg(QString::fromStdString(why)));
            return;
        }
        statusBar()->showMessage(tr("Saved: %1").arg(path), 8000);
    });
    QString made;
    connect(parts, &QPushButton::clicked, &dialog, [&] {
        QString path = QFileDialog::getSaveFileName(&dialog, tr("Make an Assembly"), suggested(QStringLiteral(".ctrl3dasm")), tr("ctrl3CAD assembly (*.ctrl3dasm)"));
        if (path.isEmpty()) return;
        path = ending(path, QStringLiteral(".ctrl3dasm"));
        if (!welded) welded = true, reweld();
        QApplication::setOverrideCursor(Qt::WaitCursor);
        core::Document assembly;
        std::string why;
        const bool ok = geom::saveWeldAssembly(*m_kernel, m_document, list, names, geom::weldBeads(*m_kernel, list, seams), tr("Welds").toStdString(), path.toStdString(),
                                               [](const core::Document& each, const std::string& to, std::string& error) { return ctrl3d::io::save(each, to, error); }, assembly, why);
        QApplication::restoreOverrideCursor();
        if (!ok) {
            QMessageBox::warning(&dialog, tr("Make an Assembly"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(why)));
            return;
        }
        made = path;
        dialog.accept();
    });
    layout->addWidget(buttons);
    dialog.resize(900, 560);
    dialog.exec();
    kept.setValue(QStringLiteral("weldment/stock"), stock->text());
    kept.setValue(QStringLiteral("weldment/saw"), saw->value());
    if (!made.isEmpty()) openFile(made);
}
