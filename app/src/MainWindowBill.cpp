// The bill of a steel structure: what it takes, counted out of its model, at the user's own prices,
// which are kept for the next one; saved as an Excel workbook that goes on calculating.

#include "MainWindow.h"

#include <QApplication>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QScreen>
#include <QSettings>
#include <QStandardPaths>
#include <QTableWidget>
#include <QUrl>
#include <QVBoxLayout>

#include <cmath>

#include "ctrl3d/geom/Bill.h"
#include "ctrl3d/io/Xlsx.h"

namespace core = ctrl3d::core;

namespace {
QString words(const char* text) { return QApplication::translate("Joint", text); }
std::string said(const char* text) { return words(text).toStdString(); }
}  // namespace

void MainWindow::showSteelBill(core::SteelStudy& study, QWidget* over) {
    const QString title = tr("Bill and Price");
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto model = study.model(&error);
    const core::TakeOff counted = model ? ctrl3d::geom::takeOff(*m_kernel, *model) : core::TakeOff{};
    const std::vector<core::BillLine> more = study.bill();
    QApplication::restoreOverrideCursor();
    if (!model) {
        QMessageBox::warning(over, title, tr("The joint cannot be modelled: %1").arg(QString::fromStdString(core::jointNote(error, said))));
        return;
    }
    // --- What was given the last time -----------------------------------------------------------------
    QSettings kept;
    core::BillSettings settings;
    const QString prefix = QStringLiteral("steel/bill/");
    settings.currency = kept.value(prefix + QStringLiteral("currency"), QStringLiteral("EUR")).toString().toStdString();
    settings.vat = kept.value(prefix + QStringLiteral("vat"), settings.vat).toDouble();
    const auto lengths = [](const QString& text) {
        std::vector<double> out;
        static const QRegularExpression between(QStringLiteral("[^0-9]+"));
        for (const QString& each : text.split(between, Qt::SkipEmptyParts))
            if (each.toDouble() >= 500.0 && each.toDouble() <= 30000.0) out.push_back(each.toDouble());
        return out;
    };
    const QString sold = kept.value(prefix + QStringLiteral("lengths"), QStringLiteral("6000, 12000, 15000, 18000")).toString();
    settings.stock = lengths(sold);
    settings.plates = kept.value(prefix + QStringLiteral("plates"), settings.plates).toDouble();
    settings.coating = kept.value(prefix + QStringLiteral("coating"), settings.coating).toInt();
    for (const core::BillKind& each : core::billKinds()) settings.prices[each.id] = kept.value(prefix + QStringLiteral("price/") + QLatin1String(each.id), 0.0).toDouble();

    QDialog dialog(over);
    dialog.setWindowTitle(title);
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    const auto number = [&](const QString& label, double value, double low, double high, int decimals, const QString& unit) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setRange(low, high);
        box->setDecimals(decimals);
        box->setSuffix(QLatin1Char(' ') + unit);
        box->setKeyboardTracking(false);
        box->setValue(value);
        form->addRow(label + QLatin1Char(':'), box);
        return box;
    };
    auto* stock = new QLineEdit(sold, &dialog);
    stock->setToolTip(tr("Lengths bars are sold in, mm: each profile is cut out of the one that wastes least; none: every bar as long as it is needed"));
    form->addRow(tr("Bars are sold in lengths, mm") + QLatin1Char(':'), stock);
    auto* plates = number(tr("Plate cut off and thrown away"), settings.plates, 0.0, 100.0, 0, QStringLiteral("%"));
    auto* coating = new QComboBox(&dialog);
    coating->addItems({tr("none"), tr("painted"), tr("hot-dip galvanized")});
    coating->setCurrentIndex(settings.coating);
    form->addRow(tr("Surface of the steel") + QLatin1Char(':'), coating);
    auto* currency = new QLineEdit(QString::fromStdString(settings.currency), &dialog);
    currency->setMaxLength(5);
    form->addRow(tr("Currency") + QLatin1Char(':'), currency);
    auto* vat = number(tr("Value added tax"), settings.vat, 0.0, 50.0, 1, QStringLiteral("%"));
    layout->addLayout(form);
    auto* table = new QTableWidget(0, 5, &dialog);
    table->verticalHeader()->hide();
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionMode(QAbstractItemView::NoSelection);
    table->setAlternatingRowColors(true);
    layout->addWidget(table, 1);
    auto* sums = new QLabel(&dialog);
    sums->setAlignment(Qt::AlignRight);
    layout->addWidget(sums);

    core::Bill bill;
    std::vector<std::pair<std::string, double>> rows;   // each kind with how much of it
    const QLocale locale;
    const auto add = [&] {
        const core::BillSum sum = core::billSum(bill, settings);
        const QString money = QLatin1Char(' ') + QString::fromStdString(settings.currency).toHtmlEscaped();
        for (std::size_t i = 0; i < rows.size(); ++i) {
            double value = 0.0;
            for (const core::BillLine& line : bill.lines)
                if (line.kind == rows[i].first) value += std::round(line.quantity * settings.prices[line.kind] * 100.0) / 100.0;
            if (QTableWidgetItem* cell = table->item(static_cast<int>(i), 4)) cell->setText(value > 0.0 ? locale.toString(value, 'f', 2) : QString());
        }
        QString text = tr("Total without tax") + QStringLiteral(": <b>") + locale.toString(sum.net, 'f', 2) + money + QStringLiteral("</b> &nbsp; ") + tr("Total with tax") + QStringLiteral(": <b>") + locale.toString(sum.gross, 'f', 2) + money + QStringLiteral("</b>");
        if (sum.unpriced > 0) text += QStringLiteral("<br><span style='color:#d0453a'>") + tr("Some items have no price yet: they are not in the total.").toHtmlEscaped() + QStringLiteral("</span>");
        if (!bill.left.empty()) text += QStringLiteral("<br>") + tr("Not counted: %1").arg(QString::fromStdString(core::jointNote(bill.left.front(), said))).toHtmlEscaped();
        sums->setText(text);
    };
    const auto count = [&] {
        bill = core::billOf(counted, more, settings);
        rows.clear();
        for (const core::BillLine& line : bill.lines) {
            if (rows.empty() || rows.back().first != line.kind) rows.push_back({line.kind, 0.0});
            rows.back().second += line.quantity;
        }
        table->clear();
        table->setRowCount(static_cast<int>(rows.size()));
        table->setHorizontalHeaderLabels({tr("Bill item"), tr("To buy"), tr("Unit"), tr("Price of a unit"), tr("Total")});
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const int row = static_cast<int>(i);
            const std::string id = rows[i].first;
            const core::BillKind& kind = *core::findBillKind(id);
            table->setItem(row, 0, new QTableWidgetItem(words(kind.label)));
            auto* much = new QTableWidgetItem(locale.toString(rows[i].second, 'f', rows[i].second < 100.0 ? 2 : 0));
            much->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            table->setItem(row, 1, much);
            table->setItem(row, 2, new QTableWidgetItem(words(kind.unit)));
            auto* price = new QDoubleSpinBox(table);
            price->setRange(0.0, 1e6);
            price->setDecimals(2);
            price->setKeyboardTracking(false);
            price->setValue(settings.prices[id]);
            price->setAccessibleName(words(kind.label));
            connect(price, &QDoubleSpinBox::valueChanged, &dialog, [&, id](double value) { settings.prices[id] = value, add(); });
            table->setCellWidget(row, 3, price);
            auto* total = new QTableWidgetItem;
            total->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            table->setItem(row, 4, total);
        }
        table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        for (const int column : {1, 2, 4}) table->horizontalHeader()->setSectionResizeMode(column, QHeaderView::ResizeToContents);
        table->setColumnWidth(3, 130);
        add();
    };
    connect(stock, &QLineEdit::editingFinished, &dialog, [&] { settings.stock = lengths(stock->text()), count(); });
    connect(plates, &QDoubleSpinBox::valueChanged, &dialog, [&](double value) { settings.plates = value, count(); });
    connect(coating, &QComboBox::currentIndexChanged, &dialog, [&](int value) { settings.coating = value, count(); });
    connect(vat, &QDoubleSpinBox::valueChanged, &dialog, [&](double value) { settings.vat = value, add(); });
    connect(currency, &QLineEdit::textChanged, &dialog, [&](const QString& value) { settings.currency = value.trimmed().toStdString(), add(); });

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    auto* save = buttons->addButton(tr("Save as Excel..."), QDialogButtonBox::ActionRole);
    for (QAbstractButton* each : buttons->buttons())
        if (auto* push = qobject_cast<QPushButton*>(each)) push->setAutoDefault(false);  // Enter in a price must not press them
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(save, &QPushButton::clicked, &dialog, [&] {
        const QString start = kept.value(QStringLiteral("joint/modelFolder"), QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
        QString name = QString::fromStdString(core::jointName(bill.name, said)) + QStringLiteral(" - ") + tr("Bill") + QStringLiteral(".xlsx");
        name.replace(QLatin1Char('/'), QLatin1Char('-'));
        QString file = QFileDialog::getSaveFileName(&dialog, title, QDir(start).filePath(name), tr("Excel workbook (*.xlsx)"));
        if (file.isEmpty()) return;
        if (!file.endsWith(QStringLiteral(".xlsx"), Qt::CaseInsensitive)) file += QStringLiteral(".xlsx");
        std::string why;
        const auto sheets = ctrl3d::io::billSheets(bill, settings, said, [](const std::string& each) {
            const std::string told = core::jointName(each, said);
            return told == each ? words(each.c_str()).toStdString() : told;
        });
        if (!ctrl3d::io::writeXlsx(file.toStdString(), sheets, why)) {
            QMessageBox::warning(&dialog, title, tr("The file could not be saved:\n%1").arg(QString::fromStdString(why)));
            return;
        }
        QDesktopServices::openUrl(QUrl::fromLocalFile(file));
    });
    layout->addWidget(buttons);
    const QRect room = screen() != nullptr ? screen()->availableGeometry() : QRect(0, 0, 1280, 900);
    dialog.resize(std::min(860, room.width() - 60), std::min(820, room.height() - 80));
    count();
    dialog.exec();
    kept.setValue(prefix + QStringLiteral("currency"), QString::fromStdString(settings.currency));
    kept.setValue(prefix + QStringLiteral("vat"), settings.vat);
    kept.setValue(prefix + QStringLiteral("lengths"), stock->text());
    kept.setValue(prefix + QStringLiteral("plates"), settings.plates);
    kept.setValue(prefix + QStringLiteral("coating"), settings.coating);
    for (const auto& [id, price] : settings.prices) kept.setValue(prefix + QStringLiteral("price/") + QString::fromStdString(id), price);
}
