// The cable schedule of an assembly: the cables between its equipment, led over its cable trays.

#include "MainWindow.h"

#include <cmath>

#include <QCompleter>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QStyledItemDelegate>
#include <QMessageBox>
#include <QPushButton>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>

#include "Viewport.h"
#include "ctrl3d/core/Cables.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/Xlsx.h"

namespace {

// The From and To cells offer the components' names as they are typed.
class PlaceDelegate final : public QStyledItemDelegate {
public:
    PlaceDelegate(QStringList names, QObject* parent) : QStyledItemDelegate(parent), m_names(std::move(names)) {}
    QWidget* createEditor(QWidget* parent, const QStyleOptionViewItem& option, const QModelIndex& index) const override {
        QWidget* editor = QStyledItemDelegate::createEditor(parent, option, index);
        if (auto* line = qobject_cast<QLineEdit*>(editor); line != nullptr && (index.column() == 1 || index.column() == 2)) {
            auto* completer = new QCompleter(m_names, line);
            completer->setCaseSensitivity(Qt::CaseInsensitive);
            completer->setFilterMode(Qt::MatchContains);
            line->setCompleter(completer);
        }
        return editor;
    }

private:
    QStringList m_names;
};

}  // namespace

void MainWindow::cableSchedule() {
    namespace piping = ctrl3d::core::piping;
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Cables"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* intro = new QLabel(tr("Each cable from a component to a component (or \"x y z\" in mm), led over the assembly's cable trays "
                                "by the shortest way. Its length: the trays, the drops to its ends, a reserve at each end and 5 %."),
                             &dialog);
    intro->setWordWrap(true);
    layout->addWidget(intro);
    auto* split = new QSplitter(Qt::Vertical, &dialog);
    layout->addWidget(split, 1);
    auto* table = new QTableWidget(0, 6, split);
    table->setHorizontalHeaderLabels({tr("Cable"), tr("From"), tr("To"), tr("Type"), tr("Outside (mm)"), tr("Mass (kg/m)")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->verticalHeader()->hide();
    QStringList names;
    for (const auto& c : m_document.components()) {
        if (c.name.find(": ") == std::string::npos) names << QString::fromStdString(c.name);  // not a route's own parts
    }
    auto* results = new QTabWidget(split);
    auto* summary = new QListWidget(results);
    summary->setWordWrap(true);
    auto* laid = new QTableWidget(0, 5, results);
    laid->setHorizontalHeaderLabels({tr("Cable"), tr("Length (m)"), tr("On trays (m)"), tr("Drops (m)"), tr("Way")});
    auto* fills = new QTableWidget(0, 5, results);
    fills->setHorizontalHeaderLabels({tr("Tray"), tr("Size"), tr("Cables"), tr("Fill (%)"), tr("Load (kg/m)")});
    for (QTableWidget* t : {laid, fills}) {
        t->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        t->horizontalHeader()->setStretchLastSection(true);
        t->verticalHeader()->hide();
        t->setEditTriggers(QAbstractItemView::NoEditTriggers);
        t->setSelectionBehavior(QAbstractItemView::SelectRows);
    }
    results->addTab(summary, tr("Summary"));
    results->addTab(laid, tr("Cable Lengths"));
    results->addTab(fills, tr("Tray Fill"));
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);

    const auto setRow = [&](int row, const piping::CableEntry& c) {
        const QStringList cells = {QString::fromStdString(c.tag), QString::fromStdString(c.from), QString::fromStdString(c.to),
                                   QString::fromStdString(c.type), c.diameter > 0.0 ? QString::number(c.diameter, 'g', 6) : QString(),
                                   c.mass > 0.0 ? QString::number(c.mass, 'g', 6) : QString()};
        for (int col = 0; col < 6; ++col) table->setItem(row, col, new QTableWidgetItem(cells[col]));
    };
    const auto entries = [&] {
        std::vector<piping::CableEntry> list;
        for (int row = 0; row < table->rowCount(); ++row) {
            const auto text = [&](int col) { return table->item(row, col) ? table->item(row, col)->text().trimmed() : QString(); };
            if (text(0).isEmpty()) continue;
            piping::CableEntry c;
            c.tag = text(0).toStdString();
            c.from = text(1).toStdString();
            c.to = text(2).toStdString();
            c.type = text(3).toStdString();
            c.diameter = text(4).replace(QLatin1Char(','), QLatin1Char('.')).toDouble();
            c.mass = text(5).replace(QLatin1Char(','), QLatin1Char('.')).toDouble();
            list.push_back(c);
        }
        return list;
    };
    {
        const QSignalBlocker block(table);
        for (const auto& c : ctrl3d::io::cablesOf(m_document)) {
            const int row = table->rowCount();
            table->insertRow(row);
            setRow(row, c);
        }
    }
    table->setItemDelegate(new PlaceDelegate(names, table));

    piping::CableRouting routing;
    const auto refresh = [&] {
        routing = piping::routeCables(ctrl3d::io::routesOf(m_document), entries(), ctrl3d::io::componentPlaces(m_document));
        summary->clear();
        for (const auto& line : routing.lines) summary->addItem(QString::fromStdString(line));
        const QColor bad(0xc0, 0x39, 0x2b);
        laid->setRowCount(static_cast<int>(routing.cables.size()));
        for (std::size_t i = 0; i < routing.cables.size(); ++i) {
            const auto& c = routing.cables[i];
            QStringList way;
            for (const int s : c.stretches) way << QString::fromStdString(routing.stretches[static_cast<std::size_t>(s)].label());
            const QStringList cells = {QString::fromStdString(c.cable.tag), c.ok ? QString::number(c.length, 'f', 0) : QString(),
                                       c.ok ? QString::number(c.tray, 'f', 1) : QString(), c.ok ? QString::number(c.drops, 'f', 1) : QString(),
                                       c.ok ? way.join(QStringLiteral(" › ")) : QString::fromStdString(c.problem)};
            for (int col = 0; col < 5; ++col) {
                auto* item = new QTableWidgetItem(cells[col]);
                if (!c.ok) item->setForeground(bad);
                laid->setItem(static_cast<int>(i), col, item);
            }
        }
        fills->setRowCount(static_cast<int>(routing.fills.size()));
        for (std::size_t i = 0; i < routing.fills.size(); ++i) {
            const auto& f = routing.fills[i];
            const auto& st = routing.stretches[static_cast<std::size_t>(f.stretch)];
            QStringList tags;
            for (const auto& t : f.tags) tags << QString::fromStdString(t);
            const QStringList cells = {QString::fromStdString(st.label()), QStringLiteral("%1 × %2").arg(st.width, 0, 'f', 0).arg(st.height, 0, 'f', 0),
                                       tags.join(QStringLiteral(", ")), QString::number(f.fill, 'f', 1), QString::number(f.mass, 'f', 1)};
            for (int col = 0; col < 5; ++col) {
                auto* item = new QTableWidgetItem(cells[col]);
                if (!f.ok) item->setForeground(bad);
                fills->setItem(static_cast<int>(i), col, item);
            }
        }
    };
    // The selected cable's way shown in the 3D view.
    connect(laid, &QTableWidget::currentCellChanged, &dialog, [&](int row, int, int, int) {
        if (row < 0 || row >= static_cast<int>(routing.cables.size()) || !routing.cables[static_cast<std::size_t>(row)].ok) {
            m_viewport->setDeformedShape({}, QString());
            return;
        }
        const auto& c = routing.cables[static_cast<std::size_t>(row)];
        std::vector<QVector3D> line;
        for (const auto& p : c.path) line.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]));
        m_viewport->setDeformedShape({line}, tr("Cable %1: %2 m").arg(QString::fromStdString(c.cable.tag)).arg(c.length, 0, 'f', 0));
    });
    connect(table, &QTableWidget::itemChanged, &dialog, [&](QTableWidgetItem*) { refresh(); });

    auto* rowButtons = new QHBoxLayout;
    auto* add = new QPushButton(tr("Add Cable"), &dialog);
    auto* remove = new QPushButton(tr("Remove Cable"), &dialog);
    auto* exportButton = new QPushButton(tr("Export to Excel..."), &dialog);
    rowButtons->addWidget(add);
    rowButtons->addWidget(remove);
    rowButtons->addStretch();
    rowButtons->addWidget(exportButton);
    layout->addLayout(rowButtons);
    connect(add, &QPushButton::clicked, &dialog, [&] {
        const int row = table->rowCount();
        int number = 1;
        for (bool taken = true; taken; ++number) {
            taken = false;
            for (int r = 0; r < row; ++r) {
                if (table->item(r, 0) && table->item(r, 0)->text() == QStringLiteral("W-%1").arg(number, 3, 10, QLatin1Char('0'))) taken = true;
            }
            if (!taken) break;
        }
        const QSignalBlocker block(table);
        table->insertRow(row);
        piping::CableEntry c;
        c.tag = QStringLiteral("W-%1").arg(number, 3, 10, QLatin1Char('0')).toStdString();
        if (!names.isEmpty()) c.from = names.front().toStdString();
        c.diameter = 14.0;
        setRow(row, c);
        table->setCurrentCell(row, 2);
        refresh();
    });
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        if (table->currentRow() < 0) return;
        table->removeRow(table->currentRow());
        refresh();
    });
    connect(exportButton, &QPushButton::clicked, &dialog, [&] {
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export Cable Schedule"), QStringLiteral("cables.xlsx"), tr("Excel workbook (*.xlsx)"));
        if (path.isEmpty()) return;
        std::string error;
        if (!ctrl3d::io::writeXlsx(path.toStdString(), ctrl3d::io::cableSheets(routing), error)) {
            QMessageBox::warning(&dialog, tr("Export Cable Schedule"), QString::fromStdString(error));
        }
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Keep Schedule"));
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    refresh();
    dialog.resize(980, 640);
    const bool kept = dialog.exec() == QDialog::Accepted;
    m_viewport->setDeformedShape({}, QString());
    if (!kept) return;
    auto properties = m_document.properties();
    const auto list = entries();
    if (list.empty()) properties.erase(ctrl3d::io::kCablesProperty);
    else properties[ctrl3d::io::kCablesProperty] = piping::cablesToText(list);
    if (properties == m_document.properties()) return;
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties,
                                                                                  "Cable schedule"));
    refreshAll(true);
    statusBar()->showMessage(tr("%n cable(s) kept, %1 m in all", nullptr, static_cast<int>(list.size())).arg(routing.total, 0, 'f', 0), 5000);
}
