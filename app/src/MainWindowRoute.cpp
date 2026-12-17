// Pipe routes in an assembly: the dialog that lays them (pipe class, runs of points, ends) with
// their parts list and cut list.
#include "MainWindow.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <optional>

#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QCheckBox>
#include <QDialog>
#include <QEventLoop>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QInputDialog>
#include <QSettings>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QFrame>
#include <QScrollArea>
#include <QLineEdit>
#include <QListWidget>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/Xlsx.h"
#include "Viewport.h"

namespace piping = ctrl3d::core::piping;

namespace {

// One run's widgets: its size and ends, and its points.
struct RunPane {
    QComboBox* size = nullptr;
    QComboBox* start = nullptr;
    QComboBox* finish = nullptr;
    QTableWidget* points = nullptr;
};

QString lengthText(double mm) { return QString::number(mm, 'f', 1); }

// A row of a run's table: the point, whether a flanged joint stands there, and the valve (the
// choice sits in the cell's item too, so changing it tells the table as typing does).
void setPointRow(QTableWidget* table, int row, const std::array<double, 3>& p, bool flange, const std::string& valve = {},
                 bool field = false, const std::string& fixing = {}, const std::string& instrument = {}) {
    for (int c = 0; c < 3; ++c) {
        table->setItem(row, c, new QTableWidgetItem(QString::number(std::round(p[c] * 10.0) / 10.0, 'g', 10)));
    }
    auto* joint = new QTableWidgetItem;
    joint->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    joint->setCheckState(flange ? Qt::Checked : Qt::Unchecked);
    table->setItem(row, 3, joint);
    auto* kept = new QTableWidgetItem;
    kept->setFlags(Qt::ItemIsEnabled);
    kept->setData(Qt::UserRole, QString::fromStdString(valve));
    table->setItem(row, 4, kept);
    auto* choice = new QComboBox;
    choice->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "None")), QString());
    for (const std::string& type : piping::valveTypes()) {
        choice->addItem(QCoreApplication::translate("Piping", piping::valveTypeName(type)), QString::fromStdString(type));
    }
    choice->setCurrentIndex(std::max(0, choice->findData(QString::fromStdString(valve))));
    QObject::connect(choice, &QComboBox::currentIndexChanged, table, [table, kept, choice] {
        if (table->indexFromItem(kept).isValid()) kept->setData(Qt::UserRole, choice->currentData());
    });
    table->setCellWidget(row, 4, choice);
    auto* site = new QTableWidgetItem;
    site->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    site->setCheckState(field ? Qt::Checked : Qt::Unchecked);
    table->setItem(row, 5, site);
    // What holds the pipe there: kept in the item as the valve is.
    auto* held = new QTableWidgetItem;
    held->setFlags(Qt::ItemIsEnabled);
    held->setData(Qt::UserRole, QString::fromStdString(fixing));
    table->setItem(row, 6, held);
    auto* fix = new QComboBox;
    fix->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "None")), QString());
    fix->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "Anchor")), QStringLiteral("anchor"));
    fix->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "Guide")), QStringLiteral("guide"));
    fix->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "Expansion Joint")), QStringLiteral("compensator"));
    fix->setCurrentIndex(std::max(0, fix->findData(QString::fromStdString(fixing))));
    QObject::connect(fix, &QComboBox::currentIndexChanged, table, [table, held, fix] {
        if (table->indexFromItem(held).isValid()) held->setData(Qt::UserRole, fix->currentData());
    });
    table->setCellWidget(row, 6, fix);
    auto* kept2 = new QTableWidgetItem;
    kept2->setFlags(Qt::ItemIsEnabled);
    kept2->setData(Qt::UserRole, QString::fromStdString(instrument));
    table->setItem(row, 7, kept2);
    auto* gauge = new QComboBox;
    gauge->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "None")), QString());
    gauge->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "Thermometer")), QStringLiteral("thermometer"));
    gauge->addItem(QCoreApplication::translate("MainWindow", QT_TRANSLATE_NOOP("MainWindow", "Pressure Gauge")), QStringLiteral("gauge"));
    gauge->setCurrentIndex(std::max(0, gauge->findData(QString::fromStdString(instrument))));
    QObject::connect(gauge, &QComboBox::currentIndexChanged, table, [table, kept2, gauge] {
        if (table->indexFromItem(kept2).isValid()) kept2->setData(Qt::UserRole, gauge->currentData());
    });
    table->setCellWidget(row, 7, gauge);
}

std::string instrumentIn(const QTableWidget* table, int row) {
    const QTableWidgetItem* item = table->item(row, 7);
    return item != nullptr ? item->data(Qt::UserRole).toString().toStdString() : std::string();
}

std::string fixingIn(const QTableWidget* table, int row) {
    const QTableWidgetItem* item = table->item(row, 6);
    return item != nullptr ? item->data(Qt::UserRole).toString().toStdString() : std::string();
}

bool checkedIn(const QTableWidget* table, int row, int column) {
    const QTableWidgetItem* item = table->item(row, column);
    return item != nullptr && item->checkState() == Qt::Checked;
}

std::string valveIn(const QTableWidget* table, int row) {
    const QTableWidgetItem* item = table->item(row, 4);
    return item != nullptr ? item->data(Qt::UserRole).toString().toStdString() : std::string();
}

}  // namespace

void MainWindow::pipeRoute(const QString& system) {
    if (!isAssembly()) {
        statusBar()->showMessage(tr("A pipe route is laid in an assembly."), 5000);
        return;
    }
    const std::vector<piping::PipeRoute> kept = ctrl3d::io::routesOf(m_document);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Pipe Route"));
    auto* outer = new QVBoxLayout(&dialog);
    auto* columns = new QHBoxLayout;
    outer->addLayout(columns, 1);
    auto* layout = new QVBoxLayout;  // the pipe class and the lists
    auto* right = new QVBoxLayout;   // the runs
    columns->addLayout(layout, 1);
    columns->addLayout(right, 1);

    auto* top = new QFormLayout;
    layout->addLayout(top);
    auto* nameBox = new QComboBox(&dialog);
    nameBox->setEditable(true);
    for (const piping::PipeRoute& route : kept) nameBox->addItem(QString::fromStdString(route.name));
    int free = 1;
    while (std::any_of(kept.begin(), kept.end(), [&](const auto& r) { return r.name == "Route" + std::to_string(free); })) ++free;
    nameBox->addItem(QStringLiteral("Route%1").arg(free));
    nameBox->setCurrentIndex(nameBox->count() - 1);
    top->addRow(tr("Route:"), nameBox);

    // The pipe class, asked again whenever a field changes (like a piping part's).
    // It scrolls when the class has many fields, so the lists under it keep their room.
    auto* specArea = new QScrollArea(&dialog);
    specArea->setWidgetResizable(true);
    specArea->setFrameShape(QFrame::NoFrame);
    auto* specPage = new QWidget(specArea);
    auto* specForm = new QFormLayout(specPage);
    specForm->setContentsMargins(0, 0, 6, 0);
    specArea->setWidget(specPage);
    layout->addWidget(specArea, 3);
    piping::PipingChoice spec;
    std::vector<std::string> sizes;

    auto* runs = new QTabWidget(&dialog);
    right->addWidget(runs, 1);
    std::vector<RunPane> panes;
    auto* runButtons = new QHBoxLayout;
    auto* addRun = new QPushButton(tr("Add Branch"), &dialog);
    auto* goOn = new QPushButton(tr("Continue Run"), &dialog);
    goOn->setToolTip(tr("A run that goes on straight from the end of this one, a size smaller: a reducer joins them."));
    auto* removeRun = new QPushButton(tr("Remove Run"), &dialog);
    auto* addPoint = new QPushButton(tr("Add Point"), &dialog);
    auto* removePoint = new QPushButton(tr("Remove Point"), &dialog);
    auto* pickPoints = new QPushButton(tr("Pick in Model"), &dialog);
    pickPoints->setToolTip(tr("Hide this window and click the route's points on the model: corners, round edges "
                              "(their centre), edges or faces. Enter or Esc brings it back."));
    auto* findWay = new QPushButton(tr("Find Route"), &dialog);
    findWay->setToolTip(tr("Lay this run's way by itself from its first point to its last (off a nozzle along its "
                           "axis): along X, Y and Z, around the other components, over the pipe racks where it can."));
    auto* square = new QComboBox(&dialog);
    square->addItem(tr("Along X, Y, Z"), 1);
    square->addItem(tr("With 45° bends"), 2);
    square->addItem(tr("Straight to the point"), 0);
    square->setToolTip(tr("A picked point that is not straight along an axis from the last one gets the corners "
                          "between them: so that the pipes run along X, then Y, then Z, or along an axis and then at "
                          "45°, or straight to it."));
    auto* slopeButton = new QPushButton(tr("Apply Slope"), &dialog);
    slopeButton->setToolTip(tr("Let this run's level straights fall by the class's slope, the way the run goes (the "
                               "points after each drop with it). Branches starting on it must then be picked again."));
    auto* pointButtons = new QHBoxLayout;
    pointButtons->addWidget(addPoint);
    pointButtons->addWidget(removePoint);
    pointButtons->addWidget(pickPoints);
    pointButtons->addWidget(findWay);
    pointButtons->addWidget(slopeButton);
    pointButtons->addWidget(square);
    pointButtons->addStretch();
    right->addLayout(pointButtons);
    runButtons->addStretch();
    runButtons->addWidget(goOn);
    runButtons->addWidget(addRun);
    runButtons->addWidget(removeRun);
    right->addLayout(runButtons);

    auto* summary = new QLabel(&dialog);
    summary->setWordWrap(true);
    layout->addWidget(summary);
    auto* lists = new QTabWidget(&dialog);
    auto* bill = new QTableWidget(0, 3, &dialog);
    bill->setHorizontalHeaderLabels({tr("Part"), tr("Quantity"), tr("Length (mm)")});
    auto* cuts = new QTableWidget(0, 3, &dialog);
    cuts->setHorizontalHeaderLabels({tr("Pipe"), tr("Length (mm)"), tr("Quantity")});
    auto* bending = new QTableWidget(0, 5, &dialog);
    bending->setHorizontalHeaderLabels({tr("Bent Pipe"), tr("Step"), tr("Y Feed (mm)"), tr("B Turn (°)"), tr("C Bend (°)")});
    for (QTableWidget* table : {bill, cuts, bending}) {
        table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        table->verticalHeader()->hide();
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    }
    lists->addTab(bill, tr("Parts List"));
    lists->addTab(cuts, tr("Cut List"));
    lists->addTab(bending, tr("Bending"));
    auto* expansion = new QTableWidget(0, 1, &dialog);
    expansion->setHorizontalHeaderLabels({tr("Thermal Expansion")});
    expansion->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    expansion->verticalHeader()->hide();
    expansion->setEditTriggers(QAbstractItemView::NoEditTriggers);
    expansion->setWordWrap(true);
    lists->addTab(expansion, tr("Expansion"));
    auto* checks = new QTableWidget(0, 1, &dialog);
    checks->setHorizontalHeaderLabels({tr("Check")});
    checks->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    checks->verticalHeader()->hide();
    checks->setEditTriggers(QAbstractItemView::NoEditTriggers);
    auto* checkPage = new QWidget(&dialog);
    auto* checkLayout = new QVBoxLayout(checkPage);
    checkLayout->setContentsMargins(0, 0, 0, 0);
    checkLayout->addWidget(checks);
    auto* wallButton = new QPushButton(tr("Use Needed Wall"), checkPage);
    wallButton->setToolTip(tr("Set the class's wall to the thinnest one that holds the design pressure."));
    auto* wallButtons = new QHBoxLayout;
    wallButtons->addWidget(wallButton);
    wallButtons->addStretch();
    checkLayout->addLayout(wallButtons);
    std::string neededWall;
    lists->addTab(checkPage, tr("Check"));
    // The supports' loads and movements, the springs' data (the spring hanger schedule).
    auto* supportTable = new QTableWidget(0, 9, &dialog);
    supportTable->setHorizontalHeaderLabels({tr("Mark"), tr("Support"), tr("Load (kN)"), tr("Movement (mm)"), tr("Spring"),
                                             tr("Hot (kN)"), tr("Cold (kN)"), tr("Variability (%)"), tr("Rod")});
    supportTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    supportTable->horizontalHeader()->setStretchLastSection(true);
    supportTable->verticalHeader()->hide();
    supportTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    lists->addTab(supportTable, tr("Supports"));
    // The loads on the equipment's nozzles this route ends on (with the other routes on them).
    auto* nozzleTable = new QTableWidget(0, 6, &dialog);
    nozzleTable->setHorizontalHeaderLabels({tr("Nozzle"), tr("Routes"), tr("Force (kN)"), tr("Moment (kN m)"), tr("API 610"), tr("Note")});
    nozzleTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    nozzleTable->horizontalHeader()->setStretchLastSection(true);
    nozzleTable->verticalHeader()->hide();
    nozzleTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    lists->addTab(nozzleTable, tr("Nozzle Loads"));
    // The hydrostatic test: the pressure, the water, what to do.
    auto* testList = new QListWidget(&dialog);
    testList->setWordWrap(true);
    lists->addTab(testList, tr("Pressure Test"));
    // The finite element analysis: worked out when its tab is open (a route's edits stay quick).
    auto* femPage = new QWidget(&dialog);
    auto* femLayout = new QVBoxLayout(femPage);
    femLayout->setContentsMargins(0, 0, 0, 0);
    auto* femSummary = new QListWidget(femPage);
    femSummary->setWordWrap(true);
    femSummary->setMaximumHeight(110);
    femLayout->addWidget(femSummary);
    auto* femTabs = new QTabWidget(femPage);
    auto* femNodes = new QTableWidget(0, 10, femPage);
    femNodes->setHorizontalHeaderLabels({tr("Node"), tr("X"), tr("Y"), tr("Z"), tr("Weight (mm)"), tr("Heat (mm)"),
                                         tr("Sustained (MPa)"), tr("Expansion (MPa)"), tr("Occasional (MPa)"), tr("SIF")});
    auto* femHolds = new QTableWidget(0, 6, femPage);
    femHolds->setHorizontalHeaderLabels({tr("Mark"), tr("Restraint"), tr("Weight (kN)"), tr("Operating (kN)"), tr("Moment (kN m)"), tr("Note")});
    for (QTableWidget* table : {femNodes, femHolds}) {
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        table->horizontalHeader()->setStretchLastSection(true);
        table->verticalHeader()->hide();
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    }
    femTabs->addTab(femNodes, tr("Nodes"));
    femTabs->addTab(femHolds, tr("Restraints"));
    femLayout->addWidget(femTabs, 1);
    const int femTab = lists->addTab(femPage, tr("FE Analysis"));
    bool femStale = true;
    const bool anyNozzle = !ctrl3d::io::assemblyNozzles(m_document).empty();
    lists->setMinimumHeight(200);
    layout->addWidget(lists, 2);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Lay Route"));
    QPushButton* copy = buttons->addButton(tr("Copy Lists"), QDialogButtonBox::ActionRole);
    QPushButton* isometric = buttons->addButton(tr("Lay and Draw Isometric"), QDialogButtonBox::ActionRole);
    QPushButton* spoolButton = buttons->addButton(tr("Lay and Draw Spools"), QDialogButtonBox::ActionRole);
    spoolButton->setToolTip(tr("The route, the weld list and a drawing of each spool (welded in the shop, parted at "
                               "flanges, valves and field welds)."));
    QPushButton* pcf = buttons->addButton(tr("Export PCF..."), QDialogButtonBox::ActionRole);
    pcf->setToolTip(tr("The route as a Piping Component File (PCF) for isometric, stress and bending programs."));
    QPushButton* fabrication = buttons->addButton(tr("Export Weld Log and MTO..."), QDialogButtonBox::ActionRole);
    fabrication->setToolTip(tr("An Excel workbook: the material take-off with the masses of the parts laid, and the weld "
                               "log (WPS, testing, heat treatment, columns for the welder, date and results)."));
    QPushButton* lineListButton = buttons->addButton(tr("Copy Line List"), QDialogButtonBox::ActionRole);
    lineListButton->setToolTip(tr("The line list of all the assembly's routes onto the clipboard (a table for Excel)."));
    QPushButton* remove = buttons->addButton(tr("Remove Route"), QDialogButtonBox::DestructiveRole);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    outer->addWidget(buttons);

    // The route as the dialog stands.
    // The racks' beams, for the supports to stand on (as laying it will).
    std::vector<piping::RouteBearer> bearers;
    for (const piping::PipeRack& rack : ctrl3d::io::racksOf(m_document)) {
        for (const auto& bearer : piping::rackBearers(rack)) bearers.push_back(bearer);
    }
    const auto current = [&]() {
        piping::PipeRoute route;
        route.name = nameBox->currentText().trimmed().toStdString();
        route.spec = spec;
        route.bearers = bearers;
        for (const RunPane& pane : panes) {
            piping::PipeRun run;
            run.size = pane.size->currentData().toString().toStdString();
            run.start = pane.start->currentData().toString().toStdString();
            run.finish = pane.finish->currentData().toString().toStdString();
            for (int row = 0; row < pane.points->rowCount(); ++row) {
                std::array<double, 3> p{};
                bool ok = true;
                for (int c = 0; c < 3; ++c) {
                    const QTableWidgetItem* item = pane.points->item(row, c);
                    bool number = false;
                    p[c] = item != nullptr ? item->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble(&number) : 0.0;
                    ok = ok && number;
                }
                if (ok) {
                    run.points.push_back(p);
                    const QTableWidgetItem* joint = pane.points->item(row, 3);
                    run.flanges.push_back(joint != nullptr && joint->checkState() == Qt::Checked);
                    run.valves.push_back(valveIn(pane.points, row));
                    run.fieldWelds.push_back(checkedIn(pane.points, row, 5));
                    run.fixings.push_back(fixingIn(pane.points, row));
                    run.instruments.push_back(instrumentIn(pane.points, row));
                }
            }
            route.runs.push_back(run);
        }
        return route;
    };

    const auto fillFem = [&] {
        femStale = false;
        const piping::PipeRoute route = current();
        const piping::FemResult fem = piping::routeFem(route, piping::planRoute(route));
        femSummary->clear();
        for (const std::string& line : fem.lines) femSummary->addItem(QString::fromStdString(line));
        // The deformed shape hot (weight and heat), magnified so its largest movement shows as 5 %
        // of the route's size.
        {
            double extent = 0.0, most = 0.0;
            std::array<double, 3> low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};
            for (const auto& n : fem.nodes) {
                for (int a = 0; a < 3; ++a) {
                    low[a] = std::min(low[a], n.point[a]);
                    high[a] = std::max(high[a], n.point[a]);
                }
                most = std::max(most, std::hypot(n.weight[0] + n.thermal[0], n.weight[1] + n.thermal[1], n.weight[2] + n.thermal[2]));
            }
            if (!fem.nodes.empty()) extent = std::hypot(high[0] - low[0], high[1] - low[1], high[2] - low[2]);
            std::vector<std::vector<QVector3D>> lines;
            double factor = 0.0;
            if (most > 1e-6 && extent > 0.0) {
                factor = std::max(1.0, std::round(0.05 * extent / most));
                for (const auto& e : fem.elements) {
                    std::vector<QVector3D> line;
                    for (const int i : e) {
                        const auto& n = fem.nodes[static_cast<std::size_t>(i)];
                        line.emplace_back(static_cast<float>(n.point[0] + factor * (n.weight[0] + n.thermal[0])),
                                          static_cast<float>(n.point[1] + factor * (n.weight[1] + n.thermal[1])),
                                          static_cast<float>(n.point[2] + factor * (n.weight[2] + n.thermal[2])));
                    }
                    lines.push_back(std::move(line));
                }
            }
            m_viewport->setDeformedShape(std::move(lines), factor > 0.0 ? tr("Deformed shape hot, movements × %1").arg(factor, 0, 'f', 0) : QString());
        }
        const QColor bad(0xc0, 0x39, 0x2b);
        femNodes->setRowCount(static_cast<int>(fem.nodes.size()));
        for (std::size_t i = 0; i < fem.nodes.size(); ++i) {
            const auto& n = fem.nodes[i];
            const bool over = n.sustained > n.sustainedAllowed || (n.expansionAllowed > 0.0 && n.expansion > n.expansionAllowed) ||
                              (n.occasionalAllowed > 0.0 && n.occasional > n.occasionalAllowed);
            const auto set = [&](int c, const QString& text) {
                auto* item = new QTableWidgetItem(text);
                if (c > 0) item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                if (over) item->setForeground(bad);
                femNodes->setItem(static_cast<int>(i), c, item);
            };
            set(0, QString::fromStdString(n.label));
            for (int a = 0; a < 3; ++a) set(1 + a, QString::number(n.point[a], 'f', 0));
            set(4, QString::number(std::hypot(n.weight[0], n.weight[1], n.weight[2]), 'f', 2));
            set(5, QString::number(std::hypot(n.thermal[0], n.thermal[1], n.thermal[2]), 'f', 2));
            set(6, QStringLiteral("%1 / %2").arg(n.sustained, 0, 'f', 0).arg(n.sustainedAllowed, 0, 'f', 0));
            set(7, QStringLiteral("%1 / %2").arg(n.expansion, 0, 'f', 0).arg(n.expansionAllowed, 0, 'f', 0));
            set(8, n.occasionalAllowed > 0.0 ? QStringLiteral("%1 / %2").arg(n.occasional, 0, 'f', 0).arg(n.occasionalAllowed, 0, 'f', 0) : QString());
            set(9, QString::number(n.sif, 'f', 2));
        }
        femHolds->setRowCount(static_cast<int>(fem.restraints.size()));
        for (std::size_t i = 0; i < fem.restraints.size(); ++i) {
            const auto& r = fem.restraints[i];
            const auto set = [&](int c, const QString& text) {
                auto* item = new QTableWidgetItem(text);
                if (c >= 2 && c <= 4) item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                if (r.liftsOff) item->setForeground(bad);
                femHolds->setItem(static_cast<int>(i), c, item);
            };
            const auto kn = [](const std::array<double, 3>& f) {
                return QStringLiteral("%1, %2, %3").arg(f[0] / 1000.0, 0, 'f', 2).arg(f[1] / 1000.0, 0, 'f', 2).arg(f[2] / 1000.0, 0, 'f', 2);
            };
            set(0, QString::fromStdString(r.mark));
            set(1, QString::fromStdString(r.what));
            set(2, kn(r.weight));
            set(3, kn(r.operating));
            set(4, std::hypot(r.momentOperating[0], r.momentOperating[1], r.momentOperating[2]) > 0.0 ? kn(r.momentOperating) : QString());
            QString note = r.liftsOff ? tr("Lifts off") : QString();
            if (r.coldLoad > 0.0) note = tr("Cold %1 kN, moves %2 mm").arg(r.coldLoad / 1000.0, 0, 'f', 2).arg(r.movement, 0, 'f', 1);
            if (std::hypot(r.wind[0], r.wind[1], r.wind[2]) > 1.0) {
                note += (note.isEmpty() ? QString() : QStringLiteral("; ")) + tr("wind %1 kN").arg(std::hypot(r.wind[0], r.wind[1], r.wind[2]) / 1000.0, 0, 'f', 2);
            }
            set(5, note);
        }
    };
    connect(lists, &QTabWidget::currentChanged, &dialog, [&](int index) {
        if (index == femTab) fillFem();
        else m_viewport->setDeformedShape({}, QString());
    });
    std::function<void()> update;
    update = [&] {
        femStale = true;
        {
            // Cable trays and air ducts take no pressure test and no stress analysis.
            const piping::PipeRoute shown = current();
            const bool special = piping::isTrayRoute(shown) || piping::isDuctRoute(shown);
            lists->setTabVisible(lists->indexOf(testList), !special);
            lists->setTabVisible(femTab, !special);
        }
        if (lists->currentIndex() == femTab) QTimer::singleShot(0, &dialog, [&] { fillFem(); });
        const piping::PipeRoute route = current();
        std::vector<std::vector<QVector3D>> preview;
        for (const piping::PipeRun& run : route.runs) {
            std::vector<QVector3D> line;
            for (const auto& p : run.points) {
                line.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]));
            }
            preview.push_back(std::move(line));
        }
        m_viewport->setRoutePreview(std::move(preview));
        const piping::RoutePlan plan = piping::planRoute(route);
        QString text = tr("Pieces: %1, pipe: %2 m, welds: %3.")
                           .arg(plan.pieces.size())
                           .arg(plan.pipeLength / 1000.0, 0, 'f', 2)
                           .arg(plan.welds.size());
        for (const std::string& problem : plan.problems) {
            text += QStringLiteral("<br><span style=\"color:#b00020\">") + QString::fromStdString(problem).toHtmlEscaped() +
                    QStringLiteral("</span>");
        }
        summary->setText(text);
        const auto lines = piping::routeBill(plan);
        bill->setRowCount(static_cast<int>(lines.size()));
        for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
            bill->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(lines[i].name)));
            bill->setItem(i, 1, new QTableWidgetItem(QString::number(lines[i].count)));
            bill->setItem(i, 2, new QTableWidgetItem(lines[i].length > 0.0 ? lengthText(lines[i].length)
                                                     : lines[i].area > 0.0 ? QString::number(lines[i].area, 'f', 2) + QStringLiteral(" m²")
                                                                           : QString()));
        }
        const auto pieces = piping::routeCuts(plan);
        cuts->setRowCount(static_cast<int>(pieces.size()));
        for (int i = 0; i < static_cast<int>(pieces.size()); ++i) {
            cuts->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(pieces[i].pipe)));
            cuts->setItem(i, 1, new QTableWidgetItem(lengthText(pieces[i].length)));
            cuts->setItem(i, 2, new QTableWidgetItem(QString::number(pieces[i].count)));
        }
        // The bender's table of each bent pipe: feed, turn and bend.
        bending->setRowCount(0);
        for (const auto& bend : piping::routeBends(plan)) {
            for (std::size_t i = 0; i < bend.table.steps.size(); ++i) {
                const auto& step = bend.table.steps[i];
                const int row = bending->rowCount();
                bending->insertRow(row);
                bending->setItem(row, 0, new QTableWidgetItem(i == 0 ? QString::fromStdString(bend.name) : QString()));
                bending->setItem(row, 1, new QTableWidgetItem(QString::number(i + 1)));
                bending->setItem(row, 2, new QTableWidgetItem(lengthText(step.feed)));
                bending->setItem(row, 3, new QTableWidgetItem(step.angle > 0.0 ? QString::number(step.rotation, 'f', 1) : QString()));
                bending->setItem(row, 4, new QTableWidgetItem(step.angle > 0.0 ? QString::number(step.angle, 'f', 1) : QString()));
            }
        }
        lists->setTabVisible(2, bending->rowCount() > 0);
        // The expansion between the fixed points, at the operating temperature.
        const auto grown = piping::routeExpansion(route);
        expansion->setRowCount(static_cast<int>(grown.checks.size()));
        for (std::size_t i = 0; i < grown.checks.size(); ++i) {
            auto* item = new QTableWidgetItem(QString::fromStdString(grown.checks[i].text));
            if (!grown.checks[i].ok) item->setForeground(QColor(0xc0, 0x39, 0x2b));
            expansion->setItem(static_cast<int>(i), 0, item);
        }
        expansion->resizeRowsToContents();
        lists->setTabVisible(3, !grown.checks.empty());
        // Slope, vents and drains (clashes with the model are checked when it is laid).
        // and the wall the design pressure needs.
        const auto warnings = piping::routeWarnings(route);
        const auto walls = piping::routeWallChecks(route, plan);
        const auto stress = piping::routeStressChecks(route, plan);
        checks->setRowCount(static_cast<int>(warnings.size() + walls.size() + stress.size()));
        int row = 0;
        neededWall.clear();
        for (const auto& w : walls) {
            if (!w.ok && !w.suggested.empty() && w.size == spec["size"] && neededWall.empty()) neededWall = w.suggested;

            auto* item = new QTableWidgetItem(QString::fromStdString(w.text));
            item->setForeground(w.ok ? QColor(0x1e, 0x84, 0x49) : QColor(0xc0, 0x39, 0x2b));
            item->setToolTip(QString::fromStdString(w.basis));
            checks->setItem(row++, 0, item);
        }
        for (const auto& c : stress) {
            auto* item = new QTableWidgetItem(QString::fromStdString(c.text));
            item->setForeground(c.ok ? QColor(0x1e, 0x84, 0x49) : QColor(0xc0, 0x39, 0x2b));
            item->setToolTip(tr("A basic check by hand rules (EN 13480-3 12.3 / ASME B31.3): not a stress analysis."));
            checks->setItem(row++, 0, item);
        }
        for (const std::string& warning : warnings) {
            auto* item = new QTableWidgetItem(QString::fromStdString(warning));
            item->setForeground(QColor(0xc0, 0x39, 0x2b));
            checks->setItem(row++, 0, item);
        }
        lists->setTabVisible(4, row > 0);
        wallButton->setEnabled(!neededWall.empty());
        const auto loads = piping::routeSupportLoads(route, plan);
        supportTable->setRowCount(static_cast<int>(loads.size()));
        const auto what = [&](const std::string& w) {
            if (w == "variable spring") return tr("Variable spring");
            if (w == "constant hanger") return tr("Constant hanger");
            if (w == "nozzle") return tr("Equipment Nozzle");
            if (w == "flanged end") return tr("Flanged end");
            return pipingText(piping::pipingOptionName("type", w));
        };
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const auto& l = loads[i];
            const int r = static_cast<int>(i);
            const auto set = [&](int c, const QString& text) {
                auto* item = new QTableWidgetItem(text);
                if (c >= 2 && c != 4 && c != 8) item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                if (!l.ok) item->setForeground(QColor(0xc0, 0x39, 0x2b));
                item->setToolTip(QString::fromStdString(l.text));
                supportTable->setItem(r, c, item);
            };
            set(0, QString::fromStdString(l.mark == "start" ? "↤" : l.mark == "end" ? "↦" : l.mark));
            set(1, what(l.what));
            set(2, QString::number(l.load / 1000.0, 'f', 2));
            set(3, QString::number(l.movement, 'f', 1));
            QString spring, hot, cold, var;
            if (l.spring.ok && l.spring.type == "variable") {
                spring = tr("Size %1 %2").arg(QString::fromStdString(l.spring.size), QString::fromStdString(l.spring.series)) +
                         (l.count > 1 ? QStringLiteral(" (2×)") : QString()) + tr(", %1 N/mm").arg(l.spring.rate, 0, 'f', 1);
                hot = QString::number(l.spring.hot / 1000.0, 'f', 2);
                cold = QString::number(l.spring.cold / 1000.0, 'f', 2);
                var = QString::number(l.spring.variability * 100.0, 'f', 1);
            } else if (l.spring.ok) {
                spring = tr("Size %1, travel %2 mm").arg(QString::fromStdString(l.spring.size)).arg(l.spring.travel, 0, 'f', 0) +
                         (l.count > 1 ? QStringLiteral(" (2×)") : QString());
                hot = cold = QString::number(l.spring.hot / 1000.0, 'f', 2);
                var = QStringLiteral("0");
            }
            set(4, spring);
            set(5, hot);
            set(6, cold);
            set(7, var);
            set(8, QString::fromStdString(l.rod));
        }
        lists->setTabVisible(5, !loads.empty());
        // The nozzles: this route as it stands in the dialog, the others as kept.
        std::vector<ctrl3d::io::NozzleLoadReport> onNozzles;
        if (anyNozzle) {
            std::vector<piping::PipeRoute> all;
            for (const auto& other : ctrl3d::io::routesOf(m_document)) {
                if (other.name != route.name) all.push_back(other);
            }
            all.push_back(route);
            for (const auto& r : ctrl3d::io::nozzleLoads(m_document, all, 1.0)) {
                if (std::find(r.routes.begin(), r.routes.end(), route.name) != r.routes.end()) onNozzles.push_back(r);
            }
        }
        nozzleTable->setRowCount(static_cast<int>(onNozzles.size()));
        for (std::size_t i = 0; i < onNozzles.size(); ++i) {
            const auto& r = onNozzles[i];
            QStringList routes;
            for (const auto& name : r.routes) routes << QString::fromStdString(name);
            const auto set = [&](int c, const QString& text) {
                auto* item = new QTableWidgetItem(text);
                if (r.check.known && !r.check.ok) item->setForeground(QColor(0xc0, 0x39, 0x2b));
                item->setToolTip(QString::fromStdString(r.text));
                nozzleTable->setItem(static_cast<int>(i), c, item);
            };
            set(0, QString::fromStdString(r.nozzle.ref()));
            set(1, routes.join(QStringLiteral(", ")));
            set(2, QString::number(std::hypot(r.force[0], r.force[1], r.force[2]) / 1000.0, 'f', 2));
            set(3, QString::number(std::hypot(r.moment[0], r.moment[1], r.moment[2]) / 1000.0, 'f', 2));
            set(4, r.check.known ? QStringLiteral("%1 % (%2)").arg(r.check.ratio * 100.0, 0, 'f', 0).arg(QString::fromStdString(r.check.worst))
                                 : QStringLiteral("-"));
            set(5, r.check.known ? (r.check.ok ? tr("Within API 610 table 5") : tr("Too much: a spring or an anchor near it, a longer leg off it"))
                                 : tr("For the equipment's maker to check (WRC 107 / 537)"));
        }
        lists->setTabVisible(6, !onNozzles.empty());
        testList->clear();
        if (!plan.pieces.empty()) {
            for (const std::string& line : piping::routePressureTest(route, plan).lines) testList->addItem(QString::fromStdString(line));
        }
    };

    const auto fillSizes = [&](QComboBox* box, const std::string& chosen) {
        const QSignalBlocker block(box);
        box->clear();
        box->addItem(tr("As the route"), QString());
        for (const std::string& s : sizes) box->addItem(QString::fromStdString(s), QString::fromStdString(s));
        box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(chosen))));
    };

    const auto addRunPane = [&](const piping::PipeRun& run) {
        auto* page = new QWidget(runs);
        auto* pageLayout = new QVBoxLayout(page);
        auto* form = new QFormLayout;
        pageLayout->addLayout(form);
        RunPane pane;
        pane.size = new QComboBox(page);
        fillSizes(pane.size, run.size);
        form->addRow(tr("Size:"), pane.size);
        const auto ends = [&](const std::string& chosen) {
            auto* box = new QComboBox(page);
            box->addItem(tr("Open"), QStringLiteral("open"));
            box->addItem(tr("Flange"), QStringLiteral("flange"));
            box->addItem(tr("Cap"), QStringLiteral("cap"));
            box->addItem(tr("Equipment Nozzle"), QStringLiteral("nozzle"));
            box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(chosen))));
            return box;
        };
        pane.start = ends(run.start);
        pane.finish = ends(run.finish);
        form->addRow(tr("Start:"), pane.start);
        form->addRow(tr("End:"), pane.finish);
        pane.points = new QTableWidget(0, 8, page);
        pane.points->setHorizontalHeaderLabels({QStringLiteral("X (mm)"), QStringLiteral("Y (mm)"), QStringLiteral("Z (mm)"),
                                                tr("Flanged Joint"), tr("Valve"), tr("Field Weld"), tr("Fixing"), tr("Instrument")});
        // The coordinates keep room for their numbers; the choices beside them as wide as they need.
        pane.points->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
        pane.points->horizontalHeader()->setMinimumSectionSize(40);
        for (int c = 0; c < 3; ++c) pane.points->setColumnWidth(c, 78);
        pane.points->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
        pane.points->horizontalHeader()->setSectionResizeMode(4, QHeaderView::ResizeToContents);
        pane.points->horizontalHeader()->setSectionResizeMode(5, QHeaderView::ResizeToContents);
        pane.points->horizontalHeader()->setSectionResizeMode(6, QHeaderView::ResizeToContents);
        pane.points->horizontalHeader()->setSectionResizeMode(7, QHeaderView::ResizeToContents);
        for (std::size_t i = 0; i < run.points.size(); ++i) {
            const int row = pane.points->rowCount();
            pane.points->insertRow(row);
            setPointRow(pane.points, row, run.points[i], run.flangedAt(i), run.valveAt(i), run.fieldWeldAt(i), run.fixingAt(i), run.instrumentAt(i));
        }
        pageLayout->addWidget(pane.points, 1);
        connect(pane.size, &QComboBox::currentIndexChanged, &dialog, [&] { update(); });
        connect(pane.start, &QComboBox::currentIndexChanged, &dialog, [&] { update(); });
        connect(pane.finish, &QComboBox::currentIndexChanged, &dialog, [&] { update(); });
        connect(pane.points, &QTableWidget::itemChanged, &dialog, [&] { update(); });
        panes.push_back(pane);
        runs->addTab(page, panes.size() == 1 ? tr("Main Run") : tr("Branch %1").arg(panes.size() - 1));
    };

    std::function<void()> rebuildSpec;
    rebuildSpec = [&] {
        while (specForm->rowCount() > 0) specForm->removeRow(0);
        const auto fields = piping::routeFields(spec);
        const auto cables = spec.find("cables");
        const std::string cableList = cables != spec.end() ? cables->second : std::string();
        const auto flowsAt = spec.find("flows");
        const std::string flowList = flowsAt != spec.end() ? flowsAt->second : std::string();
        spec.clear();
        for (const piping::PipingField& field : fields) spec[field.id] = field.value;
        const bool tray = spec["system"] == "tray";
        if (tray && !cableList.empty()) spec["cables"] = cableList;
        const bool duct = spec["system"] == "duct";
        if (duct && !flowList.empty()) spec["flows"] = flowList;
        for (const piping::PipingField& field : fields) {
            auto* box = new QComboBox(&dialog);
            box->setMaxVisibleItems(20);
            const std::string optionField = field.id.rfind("flange", 0) == 0 ? std::string(1, static_cast<char>(std::tolower(field.id[6]))) + field.id.substr(7) : field.id;
            for (const std::string& option : field.options) {
                box->addItem(pipingText(piping::pipingOptionName(optionField, option)), QString::fromStdString(option));
            }
            box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(field.value))));
            specForm->addRow(pipingText(field.label) + QLatin1Char(':'), box);
            const std::string id = field.id;
            connect(box, &QComboBox::currentIndexChanged, &dialog, [&, box, id](int) {
                spec[id] = box->currentData().toString().toStdString();
                QTimer::singleShot(0, &dialog, [&] { rebuildSpec(); });
            });
            if (field.id == "size") sizes = field.options;
            if (duct && field.id == "diameter") sizes = field.options;
            if (duct && field.id == "width") {
                // A run's own rectangular size: width x height, no flatter than 4 : 1.
                sizes.clear();
                for (const std::string& w : field.options) {
                    for (const std::string& h : field.options) {
                        const double a = std::atof(w.c_str()), b = std::atof(h.c_str());
                        if (b <= a && a <= 4.0 * b) sizes.push_back(w + "x" + h);
                    }
                }
            }
        }
        if (duct) {
            // Outlets' own airflows (the rest share what is left by their ducts' areas).
            auto* flowsEdit = new QLineEdit(QString::fromStdString(flowList), &dialog);
            flowsEdit->setPlaceholderText(tr("e.g. 2:300, 3:450 (run: m³/h at its outlet)"));
            specForm->addRow(tr("Outlet airflows:"), flowsEdit);
            connect(flowsEdit, &QLineEdit::editingFinished, &dialog, [&, flowsEdit] {
                const std::string text = flowsEdit->text().trimmed().toStdString();
                if (text.empty()) spec.erase("flows");
                else spec["flows"] = text;
                update();
            });
        }
        if (tray) {
            // The cables it carries: how many of which outside diameter, for its fill and load.
            auto* cablesEdit = new QLineEdit(QString::fromStdString(cableList), &dialog);
            cablesEdit->setPlaceholderText(tr("e.g. 12x14.5, 6x22, 2x38 (count x outside diameter, mm)"));
            specForm->addRow(tr("Cables:"), cablesEdit);
            connect(cablesEdit, &QLineEdit::editingFinished, &dialog, [&, cablesEdit] {
                const std::string text = cablesEdit->text().trimmed().toStdString();
                if (text.empty()) spec.erase("cables");
                else spec["cables"] = text;
                update();
            });
        }
        for (RunPane& pane : panes) fillSizes(pane.size, pane.size->currentData().toString().toStdString());
        update();
    };

    connect(wallButton, &QPushButton::clicked, &dialog, [&] {
        if (neededWall.empty()) return;
        spec["wall"] = neededWall;
        rebuildSpec();
    });

    // An existing route is shown as it was laid; a new one starts with a run of two points.
    const auto load = [&](const QString& name) {
        const auto found = std::find_if(kept.begin(), kept.end(), [&](const auto& r) { return QString::fromStdString(r.name) == name; });
        while (runs->count() > 0) {
            QWidget* page = runs->widget(0);
            runs->removeTab(0);
            page->deleteLater();
        }
        panes.clear();
        if (found != kept.end()) {
            spec = found->spec;
            rebuildSpec();
            for (const piping::PipeRun& run : found->runs) addRunPane(run);
        } else {
            // A new route of the system its command is for (ducts, cable trays, hydraulic tubes).
            if (!system.isEmpty()) spec = {{"system", system.toStdString()}};
            rebuildSpec();
            piping::PipeRun run;
            run.points = {{0, 0, 0}, {1000, 0, 0}};
            addRunPane(run);
        }
        remove->setEnabled(found != kept.end());
        update();
    };
    connect(nameBox, &QComboBox::currentIndexChanged, &dialog, [&](int) { load(nameBox->currentText()); });
    connect(goOn, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        const piping::PipeRoute route = current();
        const piping::PipeRun& from = route.runs[static_cast<std::size_t>(index)];
        if (from.points.size() < 2) return;
        const auto a = from.points[from.points.size() - 2], b = from.points.back();
        const double l = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        if (l < 1e-6) return;
        piping::PipeRun run;
        run.points = {b, {b[0] + (b[0] - a[0]) / l * 1000.0, b[1] + (b[1] - a[1]) / l * 1000.0, b[2] + (b[2] - a[2]) / l * 1000.0}};
        // A size smaller than the run's own.
        const std::string own = from.size.empty() ? spec["size"] : from.size;
        const auto at = std::find(sizes.begin(), sizes.end(), own);
        run.size = at != sizes.end() && at != sizes.begin() ? *(at - 1) : own;
        run.finish = from.finish;
        RunPane& pane = panes[static_cast<std::size_t>(index)];
        pane.finish->setCurrentIndex(pane.finish->findData(QStringLiteral("open")));
        addRunPane(run);
        runs->setCurrentIndex(runs->count() - 1);
        update();
    });
    connect(addRun, &QPushButton::clicked, &dialog, [&] {
        // A branch starts halfway along the main run's first straight and leaves square to it.
        piping::PipeRun run;
        const piping::PipeRoute route = current();
        if (!route.runs.empty() && route.runs.front().points.size() >= 2) {
            const auto a = route.runs.front().points[0], b = route.runs.front().points[1];
            const std::array<double, 3> mid{(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2};
            const bool vertical = std::abs(b[2] - a[2]) > std::max(std::abs(b[0] - a[0]), std::abs(b[1] - a[1]));
            run.points = {mid, {mid[0] + (vertical ? 500 : 0), mid[1], mid[2] + (vertical ? 0 : 500)}};
        }
        addRunPane(run);
        runs->setCurrentIndex(runs->count() - 1);
        update();
    });
    connect(removeRun, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index <= 0 || index >= static_cast<int>(panes.size())) return;  // the main run stays
        panes.erase(panes.begin() + index);
        QWidget* page = runs->widget(index);
        runs->removeTab(index);
        page->deleteLater();
        update();
    });
    connect(addPoint, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        QTableWidget* table = panes[index].points;
        const int row = table->rowCount();
        // The next point a metre on from the last, along the last straight.
        std::array<double, 3> next{0, 0, 0};
        if (row >= 1) {
            for (int c = 0; c < 3; ++c) next[c] = table->item(row - 1, c) ? table->item(row - 1, c)->text().toDouble() : 0.0;
            next[1] += 1000.0;
        }
        const QSignalBlocker block(table);
        table->insertRow(row);
        setPointRow(table, row, next, false);
        table->setCurrentCell(row, 0);
        update();
    });
    connect(findWay, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        const piping::PipeRoute route = current();
        if (static_cast<std::size_t>(index) >= route.runs.size() || route.runs[index].points.size() < 2) {
            QMessageBox::information(&dialog, tr("Find Route"), tr("Give the run its first and last point (or pick the nozzles) first."));
            return;
        }
        const piping::PipeRun& run = route.runs[index];
        piping::AutoRouteRequest request;
        request.from = run.points.front();
        request.to = run.points.back();
        // An end on a nozzle's face leaves along its axis.
        for (const auto& n : ctrl3d::io::assemblyNozzles(m_document)) {
            const auto near = [&](const std::array<double, 3>& p) { return std::hypot(p[0] - n.point[0], p[1] - n.point[1], p[2] - n.point[2]) < 1.0; };
            if (near(request.from)) request.fromDirection = n.direction;
            if (near(request.to)) request.toDirection = n.direction;
        }
        const std::string size = run.size.empty() ? route.spec.count("size") ? route.spec.at("size") : std::string() : run.size;
        const auto pipe = piping::findPipeSize(route.spec.count("standard") ? route.spec.at("standard") : "en10220", size);
        const auto steel = piping::findPipeSize("en10220", size);
        request.outside = pipe ? pipe->outside : steel ? steel->outside : 114.3;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        request.obstacles = ctrl3d::geom::routeObstacles(m_document, m_assemblyBuilder->build(m_document), route.name);
        const bool shoes = route.spec.count("supports") && route.spec.at("supports") == "shoe";
        for (const piping::PipeRack& rack : ctrl3d::io::racksOf(m_document)) {
            for (const auto& c : piping::rackCorridors(rack, request.outside, shoes ? 100.0 : 0.0)) request.corridors.push_back(c);
        }
        const piping::AutoRouteResult way = piping::autoRoute(request);
        QApplication::restoreOverrideCursor();
        if (way.points.empty()) {
            QMessageBox::warning(&dialog, tr("Find Route"), tr("No way found:\n%1").arg(QString::fromStdString(way.problem)));
            return;
        }
        QTableWidget* table = panes[static_cast<std::size_t>(index)].points;
        {
            const QSignalBlocker block(table);
            table->setRowCount(0);
            for (const auto& p : way.points) {
                const int row = table->rowCount();
                table->insertRow(row);
                setPointRow(table, row, p, false);
            }
        }
        RunPane& pane = panes[static_cast<std::size_t>(index)];
        if (std::hypot(request.fromDirection[0], request.fromDirection[1], request.fromDirection[2]) > 0.5) pane.start->setCurrentIndex(std::max(0, pane.start->findData(QStringLiteral("nozzle"))));
        if (std::hypot(request.toDirection[0], request.toDirection[1], request.toDirection[2]) > 0.5) pane.finish->setCurrentIndex(std::max(0, pane.finish->findData(QStringLiteral("nozzle"))));
        update();
    });
    connect(slopeButton, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        const piping::PipeRoute route = current();
        std::map<std::string, std::string> spec;
        for (const auto& field : piping::routeFields(route.spec)) spec[field.id] = field.value;
        const double slope = spec["slope"] == "none" ? 0.0 : std::atof(spec["slope"].c_str()) / 100.0;
        if (!(slope > 0.0)) {
            statusBar()->showMessage(tr("Choose a slope in the pipe class first."), 5000);
            return;
        }
        const piping::PipeRun sloped = piping::slopedRun(route.runs[static_cast<std::size_t>(index)], slope);
        QTableWidget* table = panes[static_cast<std::size_t>(index)].points;
        const QSignalBlocker block(table);
        for (int row = 0; row < table->rowCount() && row < static_cast<int>(sloped.points.size()); ++row) {
            table->setItem(row, 1, new QTableWidgetItem(QString::number(std::round(sloped.points[static_cast<std::size_t>(row)][1] * 10.0) / 10.0, 'g', 10)));
        }
        update();
    });
    connect(removePoint, &QPushButton::clicked, &dialog, [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        QTableWidget* table = panes[index].points;
        const int row = table->currentRow() >= 0 ? table->currentRow() : table->rowCount() - 1;
        if (row >= 0) table->removeRow(row);
        update();
    });
    // Picking in the model needs the main window: the dialog steps aside (ends its loop) and
    // comes back with the points added.
    constexpr int kPicking = 2;
    connect(pickPoints, &QPushButton::clicked, &dialog, [&] { dialog.done(kPicking); });
    const auto pickInModel = [&] {
        const int index = runs->currentIndex();
        if (index < 0 || index >= static_cast<int>(panes.size())) return;
        QTableWidget* table = panes[static_cast<std::size_t>(index)].points;
        const auto cell = [&](int row, int c) {
            const QTableWidgetItem* item = table->item(row, c);
            return item != nullptr ? item->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble() : 0.0;
        };
        const auto append = [&](const std::array<double, 3>& p) {
            const int row = table->rowCount();
            table->insertRow(row);
            setPointRow(table, row, p, false);
        };
        // A click on an equipment's nozzle (its flange) starts the run on its face, or ends it there:
        // along its axis, in its size, the end a nozzle.
        const std::vector<ctrl3d::io::AssemblyNozzle> nozzles = ctrl3d::io::assemblyNozzles(m_document);
        const auto nozzleAt = [&](const std::array<double, 3>& p) -> const ctrl3d::io::AssemblyNozzle* {
            const ctrl3d::io::AssemblyNozzle* best = nullptr;
            double nearest = 0.0;
            for (const auto& n : nozzles) {
                const auto pipe = piping::findPipeSize("en10220", n.size);
                const double reach = (pipe ? pipe->outside : 100.0) + 60.0;
                const double d = std::hypot(p[0] - n.point[0], p[1] - n.point[1], p[2] - n.point[2]);
                if (d < reach && (best == nullptr || d < nearest)) {
                    best = &n;
                    nearest = d;
                }
            }
            return best;
        };
        std::optional<std::array<double, 3>> nozzleFace;  // the face to end on, after the point on its axis
        QEventLoop picking;
        const QMetaObject::Connection picked = connect(m_viewport, &Viewport::pointPicked, &dialog, [&](const QVector3D& at) {
            std::array<double, 3> p{at.x(), at.y(), at.z()};
            const QSignalBlocker block(table);
            RunPane& pane = panes[static_cast<std::size_t>(index)];
            if (const auto* nozzle = nozzleAt(p)) {
                const auto& f = nozzle->point;
                const auto& d = nozzle->direction;
                const std::array<double, 3> axis{f[0] + 300.0 * d[0], f[1] + 300.0 * d[1], f[2] + 300.0 * d[2]};
                pane.size->setCurrentIndex(std::max(0, pane.size->findData(QString::fromStdString(nozzle->size))));
                if (table->rowCount() == 0) {
                    append(f);
                    append(axis);
                    pane.start->setCurrentIndex(std::max(0, pane.start->findData(QStringLiteral("nozzle"))));
                    update();
                    return;
                }
                // To the point off its axis first (the corners as the mode lays them), then onto its face.
                p = axis;
                pane.finish->setCurrentIndex(std::max(0, pane.finish->findData(QStringLiteral("nozzle"))));
                nozzleFace = f;
            }
            const int rows = table->rowCount();
            const int mode = square->currentData().toInt();
            if (mode != 0 && rows > 0) {
                std::array<double, 3> corner{cell(rows - 1, 0), cell(rows - 1, 1), cell(rows - 1, 2)};
                const auto left = [&](int from) {
                    for (int rest = from; rest < 3; ++rest) {
                        if (std::abs(p[rest] - corner[rest]) >= 0.05) return true;
                    }
                    return false;
                };
                if (mode == 1) {
                    // Corners between the last point and this one: along X, then Y, then Z.
                    for (int axis = 0; axis < 2; ++axis) {
                        if (std::abs(p[axis] - corner[axis]) < 0.05) continue;
                        corner[axis] = p[axis];
                        if (left(axis + 1)) append(corner);
                    }
                } else {
                    // The smallest way off first along its axis, then along the larger of the other two
                    // as far as it goes beyond the smaller, the rest at 45°.
                    std::array<int, 3> axes{0, 1, 2};
                    std::sort(axes.begin(), axes.end(), [&](int a, int b) {
                        return std::abs(p[a] - corner[a]) < std::abs(p[b] - corner[b]);
                    });
                    if (std::abs(p[axes[0]] - corner[axes[0]]) >= 0.05) {
                        corner[axes[0]] = p[axes[0]];
                        if (left(0)) append(corner);
                    }
                    const int big = axes[2], small = axes[1];
                    const double extra = std::abs(p[big] - corner[big]) - std::abs(p[small] - corner[small]);
                    if (extra >= 0.05 && std::abs(p[small] - corner[small]) >= 0.05) {
                        corner[big] += (p[big] > corner[big] ? 1.0 : -1.0) * extra;
                        append(corner);
                    }
                }
            }
            append(p);
            if (nozzleFace) {
                append(*nozzleFace);
                nozzleFace.reset();
            }
            update();
        });
        // Points of any run moved, put in or taken out on the model.
        const auto tableOf = [&](int run) -> QTableWidget* {
            return run >= 0 && run < static_cast<int>(panes.size()) ? panes[static_cast<std::size_t>(run)].points : nullptr;
        };
        const QMetaObject::Connection moved = connect(m_viewport, &Viewport::routePointMoved, &dialog, [&](int run, int index, const QVector3D& at) {
            QTableWidget* t = tableOf(run);
            if (t == nullptr || index >= t->rowCount()) return;
            const QSignalBlocker block(t);
            const bool flange = t->item(index, 3) != nullptr && t->item(index, 3)->checkState() == Qt::Checked;
            setPointRow(t, index, {at.x(), at.y(), at.z()}, flange, valveIn(t, index), checkedIn(t, index, 5), fixingIn(t, index), instrumentIn(t, index));
            update();
        });
        const QMetaObject::Connection inserted = connect(m_viewport, &Viewport::routePointInserted, &dialog, [&](int run, int index, const QVector3D& at) {
            QTableWidget* t = tableOf(run);
            if (t == nullptr || index > t->rowCount()) return;
            const QSignalBlocker block(t);
            t->insertRow(index);
            setPointRow(t, index, {at.x(), at.y(), at.z()}, false);
            update();
        });
        const QMetaObject::Connection removed = connect(m_viewport, &Viewport::routePointRemoved, &dialog, [&](int run, int index) {
            QTableWidget* t = tableOf(run);
            if (t == nullptr || index >= t->rowCount()) return;
            t->removeRow(index);
            update();
        });
        const QMetaObject::Connection done = connect(m_viewport, &Viewport::pointPickingFinished, &picking, &QEventLoop::quit);
        m_viewport->setFocus();
        m_viewport->setPointPicking(true);
        picking.exec();
        m_viewport->setPointPicking(false);
        disconnect(picked);
        disconnect(moved);
        disconnect(inserted);
        disconnect(removed);
        disconnect(done);
        update();
    };
    connect(copy, &QPushButton::clicked, &dialog, [&] {
        QString text = tr("Part") + QLatin1Char('\t') + tr("Quantity") + QLatin1Char('\t') + tr("Length (mm)") + QLatin1Char('\n');
        for (int i = 0; i < bill->rowCount(); ++i) {
            text += bill->item(i, 0)->text() + QLatin1Char('\t') + bill->item(i, 1)->text() + QLatin1Char('\t') +
                    bill->item(i, 2)->text() + QLatin1Char('\n');
        }
        text += QLatin1Char('\n') + tr("Pipe") + QLatin1Char('\t') + tr("Length (mm)") + QLatin1Char('\t') + tr("Quantity") + QLatin1Char('\n');
        for (int i = 0; i < cuts->rowCount(); ++i) {
            text += cuts->item(i, 0)->text() + QLatin1Char('\t') + cuts->item(i, 1)->text() + QLatin1Char('\t') +
                    cuts->item(i, 2)->text() + QLatin1Char('\n');
        }
        // The support list, when there is one.
        if (supportTable->rowCount() > 0) {
            text += QLatin1Char('\n');
            for (int c = 0; c < supportTable->columnCount(); ++c) {
                text += supportTable->horizontalHeaderItem(c)->text() + (c + 1 < supportTable->columnCount() ? QLatin1Char('\t') : QLatin1Char('\n'));
            }
            for (int i = 0; i < supportTable->rowCount(); ++i) {
                for (int c = 0; c < supportTable->columnCount(); ++c) {
                    const QTableWidgetItem* item = supportTable->item(i, c);
                    text += (item ? item->text() : QString()) + (c + 1 < supportTable->columnCount() ? QLatin1Char('\t') : QLatin1Char('\n'));
                }
            }
        }
        QApplication::clipboard()->setText(text);
        statusBar()->showMessage(tr("The parts list and the cut list are on the clipboard."), 5000);
    });
    connect(pcf, &QPushButton::clicked, &dialog, [&] {
        const piping::PipeRoute route = current();
        const QString base = m_filePath.isEmpty() ? QString::fromStdString(route.name) : QFileInfo(m_filePath).dir().filePath(QString::fromStdString(route.name));
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export PCF"), base + QStringLiteral(".pcf"), tr("Piping Component File (*.pcf)"));
        if (path.isEmpty()) return;
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            QMessageBox::warning(&dialog, tr("Export PCF"), tr("The file could not be saved:\n%1").arg(path));
            return;
        }
        file.write(QByteArray::fromStdString(piping::routePcf(route)));
        statusBar()->showMessage(tr("Saved %1.").arg(QDir::toNativeSeparators(path)), 5000);
    });
    connect(fabrication, &QPushButton::clicked, &dialog, [&] {
        const piping::PipeRoute route = current();
        const QString base = m_filePath.isEmpty() ? QString::fromStdString(route.name) : QFileInfo(m_filePath).dir().filePath(QString::fromStdString(route.name));
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export Weld Log and MTO"), base + QStringLiteral(" - MTO.xlsx"),
                                                          tr("Excel workbook (*.xlsx)"));
        if (path.isEmpty()) return;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        // The masses come from the parts laid: this route as it lies in the assembly.
        const auto lines = ctrl3d::geom::materialTakeOff(m_document, m_assemblyBuilder->build(m_document), {route});
        const std::vector<ctrl3d::io::XlsxSheet> sheets = {ctrl3d::io::takeOffSheet(lines),
                                                           ctrl3d::io::weldLogSheet(route.name, piping::routeWeldLog(route, piping::planRoute(route)))};
        std::string error;
        const bool saved = ctrl3d::io::writeXlsx(path.toStdString(), sheets, error);
        QApplication::restoreOverrideCursor();
        if (!saved) {
            QMessageBox::warning(&dialog, tr("Export Weld Log and MTO"), tr("The file could not be saved:\n%1").arg(path));
            return;
        }
        statusBar()->showMessage(tr("Saved %1.").arg(QDir::toNativeSeparators(path)), 5000);
    });
    connect(lineListButton, &QPushButton::clicked, &dialog, [&] {
        // The routes as kept, with the one in the dialog as it now is.
        std::vector<piping::PipeRoute> all = ctrl3d::io::routesOf(m_document);
        const piping::PipeRoute now = current();
        const auto same = std::find_if(all.begin(), all.end(), [&](const piping::PipeRoute& r) { return r.name == now.name; });
        if (same != all.end()) *same = now;
        else all.push_back(now);
        QString text = tr("Line") + QLatin1Char('\t') + tr("Sizes") + QLatin1Char('\t') + tr("Pipe Class") + QLatin1Char('\t') + tr("Medium") +
                       QLatin1Char('\t') + tr("Pressure") + QLatin1Char('\t') + tr("Temperature") + QLatin1Char('\t') + tr("Insulation") +
                       QLatin1Char('\t') + tr("Pipe (m)") + QLatin1Char('\t') + tr("Welds") + QLatin1Char('\n');
        for (const auto& row : piping::lineList(all)) {
            text += QString::fromStdString(row.line) + QLatin1Char('\t') + QString::fromStdString(row.sizes) + QLatin1Char('\t') +
                    pipingText(row.pipeClass) + QLatin1Char('\t') + pipingText(row.medium) + QLatin1Char('\t') + QString::fromStdString(row.pressure) +
                    QLatin1Char('\t') + QString::fromStdString(row.temperature) + QLatin1Char('\t') + pipingText(row.insulation) + QLatin1Char('\t') +
                    QString::number(row.pipeLength / 1000.0, 'f', 2) + QLatin1Char('\t') + QString::number(row.welds) + QLatin1Char('\n');
        }
        QApplication::clipboard()->setText(text);
        statusBar()->showMessage(tr("The line list is on the clipboard."), 5000);
    });
    bool removing = false, drawing = false, spoolDrawing = false;
    connect(isometric, &QPushButton::clicked, &dialog, [&] {
        drawing = true;
        dialog.accept();
    });
    connect(spoolButton, &QPushButton::clicked, &dialog, [&] {
        drawing = spoolDrawing = true;
        dialog.accept();
    });
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        removing = true;
        dialog.accept();
    });

    load(nameBox->currentText());
    dialog.resize(1440, 760);
    int answer = dialog.exec();
    while (answer == kPicking) {
        pickInModel();
        answer = dialog.exec();
    }
    m_viewport->setRoutePreview({});
    m_viewport->setDeformedShape({}, QString());
    if (answer != QDialog::Accepted) {
        return;
    }
    const piping::PipeRoute route = current();
    if (removing) {
        std::vector<ctrl3d::core::Component> components;
        std::vector<ctrl3d::core::Mate> mates;
        std::map<std::string, std::string> properties;
        ctrl3d::io::withoutRoute(m_document, route.name, components, mates, properties);
        m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(components, mates, properties,
                                                                                      "Remove route " + route.name));
        refreshAll();
        return;
    }
    // The parts are kept beside a saved assembly, like the library's; otherwise in the program's folder.
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) {
        folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    }
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto made = ctrl3d::io::makeRoute(m_document, route, folder.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!made) {
        QMessageBox::warning(this, tr("Pipe Route"), tr("The route cannot be laid:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    for (auto& component : made->components) {
        if (component.id == 0) component.fixed = true;  // where the route puts it
    }
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                  "Pipe route " + route.name));
    refreshAll(true);
    // What the new route runs into: its own components against everything else.
    {
        const std::string prefix = route.name + ": ";
        const auto ours = [&](ctrl3d::core::ComponentId id) {
            const ctrl3d::core::Component* c = m_document.findComponent(id);
            return c != nullptr && c->name.rfind(prefix, 0) == 0;
        };
        std::vector<ctrl3d::geom::CollisionPair> clashes;
        for (const auto& pair : collisionsAt(m_document.components(), true)) {
            if (ours(pair.a) != ours(pair.b)) clashes.push_back(pair);
        }
        if (!clashes.empty()) {
            showCollisions(clashes);
            QStringList names;
            for (const auto& pair : clashes) {
                const auto* other = m_document.findComponent(ours(pair.a) ? pair.b : pair.a);
                const auto* mine = m_document.findComponent(ours(pair.a) ? pair.a : pair.b);
                if (other != nullptr && mine != nullptr && names.size() < 12) {
                    names << QStringLiteral("%1 – %2").arg(QString::fromStdString(mine->name), QString::fromStdString(other->name));
                }
            }
            QMessageBox::warning(this, tr("Pipe Route"), tr("The route runs into other components (shown red):\n%1").arg(names.join(QLatin1Char('\n'))));
        }
    }
    if (drawing) {
        // The isometric beside the assembly ("Plant - Route1 isometric"), opened in its own tab.
        const QString base = m_filePath.isEmpty() ? QStringLiteral("Assembly") : QFileInfo(m_filePath).completeBaseName();
        QString file = base + QStringLiteral(" - ") + QString::fromStdString(route.name) +
                       (spoolDrawing ? QStringLiteral(" spools.ctrl3ddrw") : QStringLiteral(" isometric.ctrl3ddrw"));
        file = QString::fromStdString(ctrl3d::io::partFileName(file.toStdString()));
        file.chop(7);  // partFileName's ".ctrl3d"
        const QString path = QDir(folder).filePath(QStringLiteral("../") + file);
        const QString target = m_filePath.isEmpty() ? QDir(folder).filePath(file) : QDir::cleanPath(path);
        const ctrl3d::core::Document iso =
            spoolDrawing ? piping::routeSpoolDrawing(route, tr("Spools %1").arg(QString::fromStdString(route.name)).toStdString())
                         : piping::routeIsometric(route, tr("Isometric %1").arg(QString::fromStdString(route.name)).toStdString());
        if (!ctrl3d::io::save(iso, target.toStdString(), error)) {
            QMessageBox::warning(this, tr("Pipe Route"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        openFile(target);
        return;
    }
    statusBar()->showMessage(tr("Route %1 - pieces: %2, pipe: %3 m, welds: %4.")
                                 .arg(QString::fromStdString(route.name))
                                 .arg(made->plan.pieces.size())
                                 .arg(made->plan.pipeLength / 1000.0, 0, 'f', 2)
                                 .arg(made->plan.welds.size()),
                             8000);
}

// The P&ID of the assembly's routes, saved beside it ("Plant - P&ID") and opened in its own tab.
void MainWindow::pipePid() {
    namespace piping = ctrl3d::core::piping;
    const std::vector<piping::PipeRoute> routes = ctrl3d::io::routesOf(m_document);
    if (routes.empty()) {
        QMessageBox::information(this, tr("P&ID"), tr("The assembly has no pipe routes. Lay one with Pipe Route first."));
        return;
    }
    const QString base = m_filePath.isEmpty() ? QStringLiteral("Assembly") : QFileInfo(m_filePath).completeBaseName();
    QString file = QString::fromStdString(ctrl3d::io::partFileName((base + QStringLiteral(" - PID.ctrl3ddrw")).toStdString()));
    file.chop(7);  // partFileName's ".ctrl3d"
    const QString folder = m_filePath.isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) : QFileInfo(m_filePath).absolutePath();
    QDir().mkpath(folder);
    const QString target = QDir(folder).filePath(file);

    // What is added by hand, kept in the assembly: instruments, control valves, the signal lines of
    // the control loops, notes, lines moved on the sheet.
    const auto kept = m_document.properties().find(piping::kPidProperty);
    piping::PidEdits edits = kept == m_document.properties().end() ? piping::PidEdits{} : piping::pidEditsFromText(kept->second);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("P&ID"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* intro = new QLabel(tr("The lines, valves, instruments and equipment come from the routes. Add here what the "
                                "routes do not say; it is kept with the assembly and drawn each time the P&ID is made."),
                             &dialog);
    intro->setWordWrap(true);
    layout->addWidget(intro);
    // The whole plant on one sheet, joined at its equipment, or each line on its own.
    auto* drawn = new QComboBox(&dialog);
    drawn->addItem(tr("Whole plant, lines joined at the equipment"), QStringLiteral("plant"));
    drawn->addItem(tr("Line by line"), QStringLiteral("lines"));
    drawn->setCurrentIndex(std::max(0, drawn->findData(QSettings().value(QStringLiteral("pid/layout"), QStringLiteral("plant")).toString())));
    auto* drawnRow = new QFormLayout;
    drawnRow->addRow(tr("Layout:"), drawn);
    layout->addLayout(drawnRow);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto equipment = ctrl3d::geom::pidEquipment(m_document, m_assemblyBuilder->build(m_document), routes);
    QApplication::restoreOverrideCursor();
    QStringList equipmentNames = {QString()};
    for (const auto& e : equipment) {
        if (!equipmentNames.contains(QString::fromStdString(e.name))) equipmentNames << QString::fromStdString(e.name);
    }
    QStringList equipmentLabels = equipmentNames;
    equipmentLabels[0] = tr("(on the route)");
    auto* tabs = new QTabWidget(&dialog);
    layout->addWidget(tabs);
    QStringList routeNames;
    for (const auto& r : routes) routeNames << QString::fromStdString(r.name);
    const auto table = [&](const QStringList& headers) {
        auto* t = new QTableWidget(0, static_cast<int>(headers.size()), &dialog);
        t->setHorizontalHeaderLabels(headers);
        t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        t->verticalHeader()->hide();
        return t;
    };
    // A choice in a cell: its values, shown by their labels (the values themselves when none).
    const auto combo = [&](QTableWidget* t, int row, int column, const QStringList& items, const QString& value, const QStringList& labels = {}) {
        auto* box = new QComboBox(t);
        for (int i = 0; i < items.size(); ++i) box->addItem(i < labels.size() ? labels[i] : items[i], items[i]);
        box->setCurrentIndex(std::max(0, box->findData(value)));
        t->setCellWidget(row, column, box);
    };
    const QStringList locationNames = {tr("Field"), tr("Control room panel"), tr("Local panel"), tr("DCS")};
    const QStringList kindNames = {tr("Electric"), tr("Pneumatic"), tr("Data link")};
    const auto text = [](QTableWidget* t, int row, int column, const QString& value) { t->setItem(row, column, new QTableWidgetItem(value)); };
    const QStringList locations = {QStringLiteral("field"), QStringLiteral("panel"), QStringLiteral("local"), QStringLiteral("dcs")};
    const QStringList fails = {QStringLiteral("FC"), QStringLiteral("FO"), QStringLiteral("FL")};
    const QStringList kinds = {QStringLiteral("electric"), QStringLiteral("pneumatic"), QStringLiteral("data")};
    auto* instruments = table({tr("Tag"), tr("Route"), tr("Run"), tr("Along (%)"), tr("Where"), tr("On the line"), tr("On equipment")});
    const auto addInstrument = [&](const piping::PidInstrument& i) {
        const int row = instruments->rowCount();
        instruments->insertRow(row);
        text(instruments, row, 0, QString::fromStdString(i.tag));
        combo(instruments, row, 1, routeNames, QString::fromStdString(i.route));
        text(instruments, row, 2, QString::number(i.run + 1));
        text(instruments, row, 3, QString::number(i.at * 100.0, 'f', 0));
        combo(instruments, row, 4, locations, QString::fromStdString(i.location), locationNames);
        combo(instruments, row, 5, {QStringLiteral("1"), QStringLiteral("0")}, i.online ? QStringLiteral("1") : QStringLiteral("0"),
              {tr("Yes"), tr("No (controller)")});
        combo(instruments, row, 6, equipmentNames, QString::fromStdString(i.equipment), equipmentLabels);
    };
    auto* valves = table({tr("Tag"), tr("Route"), tr("Run"), tr("Along (%)"), tr("Fails"), tr("Actuator")});
    const auto addValve = [&](const piping::PidControlValve& v) {
        const int row = valves->rowCount();
        valves->insertRow(row);
        text(valves, row, 0, QString::fromStdString(v.tag));
        combo(valves, row, 1, routeNames, QString::fromStdString(v.route));
        text(valves, row, 2, QString::number(v.run + 1));
        text(valves, row, 3, QString::number(v.at * 100.0, 'f', 0));
        combo(valves, row, 4, fails, QString::fromStdString(v.fail));
        combo(valves, row, 5, {QStringLiteral("0"), QStringLiteral("1")}, v.onoff ? QStringLiteral("1") : QStringLiteral("0"),
              {tr("Diaphragm (control)"), tr("Piston (on/off)")});
    };
    auto* links = table({tr("From tag"), tr("To tag"), tr("Signal")});
    const auto addLink = [&](const piping::PidSignal& g) {
        const int row = links->rowCount();
        links->insertRow(row);
        text(links, row, 0, QString::fromStdString(g.from));
        text(links, row, 1, QString::fromStdString(g.to));
        combo(links, row, 2, kinds, QString::fromStdString(g.kind), kindNames);
    };
    auto* notes = table({tr("Sheet"), tr("X (mm)"), tr("Y (mm)"), tr("Text")});
    const auto addNote = [&](const piping::PidNote& n) {
        const int row = notes->rowCount();
        notes->insertRow(row);
        text(notes, row, 0, QString::number(n.sheet));
        text(notes, row, 1, QString::number(n.x, 'f', 0));
        text(notes, row, 2, QString::number(n.y, 'f', 0));
        text(notes, row, 3, QString::fromStdString(n.text).replace(QLatin1Char('\n'), QStringLiteral(" | ")));
    };
    auto* moves = table({tr("Route"), tr("Right (mm)"), tr("Up (mm)")});
    const auto addMove = [&](const piping::PidMove& m) {
        const int row = moves->rowCount();
        moves->insertRow(row);
        combo(moves, row, 0, routeNames, QString::fromStdString(m.route));
        text(moves, row, 1, QString::number(m.dx, 'f', 0));
        text(moves, row, 2, QString::number(m.dy, 'f', 0));
    };
    // How each piece of equipment is drawn on the plant's sheet.
    auto* styles = table({tr("Equipment"), tr("Top"), tr("Bottom"), tr("Insulated"), tr("Spray ball"), tr("Manhole"), tr("Jacket"), tr("Agitators"),
                          tr("Status light"), tr("Load cells")});
    const QStringList heads = {QStringLiteral("dished"), QStringLiteral("cone"), QStringLiteral("flat")};
    const QStringList headNames = {tr("Dished"), tr("Cone"), tr("Flat")};
    const QStringList yesNo = {QStringLiteral("0"), QStringLiteral("1")};
    const QStringList yesNoNames = {tr("No"), tr("Yes")};
    const QStringList pieces = equipmentNames.mid(1);
    const auto addStyle = [&](const piping::PidEquipmentStyle& e) {
        const int row = styles->rowCount();
        styles->insertRow(row);
        combo(styles, row, 0, pieces, QString::fromStdString(e.name));
        combo(styles, row, 1, heads, QString::fromStdString(e.top), headNames);
        combo(styles, row, 2, heads, QString::fromStdString(e.bottom), headNames);
        const bool flags[] = {e.insulated, e.sprayball, e.manhole, e.jacket};
        for (int k = 0; k < 4; ++k) combo(styles, row, 3 + k, yesNo, flags[k] ? QStringLiteral("1") : QStringLiteral("0"), yesNoNames);
        combo(styles, row, 7, {QStringLiteral("0"), QStringLiteral("1"), QStringLiteral("2"), QStringLiteral("3")}, QString::number(e.agitators));
        combo(styles, row, 8, yesNo, e.light ? QStringLiteral("1") : QStringLiteral("0"), yesNoNames);
        combo(styles, row, 9, yesNo, e.loadCells ? QStringLiteral("1") : QStringLiteral("0"), yesNoNames);
    };
    for (const auto& e : edits.styles) addStyle(e);
    for (const auto& i : edits.instruments) addInstrument(i);
    for (const auto& v : edits.valves) addValve(v);
    for (const auto& g : edits.links) addLink(g);
    for (const auto& n : edits.notes) addNote(n);
    for (const auto& m : edits.moves) addMove(m);
    const std::string firstRoute = routes.front().name;
    const auto page = [&](QTableWidget* t, const QString& title, const QString& hint, std::function<void()> add) {
        auto* w = new QWidget(&dialog);
        auto* l = new QVBoxLayout(w);
        auto* h = new QLabel(hint, w);
        h->setWordWrap(true);
        l->addWidget(h);
        l->addWidget(t);
        auto* row = new QHBoxLayout;
        auto* addButton = new QPushButton(tr("Add"), w);
        auto* removeButton = new QPushButton(tr("Remove"), w);
        row->addWidget(addButton);
        row->addWidget(removeButton);
        row->addStretch();
        l->addLayout(row);
        connect(addButton, &QPushButton::clicked, &dialog, add);
        connect(removeButton, &QPushButton::clicked, &dialog, [t] {
            if (t->currentRow() >= 0) t->removeRow(t->currentRow());
        });
        tabs->addTab(w, title);
    };
    page(instruments, tr("Instruments"),
         tr("ISA-5.1 tags: the first letter what is measured (F flow, P pressure, T temperature, L level...), then what it "
            "does (I indicates, T transmits, C controls...). On the line it has a process connection; off it is a controller. "
            "On a piece of equipment (a tank's level, a vessel's weight) it is drawn at its shell, its route left aside."),
         [&] { addInstrument({"FT-" + std::to_string(101 + instruments->rowCount()), firstRoute, 0, 0.5, "field", true}); });
    page(valves, tr("Control Valves"),
         tr("A control valve with a diaphragm actuator, or an on/off valve with a piston actuator; FC fails closed, FO open, FL locked."),
         [&] { addValve({"FV-" + std::to_string(101 + valves->rowCount()), firstRoute, 0, 0.6, "FC"}); });
    page(links, tr("Signals"), tr("The control loops: a signal line from tag to tag, electric (dashed), pneumatic or data link."),
         [&] { addLink({"", "", "electric"}); });
    page(notes, tr("Notes"), tr("Text on a sheet, from its lower left corner in mm; \" | \" starts a new line."),
         [&] { addNote({1, 260.0, 200.0, ""}); });
    page(moves, tr("Line Positions"), tr("A line drawn further right or up on its sheet than the program lays it."),
         [&] { addMove({firstRoute, 0.0, 0.0}); });
    page(styles, tr("Equipment"),
         tr("How each piece is drawn on the whole plant's sheet: its heads, insulation, a spray ball, a manhole, a jacket, the agitators' "
            "motors, a status light, load cells under its legs. A piece not listed is drawn by its kind (a mixing vessel with a jacket and an agitator)."),
         [&] {
             if (pieces.isEmpty()) return;
             const std::string name = pieces.value(std::min<int>(styles->rowCount(), pieces.size() - 1)).toStdString();
             std::string kind;
             for (const auto& e : equipment) {
                 if (e.name == name) kind = e.kind;
             }
             addStyle(piping::pidStyleOf({}, name, kind));
         });
    // The title block on every sheet.
    auto* titlePage = new QWidget(tabs);
    auto* titleForm = new QFormLayout(titlePage);
    std::map<std::string, QLineEdit*> titleFields;
    for (const auto& [key, label] : std::vector<std::pair<std::string, QString>>{{"company", tr("Company:")},       {"drawnBy", tr("Drawn by:")},
                                                                               {"checkedBy", tr("Checked by:")},   {"approvedBy", tr("Approved by:")},
                                                                               {"date", tr("Date:")},              {"revision", tr("Revision:")}}) {
        auto* edit = new QLineEdit(titlePage);
        const auto found = edits.titleBlock.find(key);
        if (found != edits.titleBlock.end()) edit->setText(QString::fromStdString(found->second));
        titleForm->addRow(label, edit);
        titleFields[key] = edit;
    }
    tabs->addTab(titlePage, tr("Title Block"));
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, &dialog);
    QPushButton* make = buttons->addButton(tr("Make P&&ID"), QDialogButtonBox::AcceptRole);
    make->setDefault(true);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.resize(900, 520);
    if (dialog.exec() != QDialog::Accepted) return;
    const auto cell = [](QTableWidget* t, int row, int column) {
        if (auto* box = qobject_cast<QComboBox*>(t->cellWidget(row, column))) return box->currentData().toString();
        const QTableWidgetItem* item = t->item(row, column);
        return item ? item->text().trimmed() : QString();
    };
    const auto number = [&](QTableWidget* t, int row, int column) { return cell(t, row, column).replace(QLatin1Char(','), QLatin1Char('.')).toDouble(); };
    piping::PidEdits made;
    for (int r = 0; r < instruments->rowCount(); ++r) {
        if (cell(instruments, r, 0).isEmpty()) continue;
        made.instruments.push_back({cell(instruments, r, 0).toStdString(), cell(instruments, r, 1).toStdString(),
                                    std::max(0, static_cast<int>(number(instruments, r, 2)) - 1), std::clamp(number(instruments, r, 3) / 100.0, 0.0, 1.0),
                                    cell(instruments, r, 4).toStdString(), cell(instruments, r, 5) == QStringLiteral("1"),
                                    cell(instruments, r, 6).toStdString()});
    }
    for (int r = 0; r < valves->rowCount(); ++r) {
        if (cell(valves, r, 0).isEmpty()) continue;
        made.valves.push_back({cell(valves, r, 0).toStdString(), cell(valves, r, 1).toStdString(), std::max(0, static_cast<int>(number(valves, r, 2)) - 1),
                               std::clamp(number(valves, r, 3) / 100.0, 0.0, 1.0), cell(valves, r, 4).toStdString(), cell(valves, r, 5) == QStringLiteral("1")});
    }
    for (int r = 0; r < links->rowCount(); ++r) {
        if (cell(links, r, 0).isEmpty() || cell(links, r, 1).isEmpty()) continue;
        made.links.push_back({cell(links, r, 0).toStdString(), cell(links, r, 1).toStdString(), cell(links, r, 2).toStdString()});
    }
    for (int r = 0; r < notes->rowCount(); ++r) {
        if (cell(notes, r, 3).isEmpty()) continue;
        made.notes.push_back({std::max(1, static_cast<int>(number(notes, r, 0))), number(notes, r, 1), number(notes, r, 2),
                              cell(notes, r, 3).replace(QStringLiteral(" | "), QStringLiteral("\n")).toStdString()});
    }
    for (int r = 0; r < moves->rowCount(); ++r) made.moves.push_back({cell(moves, r, 0).toStdString(), number(moves, r, 1), number(moves, r, 2)});
    for (int r = 0; r < styles->rowCount(); ++r) {
        if (cell(styles, r, 0).isEmpty()) continue;
        piping::PidEquipmentStyle e;
        e.name = cell(styles, r, 0).toStdString();
        e.top = cell(styles, r, 1).toStdString();
        e.bottom = cell(styles, r, 2).toStdString();
        e.insulated = cell(styles, r, 3) == QStringLiteral("1");
        e.sprayball = cell(styles, r, 4) == QStringLiteral("1");
        e.manhole = cell(styles, r, 5) == QStringLiteral("1");
        e.jacket = cell(styles, r, 6) == QStringLiteral("1");
        e.agitators = cell(styles, r, 7).toInt();
        e.light = cell(styles, r, 8) == QStringLiteral("1");
        e.loadCells = cell(styles, r, 9) == QStringLiteral("1");
        made.styles.push_back(e);
    }
    for (const auto& [key, edit] : titleFields) {
        if (!edit->text().trimmed().isEmpty()) made.titleBlock[key] = edit->text().trimmed().toStdString();
    }
    if (piping::pidEditsText(made) != piping::pidEditsText(edits)) {
        auto properties = m_document.properties();
        if (made.empty()) properties.erase(piping::kPidProperty);
        else properties[piping::kPidProperty] = piping::pidEditsText(made);
        execute(std::make_unique<ctrl3d::core::SetPropertiesCommand>(std::move(properties)));
    }
    edits = made;
    const QString chosen = drawn->currentData().toString();
    QSettings().setValue(QStringLiteral("pid/layout"), chosen);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const std::string title = tr("P&ID %1").arg(base).toStdString();
    const ctrl3d::core::Document pid = chosen == QStringLiteral("plant") ? piping::plantPid(routes, title, equipment, edits)
                                                                         : piping::routesPid(routes, title, equipment, edits);
    QApplication::restoreOverrideCursor();
    std::string error;
    if (!ctrl3d::io::save(pid, target.toStdString(), error)) {
        QMessageBox::warning(this, tr("P&ID"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    openFile(target);
}

// The plant's layout: a plan and an elevation as a drawing saved beside the assembly, opened.
void MainWindow::layoutDrawing() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Layout Drawing"), tr("The layout is drawn of an assembly."));
        return;
    }
    bool ok = false;
    const double grid = QInputDialog::getDouble(this, tr("Layout Drawing"), tr("Grid (mm):"), 6000.0, 500.0, 50000.0, 0, &ok);
    if (!ok) return;
    const QString base = m_filePath.isEmpty() ? QString::fromStdString(m_document.name()) : QFileInfo(m_filePath).completeBaseName();
    const QString target = QFileDialog::getSaveFileName(this, tr("Layout Drawing"),
                                                        (m_filePath.isEmpty() ? QDir::homePath() : QFileInfo(m_filePath).dir().path()) + QLatin1Char('/') + base +
                                                            QStringLiteral(" layout.ctrl3ddrw"),
                                                        tr("Drawings (*.ctrl3ddrw)"));
    if (target.isEmpty()) return;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto built = m_assemblyBuilder->build(m_document);
    const ctrl3d::core::Document drawing = ctrl3d::core::piping::layoutDrawing(ctrl3d::io::routesOf(m_document), ctrl3d::geom::layoutItems(m_document, built),
                                                                               tr("%1 - layout").arg(base).toStdString(), grid);
    QApplication::restoreOverrideCursor();
    std::string error;
    if (!ctrl3d::io::save(drawing, target.toStdString(), error)) {
        QMessageBox::warning(this, tr("Layout Drawing"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    openFile(target);
}

// The hydraulic circuit diagram of each power unit placed in the assembly, its consumers named for
// where the tube routes out of its ports end.
void MainWindow::hydraulicSchematic() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Hydraulic Schematic"), tr("The hydraulic schematic is drawn of an assembly."));
        return;
    }
    const auto units = ctrl3d::io::hydraulicUnitsOf(m_document);
    if (units.empty()) {
        QMessageBox::information(this, tr("Hydraulic Schematic"),
                                 tr("The assembly has no hydraulic power unit. Insert one from the Toolbox (Piping, Hydraulic power unit) "
                                    "and lay tube routes (system 24° cone) from its A and B ports to the consumers."));
        return;
    }
    const QString base = m_filePath.isEmpty() ? QString::fromStdString(m_document.name()) : QFileInfo(m_filePath).completeBaseName();
    const QString target = QFileDialog::getSaveFileName(this, tr("Hydraulic Schematic"),
                                                        (m_filePath.isEmpty() ? QDir::homePath() : QFileInfo(m_filePath).dir().path()) + QLatin1Char('/') + base +
                                                            QStringLiteral(" hydraulics.ctrl3ddrw"),
                                                        tr("Drawings (*.ctrl3ddrw)"));
    if (target.isEmpty()) return;
    ctrl3d::core::Drawing all;
    all.sheets.clear();
    const std::string title = tr("%1 - hydraulics").arg(base).toStdString();
    for (std::size_t u = 0; u < units.size(); ++u) {
        const auto one = ctrl3d::core::piping::hydraulicSchematic(units[u].unit, units[u].consumers,
                                                                  units.size() > 1 ? title + " - " + units[u].component : title);
        for (auto sheet : one.drawing().sheets) {
            sheet.titleBlock.fields["number"] = "HYD-" + std::to_string(u + 1);
            for (auto& a : sheet.annotations) a.id = all.nextAnnotationId++;
            all.sheets.push_back(sheet);
        }
    }
    ctrl3d::core::Document drawing(ctrl3d::core::DocumentType::Drawing, title);
    drawing.setDrawing(std::move(all));
    std::string error;
    if (!ctrl3d::io::save(drawing, target.toStdString(), error)) {
        QMessageBox::warning(this, tr("Hydraulic Schematic"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    openFile(target);
}

// Several lines found and laid at once, nozzle to nozzle: each in its class (the one of a route
// already laid, or the default), the biggest first, each then in the way of the ones after it.
void MainWindow::routeLines() {
    namespace piping = ctrl3d::core::piping;
    const std::vector<ctrl3d::io::AssemblyNozzle> nozzles = ctrl3d::io::assemblyNozzles(m_document);
    if (nozzles.size() < 2) {
        QMessageBox::information(this, tr("Route Lines"), tr("The assembly has no equipment with nozzles to route between. Insert pumps, "
                                                             "vessels or other equipment from the Toolbox (Piping, Equipment) first."));
        return;
    }
    const std::vector<piping::PipeRoute> existing = ctrl3d::io::routesOf(m_document);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Route Lines"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* intro = new QLabel(tr("Each line from a nozzle to a nozzle, in the class of a route already laid. They are found together: "
                                "the biggest first, side by side on the pipe racks, around the equipment and the other lines."),
                             &dialog);
    intro->setWordWrap(true);
    layout->addWidget(intro);
    auto* table = new QTableWidget(0, 4, &dialog);
    table->setHorizontalHeaderLabels({tr("Line"), tr("From nozzle"), tr("To nozzle"), tr("Class like")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->verticalHeader()->hide();
    layout->addWidget(table);
    QStringList refs;
    for (const auto& n : nozzles) refs << QString::fromStdString(n.ref() + " (" + n.size + ")");
    QStringList classes = {tr("Default class")};
    for (const auto& r : existing) classes << QString::fromStdString(r.name);
    const auto addRow = [&] {
        const int row = table->rowCount();
        table->insertRow(row);
        int number = 1;
        for (bool taken = true; taken; ++number) {
            taken = false;
            const std::string candidate = "L-" + std::to_string(100 + number);
            for (const auto& r : existing) taken = taken || r.name == candidate;
            for (int i = 0; i < row; ++i) taken = taken || (table->item(i, 0) && table->item(i, 0)->text().toStdString() == candidate);
            if (!taken) table->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(candidate)));
        }
        // From the next nozzle in turn to the first one on another piece of equipment.
        const int n = static_cast<int>(refs.size());
        const int from = row % n;
        int to = (from + 1) % n;
        for (int k = 1; k < n; ++k) {
            const int candidate = (from + k) % n;
            if (nozzles[static_cast<std::size_t>(candidate)].component != nozzles[static_cast<std::size_t>(from)].component) {
                to = candidate;
                break;
            }
        }
        for (const int column : {1, 2}) {
            auto* box = new QComboBox(table);
            box->addItems(refs);
            box->setCurrentIndex(column == 1 ? from : to);
            table->setCellWidget(row, column, box);
        }
        auto* like = new QComboBox(table);
        like->addItems(classes);
        table->setCellWidget(row, 3, like);
    };
    addRow();
    auto* rowButtons = new QHBoxLayout;
    auto* add = new QPushButton(tr("Add"), &dialog);
    auto* remove = new QPushButton(tr("Remove"), &dialog);
    rowButtons->addWidget(add);
    rowButtons->addWidget(remove);
    rowButtons->addStretch();
    layout->addLayout(rowButtons);
    connect(add, &QPushButton::clicked, &dialog, addRow);
    connect(remove, &QPushButton::clicked, &dialog, [table] {
        if (table->currentRow() >= 0) table->removeRow(table->currentRow());
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Find and Lay"));
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.resize(820, 380);
    if (dialog.exec() != QDialog::Accepted || table->rowCount() == 0) return;

    // The requests.
    std::vector<piping::AutoRouteRequest> requests;
    std::vector<piping::PipeRoute> routes;
    std::vector<std::string> names;
    for (int row = 0; row < table->rowCount(); ++row) {
        const auto* from = qobject_cast<QComboBox*>(table->cellWidget(row, 1));
        const auto* to = qobject_cast<QComboBox*>(table->cellWidget(row, 2));
        const auto* like = qobject_cast<QComboBox*>(table->cellWidget(row, 3));
        if (from == nullptr || to == nullptr || from->currentIndex() == to->currentIndex()) continue;
        const auto& a = nozzles[static_cast<std::size_t>(from->currentIndex())];
        const auto& b = nozzles[static_cast<std::size_t>(to->currentIndex())];
        piping::PipeRoute route;
        route.name = table->item(row, 0) ? table->item(row, 0)->text().trimmed().toStdString() : "L-" + std::to_string(row + 1);
        if (like != nullptr && like->currentIndex() > 0) route.spec = existing[static_cast<std::size_t>(like->currentIndex() - 1)].spec;
        piping::PipeRun run;
        run.size = a.size;
        run.start = "nozzle";
        run.finish = "nozzle";
        route.runs = {run};
        piping::AutoRouteRequest request;
        request.from = a.point;
        request.fromDirection = a.direction;
        request.to = b.point;
        request.toDirection = b.direction;
        const auto pipe = piping::findPipeSize("en10220", a.size);
        request.outside = pipe ? pipe->outside : 114.3;
        routes.push_back(route);
        requests.push_back(request);
        names.push_back(route.name);
    }
    if (requests.empty()) return;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto obstacles = ctrl3d::geom::routeObstacles(m_document, m_assemblyBuilder->build(m_document), names);
    const auto racks = ctrl3d::io::racksOf(m_document);
    for (std::size_t i = 0; i < requests.size(); ++i) {
        requests[i].obstacles = obstacles;
        const auto supports = routes[i].spec.find("supports");
        const bool shoes = supports != routes[i].spec.end() && supports->second == "shoe";
        for (const auto& rack : racks) {
            for (const auto& c : piping::rackCorridors(rack, requests[i].outside, shoes ? 100.0 : 0.0)) requests[i].corridors.push_back(c);
        }
    }
    const auto ways = piping::autoRouteMany(requests);
    QApplication::restoreOverrideCursor();
    QStringList failed;
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    int laid = 0;
    for (std::size_t i = 0; i < ways.size(); ++i) {
        if (ways[i].points.empty()) {
            failed << QStringLiteral("%1: %2").arg(QString::fromStdString(names[i]), QString::fromStdString(ways[i].problem));
            continue;
        }
        piping::PipeRoute route = routes[i];
        route.runs[0].points = ways[i].points;
        std::string error;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        auto made = ctrl3d::io::makeRoute(m_document, route, folder.toStdString(), error);
        QApplication::restoreOverrideCursor();
        if (!made) {
            failed << QStringLiteral("%1: %2").arg(QString::fromStdString(names[i]), QString::fromStdString(error));
            continue;
        }
        for (auto& component : made->components) {
            if (component.id == 0) component.fixed = true;
        }
        m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                      "Pipe route " + route.name));
        ++laid;
    }
    refreshAll(true);
    statusBar()->showMessage(tr("%n line(s) laid.", nullptr, laid), 5000);
    if (!failed.isEmpty()) QMessageBox::warning(this, tr("Route Lines"), tr("Not laid:\n%1").arg(failed.join(QLatin1Char('\n'))));
}
