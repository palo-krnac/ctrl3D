// The Pipe Flow dialog: velocity and pressure drop of water, air or steam in a pipe (Darcy-Weisbach,
// Colebrook), the sizes a flow fits, and the pressure drop along each run of a pipe route.
#include "MainWindow.h"

#include <algorithm>
#include <cmath>

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QTableWidget>
#include <QVBoxLayout>

#include "ctrl3d/core/Piping.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace piping = ctrl3d::core::piping;

namespace {

QDoubleSpinBox* numberBox(QWidget* parent, double low, double high, double value, int decimals, const QString& suffix) {
    auto* box = new QDoubleSpinBox(parent);
    box->setRange(low, high);
    box->setDecimals(decimals);
    box->setValue(value);
    box->setSuffix(suffix);
    box->setKeyboardTracking(false);
    return box;
}

QString bar(double pa) { return QString::number(pa / 1e5, 'f', pa < 1e4 ? 4 : 3) + QStringLiteral(" bar"); }

}  // namespace

void MainWindow::pipeFlow() {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Pipe Flow"));
    auto* outer = new QHBoxLayout(&dialog);
    auto* form = new QFormLayout;
    outer->addLayout(form);

    auto* fluid = new QComboBox(&dialog);
    fluid->addItem(tr("Water"), QStringLiteral("water"));
    fluid->addItem(tr("Air"), QStringLiteral("air"));
    fluid->addItem(tr("Saturated steam"), QStringLiteral("steam"));
    form->addRow(tr("Fluid:"), fluid);
    auto* temperature = numberBox(&dialog, -50.0, 600.0, 20.0, 1, QStringLiteral(" °C"));
    form->addRow(tr("Temperature:"), temperature);
    auto* pressure = numberBox(&dialog, 0.01, 400.0, 1.0, 2, tr(" bar abs"));
    form->addRow(tr("Pressure:"), pressure);
    auto* flow = numberBox(&dialog, 0.0, 1e7, 36.0, 3, QString());
    auto* flowUnit = new QComboBox(&dialog);
    flowUnit->addItem(QStringLiteral("m³/h"));
    flowUnit->addItem(QStringLiteral("kg/h"));
    auto* flowRow = new QHBoxLayout;
    flowRow->addWidget(flow, 1);
    flowRow->addWidget(flowUnit);
    form->addRow(tr("Flow:"), flowRow);

    // Through a pipe of a size, or along a route of the assembly.
    auto* route = new QComboBox(&dialog);
    route->addItem(tr("One pipe"), QString());
    const std::vector<piping::PipeRoute> routes = isAssembly() ? ctrl3d::io::routesOf(m_document) : std::vector<piping::PipeRoute>{};
    for (const piping::PipeRoute& r : routes) route->addItem(tr("Route %1").arg(QString::fromStdString(r.name)), QString::fromStdString(r.name));
    form->addRow(tr("Through:"), route);
    auto* standard = new QComboBox(&dialog);
    for (const piping::PipeStandard& s : piping::pipeStandards()) standard->addItem(pipingText(s.name), QString::fromLatin1(s.id));
    form->addRow(tr("Pipe:"), standard);
    auto* size = new QComboBox(&dialog);
    form->addRow(tr("Size:"), size);
    auto* length = numberBox(&dialog, 0.0, 1e6, 100.0, 1, QStringLiteral(" m"));
    form->addRow(tr("Length:"), length);
    auto* k = numberBox(&dialog, 0.0, 1e4, 0.0, 2, QString());
    k->setToolTip(tr("The loss coefficients of the fittings and valves, summed: elbow 90° 0.2, tee run 0.2, branch 1.0, "
                     "gate valve 0.15, ball valve 0.05, butterfly 0.6, globe valve 6, check valve 2, strainer 2.5"));
    form->addRow(tr("Fittings K:"), k);
    auto* roughness = numberBox(&dialog, 0.0, 5.0, 0.045, 4, QStringLiteral(" mm"));
    form->addRow(tr("Roughness:"), roughness);

    auto* right = new QVBoxLayout;
    outer->addLayout(right, 1);
    auto* result = new QLabel(&dialog);
    result->setTextFormat(Qt::RichText);
    result->setWordWrap(true);
    result->setMinimumWidth(380);
    right->addWidget(result);
    auto* table = new QTableWidget(0, 4, &dialog);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->verticalHeader()->hide();
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    right->addWidget(table, 1);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    right->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    const auto fillSizes = [&] {
        const QString keep = size->currentData().toString();
        const QSignalBlocker block(size);
        size->clear();
        const std::string id = standard->currentData().toString().toStdString();
        for (const piping::PipeSize& s : piping::pipeSizes(id)) size->addItem(QString::fromStdString(s.name), QString::fromStdString(s.name));
        const int at = size->findData(keep.isEmpty() ? QStringLiteral("DN100") : keep);
        size->setCurrentIndex(std::max(0, at));
        roughness->setValue(piping::pipeRoughness(id));
    };
    const auto input = [&] {
        piping::FlowInput in;
        in.fluid = fluid->currentData().toString().toStdString();
        in.temperature = temperature->value();
        in.pressure = pressure->value();
        (flowUnit->currentIndex() == 0 ? in.volumeFlow : in.massFlow) = flow->value();
        in.length = length->value();
        in.k = k->value();
        in.roughness = roughness->value();
        return in;
    };
    const auto describe = [&](const piping::FlowResult& r, const QString& head) {
        QString text = head;
        text += tr("Density %1 kg/m³, viscosity %2 mPa s").arg(r.state.density, 0, 'f', r.state.density < 10.0 ? 3 : 1).arg(r.state.viscosity * 1e3, 0, 'f', 4);
        if (r.state.fluid == "steam") text += tr(", %1 °C").arg(r.state.temperature, 0, 'f', 1);
        text += QStringLiteral("<br>");
        text += tr("Velocity <b>%1 m/s</b> (usual up to %2), Reynolds %3, friction factor %4")
                    .arg(r.velocity, 0, 'f', 2)
                    .arg(r.velocityLimit, 0, 'f', 0)
                    .arg(r.reynolds, 0, 'f', 0)
                    .arg(r.friction, 0, 'f', 4);
        text += QStringLiteral("<br>");
        text += tr("Pressure drop: pipe %1, fittings %2, <b>total %3</b>; per 100 m %4")
                    .arg(bar(r.pressureDropPipe), bar(r.pressureDropFittings), bar(r.pressureDrop), bar(r.perHundred));
        for (const std::string& note : r.notes) {
            text += QStringLiteral("<br><span style='color:#c0392b'>") + pipingText(note).toHtmlEscaped() + QStringLiteral("</span>");
        }
        return text;
    };
    const auto update = [&] {
        const piping::FlowInput in = input();
        const bool onRoute = !route->currentData().toString().isEmpty();
        for (QWidget* w : std::initializer_list<QWidget*>{standard, size, length, k, roughness}) w->setEnabled(!onRoute);
        table->clearContents();
        if (onRoute) {
            const auto found = std::find_if(routes.begin(), routes.end(), [&](const piping::PipeRoute& r) {
                return QString::fromStdString(r.name) == route->currentData().toString();
            });
            if (found == routes.end()) return;
            const auto runs = piping::routeFlow(*found, in);
            table->setColumnCount(5);
            table->setHorizontalHeaderLabels({tr("Run"), tr("Length (m)"), QStringLiteral("K"), tr("Velocity (m/s)"), tr("Pressure drop (bar)")});
            table->setRowCount(static_cast<int>(runs.size()));
            for (std::size_t i = 0; i < runs.size(); ++i) {
                const auto& run = runs[i];
                const QStringList cells = {i == 0 ? tr("Main Run") : tr("Branch %1").arg(i), QString::number(run.length, 'f', 2),
                                           QString::number(run.k, 'f', 2), QString::number(run.result.velocity, 'f', 2),
                                           QString::number(run.result.pressureDrop / 1e5, 'f', 4)};
                for (int c = 0; c < cells.size(); ++c) table->setItem(static_cast<int>(i), c, new QTableWidgetItem(cells[c]));
            }
            result->setText(runs.empty() ? QString() : describe(runs.front().result, tr("<b>Main run</b>, its pipe, bends and valves:<br>")));
            return;
        }
        piping::FlowInput one = in;
        const std::string id = standard->currentData().toString().toStdString();
        if (const auto s = piping::findPipeSize(id, size->currentData().toString().toStdString())) {
            const auto walls = piping::pipeWalls(id, s->name);
            one.inside = s->outside - 2.0 * (walls.empty() ? 0.0 : walls.front().thickness);
        }
        result->setText(describe(piping::pipeFlow(one), tr("Bore %1 mm:<br>").arg(one.inside, 0, 'f', 1)));
        const auto sizes = piping::flowBySize(in, id);
        table->setColumnCount(4);
        table->setHorizontalHeaderLabels({tr("Size"), tr("Bore (mm)"), tr("Velocity (m/s)"), tr("Loss per 100 m (bar)")});
        table->setRowCount(static_cast<int>(sizes.size()));
        int chosenRow = -1;
        for (std::size_t i = 0; i < sizes.size(); ++i) {
            const auto& f = sizes[i];
            const QStringList cells = {QString::fromStdString(f.size), QString::number(f.inside, 'f', 1), QString::number(f.velocity, 'f', 2),
                                       QString::number(f.perHundred / 1e5, 'f', 4)};
            for (int c = 0; c < cells.size(); ++c) {
                auto* item = new QTableWidgetItem(cells[c]);
                if (!f.withinLimit) item->setForeground(palette().color(QPalette::Disabled, QPalette::Text));
                if (f.chosen) {
                    QFont bold = item->font();
                    bold.setBold(true);
                    item->setFont(bold);
                }
                table->setItem(static_cast<int>(i), c, item);
            }
            if (f.chosen) chosenRow = static_cast<int>(i);
        }
        if (chosenRow >= 0) table->scrollToItem(table->item(chosenRow, 0), QAbstractItemView::PositionAtCenter);
    };
    fillSizes();
    connect(standard, &QComboBox::currentIndexChanged, &dialog, [&] {
        fillSizes();
        update();
    });
    connect(fluid, &QComboBox::currentIndexChanged, &dialog, [&] {
        const QString f = fluid->currentData().toString();
        flowUnit->setCurrentIndex(f == QLatin1String("water") ? 0 : 1);
        if (f == QLatin1String("steam")) {
            pressure->setValue(std::max(pressure->value(), 6.0));
            temperature->setValue(0.0);
        }
        update();
    });
    for (QComboBox* box : {size, flowUnit, route}) connect(box, &QComboBox::currentIndexChanged, &dialog, [&] { update(); });
    for (QDoubleSpinBox* box : {temperature, pressure, flow, length, k, roughness}) {
        connect(box, &QDoubleSpinBox::valueChanged, &dialog, [&] { update(); });
    }
    // A row of the sizes picks that size.
    connect(table, &QTableWidget::cellDoubleClicked, &dialog, [&](int row, int) {
        if (!route->currentData().toString().isEmpty() || table->item(row, 0) == nullptr) return;
        size->setCurrentIndex(std::max(0, size->findData(table->item(row, 0)->text())));
    });
    update();
    dialog.resize(1000, 560);
    dialog.exec();
}
