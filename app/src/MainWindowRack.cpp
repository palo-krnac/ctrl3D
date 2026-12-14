// The Pipe Rack dialog: a rack's frames, levels and members, where it stands, or under the routes.
#include "MainWindow.h"

#include <algorithm>
#include <functional>

#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace piping = ctrl3d::core::piping;

void MainWindow::pipeRack() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Pipe Rack"), tr("Pipe racks are laid in an assembly."));
        return;
    }
    const std::vector<piping::PipeRack> kept = ctrl3d::io::racksOf(m_document);
    const std::vector<piping::PipeRoute> routes = ctrl3d::io::routesOf(m_document);

    QDialog dialog(this);
    dialog.setWindowTitle(tr("Pipe Rack"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* columns = new QHBoxLayout;
    layout->addLayout(columns);
    auto* left = new QVBoxLayout;
    auto* right = new QVBoxLayout;
    columns->addLayout(left, 1);
    columns->addLayout(right, 1);

    auto* top = new QFormLayout;
    left->addLayout(top);
    auto* nameBox = new QComboBox(&dialog);
    nameBox->setEditable(true);
    for (const auto& rack : kept) nameBox->addItem(QString::fromStdString(rack.name));
    if (kept.empty()) {
        nameBox->addItem(QStringLiteral("Rack1"));
    }
    top->addRow(tr("Rack:"), nameBox);
    auto* specForm = new QFormLayout;
    left->addLayout(specForm);

    // Where it stands: the feet of its first and last frame.
    auto* where = new QFormLayout;
    left->addLayout(where);
    std::array<QDoubleSpinBox*, 6> ends{};
    for (int i = 0; i < 6; ++i) {
        ends[static_cast<std::size_t>(i)] = new QDoubleSpinBox(&dialog);
        ends[static_cast<std::size_t>(i)]->setRange(-1e6, 1e6);
        ends[static_cast<std::size_t>(i)]->setDecimals(1);
        ends[static_cast<std::size_t>(i)]->setSuffix(QStringLiteral(" mm"));
    }
    for (int e = 0; e < 2; ++e) {
        auto* row = new QHBoxLayout;
        for (int k = 0; k < 3; ++k) {
            row->addWidget(new QLabel(QString(QChar(u"XYZ"[k])), &dialog));
            row->addWidget(ends[static_cast<std::size_t>(3 * e + k)]);
        }
        where->addRow(e == 0 ? tr("Start:") : tr("End:"), row);
    }
    auto* groundBox = new QDoubleSpinBox(&dialog);
    groundBox->setRange(-1e6, 1e6);
    groundBox->setSuffix(QStringLiteral(" mm"));
    groundBox->setToolTip(tr("The level the columns stand on, when the rack is put under the routes."));
    where->addRow(tr("Ground:"), groundBox);
    auto* shoeBox = new QDoubleSpinBox(&dialog);
    shoeBox->setRange(0, 2000);
    shoeBox->setValue(100);
    shoeBox->setSuffix(QStringLiteral(" mm"));
    shoeBox->setToolTip(tr("How far under the lowest pipe the rack's top is: the height of its shoes."));
    where->addRow(tr("Shoe height:"), shoeBox);
    auto* underButton = new QPushButton(tr("Under the Routes"), &dialog);
    underButton->setToolTip(tr("Put the rack under the routes' level straights: as long and wide as they lie, its top a "
                               "shoe's height under the lowest pipe, its feet on the ground."));
    underButton->setEnabled(!routes.empty());
    left->addWidget(underButton);
    left->addStretch();

    auto* summary = new QLabel(&dialog);
    summary->setWordWrap(true);
    right->addWidget(summary);
    auto* bill = new QTableWidget(0, 2, &dialog);
    bill->setHorizontalHeaderLabels({tr("Part"), tr("Quantity")});
    bill->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    bill->verticalHeader()->hide();
    bill->setEditTriggers(QAbstractItemView::NoEditTriggers);
    right->addWidget(bill, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    auto* remove = buttons->addButton(tr("Remove Rack"), QDialogButtonBox::DestructiveRole);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    piping::PipingChoice spec;
    const auto current = [&] {
        piping::PipeRack rack;
        rack.name = nameBox->currentText().trimmed().toStdString();
        rack.spec = spec;
        rack.start = {ends[0]->value(), ends[1]->value(), ends[2]->value()};
        rack.end = {ends[3]->value(), ends[4]->value(), ends[5]->value()};
        return rack;
    };
    const auto update = [&] {
        const piping::RoutePlan plan = piping::planRack(current());
        const auto lines = piping::routeBill(plan);
        bill->setRowCount(static_cast<int>(lines.size()));
        for (std::size_t i = 0; i < lines.size(); ++i) {
            bill->setItem(static_cast<int>(i), 0, new QTableWidgetItem(QString::fromStdString(lines[i].name)));
            bill->setItem(static_cast<int>(i), 1, new QTableWidgetItem(QString::number(lines[i].count)));
        }
        summary->setText(plan.problems.empty() ? tr("Members: %1.").arg(plan.pieces.size())
                                               : tr("Cannot be made: %1").arg(QString::fromStdString(plan.problems.front())));
    };
    std::function<void()> rebuild;
    rebuild = [&] {
        while (specForm->rowCount() > 0) specForm->removeRow(0);
        const auto fields = piping::rackFields(spec);
        spec.clear();
        for (const piping::PipingField& field : fields) spec[field.id] = field.value;
        for (const piping::PipingField& field : fields) {
            const std::string id = field.id;
            if (field.number) {
                auto* box = new QDoubleSpinBox(&dialog);
                box->setRange(field.low, field.high);
                box->setDecimals(0);
                box->setSingleStep(100);
                box->setSuffix(QStringLiteral(" ") + QString::fromStdString(field.unit));
                box->setValue(QString::fromStdString(field.value).toDouble());
                specForm->addRow(pipingText(field.label) + QLatin1Char(':'), box);
                connect(box, &QDoubleSpinBox::valueChanged, &dialog, [&, id](double v) {
                    spec[id] = QString::number(v, 'f', 0).toStdString();
                    update();
                });
                continue;
            }
            auto* box = new QComboBox(&dialog);
            for (const std::string& option : field.options) {
                box->addItem(pipingText(piping::pipingOptionName(id == "column" || id == "beam" ? "rackSize" : "rack" + id, option)),
                             QString::fromStdString(option));
            }
            box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(field.value))));
            specForm->addRow(pipingText(field.label) + QLatin1Char(':'), box);
            connect(box, &QComboBox::currentIndexChanged, &dialog, [&, box, id](int) {
                spec[id] = box->currentData().toString().toStdString();
                QTimer::singleShot(0, &dialog, [&] { rebuild(); });
            });
        }
        update();
    };
    const auto load = [&](const QString& name) {
        const auto found = std::find_if(kept.begin(), kept.end(), [&](const auto& r) { return QString::fromStdString(r.name) == name; });
        const piping::PipeRack rack = found != kept.end() ? *found : piping::PipeRack{};
        spec = rack.spec;
        for (int k = 0; k < 3; ++k) {
            ends[static_cast<std::size_t>(k)]->setValue(rack.start[static_cast<std::size_t>(k)]);
            ends[static_cast<std::size_t>(3 + k)]->setValue(rack.end[static_cast<std::size_t>(k)]);
        }
        remove->setEnabled(found != kept.end());
        rebuild();
    };
    for (QDoubleSpinBox* box : ends) connect(box, &QDoubleSpinBox::valueChanged, &dialog, [&](double) { update(); });
    connect(nameBox, &QComboBox::currentTextChanged, &dialog, [&](const QString& name) { load(name); });
    connect(underButton, &QPushButton::clicked, &dialog, [&] {
        piping::PipingChoice under = spec;
        under["shoe"] = QString::number(shoeBox->value()).toStdString();
        std::string why;
        const auto rack = piping::rackUnder(routes, under, groundBox->value(), &why);
        if (!rack) {
            QMessageBox::warning(&dialog, tr("Pipe Rack"), tr("No rack fits under the routes: %1").arg(QString::fromStdString(why)));
            return;
        }
        spec = rack->spec;
        for (int k = 0; k < 3; ++k) {
            ends[static_cast<std::size_t>(k)]->setValue(rack->start[static_cast<std::size_t>(k)]);
            ends[static_cast<std::size_t>(3 + k)]->setValue(rack->end[static_cast<std::size_t>(k)]);
        }
        rebuild();
    });
    bool removing = false;
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        removing = true;
        dialog.accept();
    });

    load(nameBox->currentText());
    dialog.resize(980, 640);
    if (dialog.exec() != QDialog::Accepted) return;
    const piping::PipeRack rack = current();
    if (removing) {
        std::string error;
        auto made = ctrl3d::io::removeRack(m_document, rack.name, error);
        if (!made) {
            QMessageBox::warning(this, tr("Pipe Rack"), tr("The rack cannot be laid:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                      "Remove rack " + rack.name));
        refreshAll();
        return;
    }
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto made = ctrl3d::io::makeRack(m_document, rack, folder.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!made) {
        QMessageBox::warning(this, tr("Pipe Rack"), tr("The rack cannot be laid:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    for (auto& component : made->components) {
        if (component.id == 0) component.fixed = true;
    }
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                  "Pipe rack " + rack.name));
    refreshAll(true);
    QString message = tr("Rack %1 - members: %2.").arg(QString::fromStdString(rack.name)).arg(made->plan.pieces.size());
    if (!made->relaid.empty()) {
        QStringList names;
        for (const std::string& n : made->relaid) names << QString::fromStdString(n);
        message += QLatin1Char(' ') + tr("Laid again on its beams: %1.").arg(names.join(QStringLiteral(", ")));
    }
    statusBar()->showMessage(message, 10000);
}
