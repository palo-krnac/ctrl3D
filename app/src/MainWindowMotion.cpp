// The Motion dialog: a drive train's elements (motor, couplings, gearboxes, screw, rack, belt, winder,
// loads), their steady state, and its kinematic schematic.
#include "MainWindow.h"

#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Motion.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace mo = ctrl3d::core::motion;

namespace {

// The types' names as the table shows them.
[[maybe_unused]] const char* const kTypeNames[] = {
    QT_TRANSLATE_NOOP("Motion", "motor"),  QT_TRANSLATE_NOOP("Motion", "coupling"),    QT_TRANSLATE_NOOP("Motion", "gearbox"),
    QT_TRANSLATE_NOOP("Motion", "screw"),  QT_TRANSLATE_NOOP("Motion", "rack"),        QT_TRANSLATE_NOOP("Motion", "belt"),
    QT_TRANSLATE_NOOP("Motion", "winder"), QT_TRANSLATE_NOOP("Motion", "roll"),        QT_TRANSLATE_NOOP("Motion", "rotary load"),
    QT_TRANSLATE_NOOP("Motion", "linear load"), QT_TRANSLATE_NOOP("Motion", "brake")};

const std::vector<std::string>& typeNames() {
    static const std::vector<std::string> names = {"motor", "coupling", "gearbox", "screw", "rack", "belt", "winder", "roll", "rotary load", "linear load", "brake"};
    return names;
}

QString paramsText(const mo::Element& e) {
    QStringList parts;
    for (const auto& p : mo::paramsOf(e.type)) {
        parts << QStringLiteral("%1=%2").arg(QString::fromLatin1(p.id)).arg(e.param(p.id));
    }
    return parts.join(QLatin1Char(' '));
}

}  // namespace

void MainWindow::motionModel() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Motion"), tr("A motion model is kept in an assembly."));
        return;
    }
    const auto kept = ctrl3d::io::motionModelsOf(m_document);
    mo::Model model = kept.empty() ? mo::Model{} : kept.front();
    if (kept.empty()) {
        model.name = "Drive";
        mo::Element motor;
        motor.tag = "-M1";
        model.elements.push_back(motor);
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Motion"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel(tr("Model:"), &dialog));
    auto* name = new QLineEdit(QString::fromStdString(model.name), &dialog);
    top->addWidget(name, 1);
    layout->addLayout(top);
    layout->addWidget(new QLabel(tr("Each element is driven by the one in its From column (a motor by none). A component's name takes the "
                                    "type and parameters of a Toolbox motor, coupling or gearbox."),
                                 &dialog));
    auto* table = new QTableWidget(0, 6, &dialog);
    table->setHorizontalHeaderLabels({tr("Tag"), tr("Type"), tr("Kind"), tr("From"), tr("Parameters"), tr("Component")});
    table->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Stretch);
    layout->addWidget(table, 1);
    const auto addRow = [&](const mo::Element& e) {
        const int row = table->rowCount();
        table->insertRow(row);
        table->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(e.tag)));
        auto* type = new QComboBox(table);
        for (const std::string& t : typeNames()) type->addItem(QCoreApplication::translate("Motion", t.c_str()), QString::fromStdString(t));
        type->setCurrentIndex(std::max(0, type->findData(QString::fromStdString(mo::typeName(e.type)))));
        table->setCellWidget(row, 1, type);
        table->setItem(row, 2, new QTableWidgetItem(QString::fromStdString(e.kind.empty() ? mo::kindsOf(e.type).front() : e.kind)));
        table->setItem(row, 3, new QTableWidgetItem(QString::fromStdString(e.from)));
        table->setItem(row, 4, new QTableWidgetItem(paramsText(e)));
        table->setItem(row, 5, new QTableWidgetItem(QString::fromStdString(e.component)));
        connect(type, &QComboBox::currentIndexChanged, table, [table, type, row] {
            const auto t = mo::typeFromName(type->currentData().toString().toStdString());
            if (!t) return;
            mo::Element fresh;
            fresh.type = *t;
            table->item(row, 2)->setText(QString::fromStdString(mo::kindsOf(*t).front()));
            table->item(row, 4)->setText(paramsText(fresh));
        });
    };
    for (const auto& e : model.elements) addRow(e);
    const auto collect = [&] {
        mo::Model m;
        m.name = name->text().trimmed().toStdString();
        for (int row = 0; row < table->rowCount(); ++row) {
            mo::Element e;
            const auto text = [&](int column) { return table->item(row, column) ? table->item(row, column)->text().trimmed() : QString(); };
            const auto* type = qobject_cast<QComboBox*>(table->cellWidget(row, 1));
            e.type = mo::typeFromName(type->currentData().toString().toStdString()).value_or(mo::ElementType::Motor);
            e.component = text(5).toStdString();
            if (!e.component.empty()) {
                if (auto fromPart = ctrl3d::io::motionElementOf(m_document, e.component); fromPart && fromPart->type == e.type) e = *fromPart;
            }
            e.tag = text(0).toStdString();
            if (e.tag.empty()) e.tag = mo::nextTag(m, e.type);
            e.kind = text(2).toStdString();
            e.from = text(3).toStdString();
            for (const QString& pair : text(4).split(QLatin1Char(' '), Qt::SkipEmptyParts)) {
                const int eq = pair.indexOf(QLatin1Char('='));
                if (eq > 0) e.params[pair.left(eq).toStdString()] = pair.mid(eq + 1).replace(QLatin1Char(','), QLatin1Char('.')).toDouble();
            }
            m.elements.push_back(e);
        }
        return m;
    };
    auto* result = new QPlainTextEdit(&dialog);
    result->setReadOnly(true);
    result->setMaximumHeight(180);
    layout->addWidget(result);
    const auto solveNow = [&] {
        const mo::Model m = collect();
        const mo::Result r = mo::solve(m);
        QStringList lines;
        for (const auto& p : r.problems) lines << QStringLiteral("! ") + QString::fromStdString(p);
        for (const auto& e : r.elements) {
            const auto state = [](const mo::AxisState& s) {
                return s.linear ? tr("%1 m/s, %2 N").arg(s.speed, 0, 'f', 3).arg(s.load, 0, 'f', 1)
                                : tr("%1 min⁻¹, %2 Nm").arg(s.speed, 0, 'f', 1).arg(s.load, 0, 'f', 2);
            };
            lines << tr("%1: in %2, out %3, %4 W, loss %5 W%6")
                         .arg(QString::fromStdString(e.tag), state(e.in), state(e.out))
                         .arg(e.out.power, 0, 'f', 0)
                         .arg(e.loss, 0, 'f', 1)
                         .arg(e.use > 0.0 ? tr(", %1 % of its rating").arg(e.use * 100.0, 0, 'f', 0) : QString());
        }
        for (const auto& w : r.warnings) lines << QStringLiteral("! ") + QString::fromStdString(w);
        result->setPlainText(lines.join(QLatin1Char('\n')));
    };
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    QPushButton* add = buttons->addButton(tr("Add"), QDialogButtonBox::ActionRole);
    QPushButton* remove = buttons->addButton(tr("Remove"), QDialogButtonBox::ActionRole);
    QPushButton* solve = buttons->addButton(tr("Solve"), QDialogButtonBox::ActionRole);
    QPushButton* drawn = buttons->addButton(tr("Schematic..."), QDialogButtonBox::ActionRole);
    layout->addWidget(buttons);
    connect(add, &QPushButton::clicked, &dialog, [&] {
        const mo::Model m = collect();
        mo::Element e;
        e.type = mo::ElementType::Gearbox;
        e.tag = mo::nextTag(m, e.type);
        if (!m.elements.empty()) e.from = m.elements.back().tag;
        addRow(e);
    });
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        if (table->currentRow() >= 0) table->removeRow(table->currentRow());
    });
    connect(solve, &QPushButton::clicked, &dialog, solveNow);
    QString toOpen;
    connect(drawn, &QPushButton::clicked, &dialog, [&] {
        const mo::Model m = collect();
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Motion Schematic"),
                                                          (m_filePath.isEmpty() ? QDir::homePath() : QFileInfo(m_filePath).dir().path()) + QLatin1Char('/') +
                                                              QString::fromStdString(m.name) + QStringLiteral(" motion.ctrl3ddrw"),
                                                          tr("Drawings (*.ctrl3ddrw)"));
        if (path.isEmpty()) return;
        const auto drawing = mo::schematic(m, mo::solve(m), tr("%1 - motion").arg(QString::fromStdString(m.name)).toStdString());
        std::string error;
        if (!ctrl3d::io::save(drawing, path.toStdString(), error)) {
            QMessageBox::warning(&dialog, tr("Motion"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        toOpen = path;
        dialog.accept();
    });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    solveNow();
    dialog.resize(900, 620);
    if (dialog.exec() != QDialog::Accepted) return;
    // Kept in the assembly (undoable), then the schematic opened if one was drawn.
    const mo::Model m = collect();
    auto properties = m_document.properties();
    properties[std::string(mo::kMotionProperty) + m.name] = mo::modelText(m);
    m_history.execute(m_document, std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties,
                                                                                  "Motion " + m.name));
    refreshAll(true);
    const mo::Result r = mo::solve(m);
    statusBar()->showMessage(r.warnings.empty() ? tr("Motion %1 kept.").arg(QString::fromStdString(m.name))
                                                : tr("Motion %1 kept - %2").arg(QString::fromStdString(m.name), QString::fromStdString(r.warnings.front())),
                             10000);
    if (!toOpen.isEmpty()) openFile(toOpen);
}
