// The joint check of the Weldments tab: a bolted lap or splice and fillet welds by EN 1993-1-8.

#include "MainWindow.h"

#include <algorithm>

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QSpinBox>
#include <QTabWidget>
#include <QVBoxLayout>

#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/Toolbox.h"

namespace core = ctrl3d::core;

namespace {

QDoubleSpinBox* spin(QWidget* parent, double low, double high, double value, const QString& suffix, int decimals = 1) {
    auto* box = new QDoubleSpinBox(parent);
    box->setRange(low, high);
    box->setDecimals(decimals);
    box->setValue(value);
    box->setSuffix(suffix);
    box->setKeyboardTracking(false);
    return box;
}

QComboBox* grades(QWidget* parent) {
    auto* box = new QComboBox(parent);
    for (const core::SteelGrade& each : core::steelGrades()) box->addItem(QString::fromStdString(each.name));
    return box;
}

QString percent(double use) {
    return QStringLiteral("%1 %").arg(use * 100.0, 0, 'f', 0);
}

QString verdictOf(double worst, const std::vector<std::string>& notes) {
    QString text = worst <= 1.0 ? QStringLiteral("<b style=\"color:#1b7a2e\">%1</b>").arg(MainWindow::tr("It carries it."))
                                : QStringLiteral("<b style=\"color:#b00020\">%1</b>").arg(MainWindow::tr("It does not carry it."));
    for (const std::string& note : notes) text += QStringLiteral("<br><i>%1</i>").arg(QString::fromStdString(note).toHtmlEscaped());
    return text;
}

}  // namespace

void MainWindow::showJointCheck() {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Joint Check (EN 1993-1-8)"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* tabs = new QTabWidget(&dialog);
    layout->addWidget(tabs);

    // Bolts.
    auto* bolts = new QWidget(tabs);
    auto* boltForm = new QFormLayout(bolts);
    auto* size = new QComboBox(bolts);
    for (const core::BoltSize& each : core::boltSizes()) size->addItem(QString::fromStdString(each.name));
    size->setCurrentText(QStringLiteral("M16"));
    auto* cls = new QComboBox(bolts);
    for (const core::BoltClass& each : core::boltClasses()) cls->addItem(QString::fromStdString(each.name));
    cls->setCurrentText(QStringLiteral("8.8"));
    auto* boltGrade = grades(bolts);
    auto* rows = new QSpinBox(bolts);
    rows->setRange(1, 20);
    rows->setValue(2);
    auto* columns = new QSpinBox(bolts);
    columns->setRange(1, 10);
    columns->setValue(1);
    auto* planes = new QSpinBox(bolts);
    planes->setRange(1, 4);
    auto* thread = new QCheckBox(tr("The thread in the shear plane"), bolts);
    thread->setChecked(true);
    auto* t = spin(bolts, 1.0, 200.0, 10.0, QStringLiteral(" mm"));
    auto* e1 = spin(bolts, 1.0, 1000.0, 30.0, QStringLiteral(" mm"));
    auto* e2 = spin(bolts, 1.0, 1000.0, 30.0, QStringLiteral(" mm"));
    auto* p1 = spin(bolts, 0.0, 1000.0, 50.0, QStringLiteral(" mm"));
    auto* p2 = spin(bolts, 0.0, 1000.0, 0.0, QStringLiteral(" mm"));
    auto* width = spin(bolts, 0.0, 5000.0, 0.0, QStringLiteral(" mm"));
    width->setSpecialValueText(tr("not checked"));
    auto* shear = spin(bolts, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* tension = spin(bolts, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* boltResult = new QLabel(bolts);
    boltResult->setWordWrap(true);
    boltResult->setTextInteractionFlags(Qt::TextSelectableByMouse);
    boltResult->setMinimumWidth(460);
    boltForm->addRow(tr("Bolt:"), size);
    boltForm->addRow(tr("Class:"), cls);
    boltForm->addRow(tr("Plate steel:"), boltGrade);
    boltForm->addRow(tr("Rows along the force / columns across:"), [&] {
        auto* row = new QWidget(bolts);
        auto* lay = new QHBoxLayout(row);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(rows);
        lay->addWidget(columns);
        return row;
    }());
    boltForm->addRow(tr("Shear planes:"), planes);
    boltForm->addRow(QString(), thread);
    boltForm->addRow(tr("Thinner plate t:"), t);
    boltForm->addRow(tr("End distance e1 / pitch p1 (along):"), [&] {
        auto* row = new QWidget(bolts);
        auto* lay = new QHBoxLayout(row);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(e1);
        lay->addWidget(p1);
        return row;
    }());
    boltForm->addRow(tr("Edge distance e2 / gauge p2 (across):"), [&] {
        auto* row = new QWidget(bolts);
        auto* lay = new QHBoxLayout(row);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(e2);
        lay->addWidget(p2);
        return row;
    }());
    boltForm->addRow(tr("Plate width (net section):"), width);
    boltForm->addRow(tr("Shear on the group:"), shear);
    boltForm->addRow(tr("Tension on the group:"), tension);
    boltForm->addRow(boltResult);
    tabs->addTab(bolts, tr("Bolts"));

    // Fillet welds.
    auto* welds = new QWidget(tabs);
    auto* weldForm = new QFormLayout(welds);
    auto* weldGrade = grades(welds);
    auto* throat = spin(welds, 1.0, 50.0, 4.0, QStringLiteral(" mm"));
    auto* length = spin(welds, 1.0, 10000.0, 100.0, QStringLiteral(" mm"));
    auto* count = new QSpinBox(welds);
    count->setRange(1, 20);
    count->setValue(2);
    auto* returned = new QCheckBox(tr("Full size round the ends"), welds);
    auto* direction = new QComboBox(welds);
    direction->addItem(tr("Along the welds"));
    direction->addItem(tr("Across the welds"));
    auto* force = spin(welds, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* weldResult = new QLabel(welds);
    weldResult->setWordWrap(true);
    weldResult->setTextInteractionFlags(Qt::TextSelectableByMouse);
    weldResult->setMinimumWidth(460);
    weldForm->addRow(tr("Weaker steel joined:"), weldGrade);
    weldForm->addRow(tr("Throat a:"), throat);
    weldForm->addRow(tr("Length of each weld:"), length);
    weldForm->addRow(tr("Welds:"), count);
    weldForm->addRow(QString(), returned);
    weldForm->addRow(tr("The force:"), direction);
    weldForm->addRow(tr("Force on the welds:"), force);
    weldForm->addRow(weldResult);
    tabs->addTab(welds, tr("Fillet welds"));

    const auto recheck = [&] {
        core::BoltedJoint joint;
        joint.size = size->currentText().toStdString();
        joint.boltClass = cls->currentText().toStdString();
        joint.grade = boltGrade->currentText().toStdString();
        joint.rows = rows->value();
        joint.columns = columns->value();
        joint.shearPlanes = planes->value();
        joint.threadsInShear = thread->isChecked();
        joint.t = t->value();
        joint.e1 = e1->value();
        joint.e2 = e2->value();
        joint.p1 = p1->value();
        joint.p2 = p2->value();
        joint.width = width->value();
        joint.shear = shear->value();
        joint.tension = tension->value();
        p1->setEnabled(joint.rows > 1);
        p2->setEnabled(joint.columns > 1);
        if (const auto c = core::checkBolts(joint)) {
            QStringList lines;
            lines << tr("Hole d0 %1 mm; per bolt: Fv,Rd %2 kN, Fb,Rd %3 kN (first row) / %4 kN, Ft,Rd %5 kN, Bp,Rd %6 kN")
                         .arg(c->d0, 0, 'f', 0).arg(c->FvRd, 0, 'f', 1).arg(c->FbRdEnd, 0, 'f', 1).arg(c->FbRdInner, 0, 'f', 1)
                         .arg(c->FtRd, 0, 'f', 1).arg(c->BpRd, 0, 'f', 1);
            lines << tr("The group carries %1 kN along the plates").arg(c->groupShear, 0, 'f', 1);
            if (c->NnetRd > 0.0) lines << tr("The plate: Npl,Rd %1 kN, Nu,Rd %2 kN (net)").arg(c->NplRd, 0, 'f', 1).arg(c->NnetRd, 0, 'f', 1);
            lines << tr("Use: shear %1, tension %2, together %3, plate %4")
                         .arg(percent(c->useShear), percent(c->useTension), percent(c->useTogether), percent(c->usePlate));
            boltResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->worst, c->notes));
        }
        core::FilletWeld weld;
        weld.grade = weldGrade->currentText().toStdString();
        weld.a = throat->value();
        weld.length = length->value();
        weld.welds = count->value();
        weld.endsReturned = returned->isChecked();
        weld.across = direction->currentIndex() == 1;
        weld.force = force->value();
        if (const auto c = core::checkWeld(weld)) {
            QStringList lines;
            lines << tr("fvw,d %1 N/mm², effective length %2 mm each").arg(c->fvwd, 0, 'f', 1).arg(c->effectiveLength, 0, 'f', 0);
            lines << tr("The welds carry %1 kN").arg(c->FwRd, 0, 'f', 1);
            if (weld.across) lines << tr("σ⊥ = τ⊥ = %1 N/mm²").arg(c->sigma, 0, 'f', 1);
            lines << tr("Use %1").arg(percent(c->use));
            weldResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        }
        // Each result as tall as its wrapped text.
        for (QLabel* label : {boltResult, weldResult}) {
            label->setMinimumHeight(label->heightForWidth(std::max(label->width(), label->minimumWidth())));
        }
        dialog.adjustSize();
    };
    for (QComboBox* box : {size, cls, boltGrade, weldGrade, direction}) connect(box, &QComboBox::currentIndexChanged, &dialog, recheck);
    for (QSpinBox* box : {rows, columns, planes, count}) connect(box, &QSpinBox::valueChanged, &dialog, recheck);
    for (QDoubleSpinBox* box : {t, e1, e2, p1, p2, width, shear, tension, throat, length, force}) {
        connect(box, &QDoubleSpinBox::valueChanged, &dialog, recheck);
    }
    for (QCheckBox* box : {thread, returned}) connect(box, &QCheckBox::toggled, &dialog, recheck);
    connect(tabs, &QTabWidget::currentChanged, &dialog, recheck);
    recheck();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}
