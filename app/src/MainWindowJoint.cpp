// The joint check of the Weldments tab by EN 1993-1-8: a bolted lap or splice, fillet welds, a
// bolted end plate of an I or H beam and a fin plate.

#include "MainWindow.h"
#include "Icons.h"

#include <cmath>
#include <algorithm>
#include <optional>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDate>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QAbstractSpinBox>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabBar>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QUrl>
#include <QVBoxLayout>

#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/JointFiles.h"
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

// Two fields side by side in one form row.
QWidget* pair(QWidget* parent, QWidget* first, QWidget* second) {
    auto* row = new QWidget(parent);
    auto* lay = new QHBoxLayout(row);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(first);
    lay->addWidget(second);
    return row;
}

// The I and H beams an end plate or a fin plate fits, and their sizes.
struct BeamPick {
    QComboBox* kind = nullptr;
    QComboBox* size = nullptr;
};
BeamPick beamPick(QWidget* parent) {
    BeamPick pick{new QComboBox(parent), new QComboBox(parent)};
    for (const auto& [kind, name] : std::vector<std::pair<core::ToolboxKind, const char*>>{
             {core::ToolboxKind::IBeam, "IPE"}, {core::ToolboxKind::WideBeamA, "HEA"}, {core::ToolboxKind::WideBeamB, "HEB"},
             {core::ToolboxKind::WideBeamM, "HEM"}, {core::ToolboxKind::IBeamN, "IPN"}}) {
        pick.kind->addItem(QString::fromLatin1(name), static_cast<int>(kind));
    }
    const auto fill = [pick] {
        const QString was = pick.size->currentText();
        pick.size->blockSignals(true);
        pick.size->clear();
        for (const std::string& each : core::toolboxSizes(static_cast<core::ToolboxKind>(pick.kind->currentData().toInt())))
            pick.size->addItem(QString::fromStdString(each));
        pick.size->setCurrentText(was.isEmpty() ? QStringLiteral("300") : was);
        pick.size->blockSignals(false);
    };
    QObject::connect(pick.kind, &QComboBox::currentIndexChanged, pick.size, fill);
    fill();
    pick.size->setCurrentText(QStringLiteral("300"));
    return pick;
}

// Two boxes for an angle: equal or unequal legs, and its size.
BeamPick anglePick(QWidget* parent) {
    BeamPick pick{new QComboBox(parent), new QComboBox(parent)};
    pick.size->setMinimumContentsLength(14);  // the whole size in sight, its wall too
    pick.kind->addItem(MainWindow::tr("L equal"), static_cast<int>(core::ToolboxKind::EqualAngle));
    pick.kind->addItem(MainWindow::tr("L unequal"), static_cast<int>(core::ToolboxKind::UnequalAngle));
    const auto fill = [pick] {
        const auto kind = static_cast<core::ToolboxKind>(pick.kind->currentData().toInt());
        pick.size->blockSignals(true);
        pick.size->clear();
        for (const std::string& each : core::toolboxSizes(kind)) pick.size->addItem(QString::fromStdString(each));
        pick.size->setCurrentText(kind == core::ToolboxKind::EqualAngle ? QStringLiteral("90 x 9") : QStringLiteral("150 x 100 x 10"));
        pick.size->blockSignals(false);
    };
    QObject::connect(pick.kind, &QComboBox::currentIndexChanged, pick.size, fill);
    fill();
    return pick;
}

// Two boxes for a brace: an angle or a tube, and its size.
BeamPick bracePick(QWidget* parent) {
    BeamPick pick{new QComboBox(parent), new QComboBox(parent)};
    pick.size->setMinimumContentsLength(14);  // the whole size in sight, its wall too
    using Kind = core::ToolboxKind;
    for (const auto& [kind, name] : std::vector<std::pair<Kind, QString>>{
             {Kind::EqualAngle, MainWindow::tr("L equal")}, {Kind::UnequalAngle, MainWindow::tr("L unequal")},
             {Kind::SquareTube, MainWindow::tr("Square tube")}, {Kind::RectTube, MainWindow::tr("Rectangular tube")},
             {Kind::HotSquareTube, MainWindow::tr("Square tube, hot finished")}, {Kind::HotRectTube, MainWindow::tr("Rectangular tube, hot finished")},
             {Kind::RoundTube, MainWindow::tr("Round tube")}})
        pick.kind->addItem(name, static_cast<int>(kind));
    const auto fill = [pick] {
        const auto kind = static_cast<Kind>(pick.kind->currentData().toInt());
        const auto sizes = core::toolboxSizes(kind);
        pick.size->blockSignals(true);
        pick.size->clear();
        for (const std::string& each : sizes) pick.size->addItem(QString::fromStdString(each));
        // A usual size to begin with, else one from the middle of the table.
        const QString usual = kind == Kind::EqualAngle     ? QStringLiteral("80 x 8")
                              : kind == Kind::UnequalAngle ? QStringLiteral("100 x 75 x 8")
                              : kind == Kind::RectTube || kind == Kind::HotRectTube ? QStringLiteral("100 x 60 x 5")
                              : kind == Kind::RoundTube ? QStringLiteral("88.9 x 5") : QStringLiteral("80 x 80 x 5");
        const int found = pick.size->findText(usual);
        pick.size->setCurrentIndex(found >= 0 ? found : pick.size->count() / 2);
        pick.size->blockSignals(false);
    };
    QObject::connect(pick.kind, &QComboBox::currentIndexChanged, pick.size, fill);
    fill();
    return pick;
}

QComboBox* boltSizeBox(QWidget* parent, const QString& current) {
    auto* box = new QComboBox(parent);
    for (const core::BoltSize& each : core::boltSizes()) box->addItem(QString::fromStdString(each.name));
    box->setCurrentText(current);
    return box;
}

QComboBox* boltClassBox(QWidget* parent) {
    auto* box = new QComboBox(parent);
    for (const core::BoltClass& each : core::boltClasses()) box->addItem(QString::fromStdString(each.name));
    box->setCurrentText(QStringLiteral("8.8"));
    return box;
}

QLabel* resultLabel(QWidget* parent) {
    auto* label = new QLabel(parent);
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    label->setMinimumWidth(460);
    return label;
}

// Rounded up as in the report: 100 % is never shown for more.
QString percent(double use) {
    return QStringLiteral("%1 %").arg(std::ceil(use * 100.0 - 1e-9), 0, 'f', 0);
}

std::string inWindow(const char* text) { return MainWindow::tr(text).toStdString(); }

QString verdictOf(double worst, const std::vector<std::string>& notes) {
    QString text = worst <= 1.0 ? QStringLiteral("<b style=\"color:#1b7a2e\">%1</b>").arg(MainWindow::tr("It carries it."))
                                : QStringLiteral("<b style=\"color:#b00020\">%1</b>").arg(MainWindow::tr("It does not carry it."));
    for (const std::string& note : notes) text += QStringLiteral("<br><i>%1</i>").arg(QString::fromStdString(core::jointNote(note, inWindow)).toHtmlEscaped());
    return text;
}

QString limitText(const core::EndPlateRow& row) {
    switch (row.limit) {
        case core::EndPlateLimit::Plate:       return MainWindow::tr("end plate, mode %1").arg(row.mode);
        case core::EndPlateLimit::BeamWeb:     return MainWindow::tr("beam web in tension");
        case core::EndPlateLimit::Group:       return MainWindow::tr("rows %1–%2 as a group").arg(row.groupFirst).arg(row.groupLast);
        case core::EndPlateLimit::GroupWeb:    return MainWindow::tr("beam web in tension (group)");
        case core::EndPlateLimit::StiffRow:    return MainWindow::tr("a stiff row above (6.2.7.2(9))");
        case core::EndPlateLimit::Compression: return MainWindow::tr("the compression flange");
        case core::EndPlateLimit::ColumnFlange: return MainWindow::tr("column flange, mode %1").arg(row.mode);
        case core::EndPlateLimit::ColumnWeb:   return MainWindow::tr("column web in tension");
        case core::EndPlateLimit::ColumnGroup: return MainWindow::tr("column flange, rows %1–%2").arg(row.groupFirst).arg(row.groupLast);
        case core::EndPlateLimit::ColumnGroupWeb:
            return MainWindow::tr("column web in tension, rows %1–%2").arg(row.groupFirst).arg(row.groupLast);
        case core::EndPlateLimit::WebPanel:    return MainWindow::tr("the column web panel in shear");
        case core::EndPlateLimit::ColumnCompression: return MainWindow::tr("the column web in compression");
    }
    return {};
}

QString classText(const std::string& name) {
    if (name == "rigid") return MainWindow::tr("rigid");
    if (name == "semi-rigid") return MainWindow::tr("semi-rigid");
    if (name == "nominally pinned") return MainWindow::tr("nominally pinned");
    if (name == "full strength") return MainWindow::tr("full strength");
    if (name == "partial strength") return MainWindow::tr("partial strength");
    return QString::fromStdString(name);
}

QString anchorGoverns(const std::string& what) {
    static const std::vector<std::pair<const char*, const char*>> names = {
        {"anchor steel in tension", QT_TRANSLATE_NOOP("MainWindow", "anchor steel in tension")},
        {"pull-out", QT_TRANSLATE_NOOP("MainWindow", "pull-out")},
        {"concrete cone", QT_TRANSLATE_NOOP("MainWindow", "concrete cone")},
        {"anchor steel in shear", QT_TRANSLATE_NOOP("MainWindow", "anchor steel in shear")},
        {"pry-out", QT_TRANSLATE_NOOP("MainWindow", "pry-out")},
        {"concrete edge", QT_TRANSLATE_NOOP("MainWindow", "concrete edge")},
        {"steel, tension and shear", QT_TRANSLATE_NOOP("MainWindow", "steel, tension and shear")},
        {"concrete, tension and shear", QT_TRANSLATE_NOOP("MainWindow", "concrete, tension and shear")}};
    for (const auto& [key, text] : names)
        if (what == key) return MainWindow::tr(text);
    return what.empty() ? MainWindow::tr("nothing") : QString::fromStdString(what);
}

QString baseState(const std::string& state) {
    if (state == "one side in tension") return MainWindow::tr("One side in tension");
    if (state == "both in compression") return MainWindow::tr("Both flanges in compression");
    if (state == "both in tension") return MainWindow::tr("Both sides' anchors in tension");
    return QString::fromStdString(state);
}

QString finGoverns(const std::string& what) {
    static const std::vector<std::pair<const char*, const char*>> names = {
        {"bolts in shear", QT_TRANSLATE_NOOP("MainWindow", "bolts in shear")},
        {"the flange bolts in shear", QT_TRANSLATE_NOOP("MainWindow", "the flange bolts in shear")},
        {"bearing at the flange bolts", QT_TRANSLATE_NOOP("MainWindow", "bearing at the flange bolts")},
        {"the flange plates", QT_TRANSLATE_NOOP("MainWindow", "the flange plates")},
        {"the flange plates in buckling", QT_TRANSLATE_NOOP("MainWindow", "the flange plates in buckling")},
        {"the column's flange with its holes", QT_TRANSLATE_NOOP("MainWindow", "the column's flange with its holes")},
        {"the web bolts in shear", QT_TRANSLATE_NOOP("MainWindow", "the web bolts in shear")},
        {"bearing at the web bolts", QT_TRANSLATE_NOOP("MainWindow", "bearing at the web bolts")},
        {"the web plates", QT_TRANSLATE_NOOP("MainWindow", "the web plates")},
        {"the web plates in buckling", QT_TRANSLATE_NOOP("MainWindow", "the web plates in buckling")},
        {"the end plates pulled apart", QT_TRANSLATE_NOOP("MainWindow", "the end plates pulled apart")},
        {"the bolts, shear and pull", QT_TRANSLATE_NOOP("MainWindow", "the bolts, shear and pull")},
        {"bearing on the end plates", QT_TRANSLATE_NOOP("MainWindow", "bearing on the end plates")},
        {"the pressed flange through the end plates", QT_TRANSLATE_NOOP("MainWindow", "the pressed flange through the end plates")},
        {"the flange welds", QT_TRANSLATE_NOOP("MainWindow", "the flange welds")},
        {"the column's own buckling", QT_TRANSLATE_NOOP("MainWindow", "the column's own buckling")},
        {"the web welds", QT_TRANSLATE_NOOP("MainWindow", "the web welds")},
        {"bearing on the plate", QT_TRANSLATE_NOOP("MainWindow", "bearing on the plate")},
        {"bearing on the web", QT_TRANSLATE_NOOP("MainWindow", "bearing on the web")},
        {"the plate in shear", QT_TRANSLATE_NOOP("MainWindow", "the plate in shear")},
        {"block tearing of the plate", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the plate")},
        {"the plate in bending", QT_TRANSLATE_NOOP("MainWindow", "the plate in bending")},
        {"the web in shear", QT_TRANSLATE_NOOP("MainWindow", "the web in shear")},
        {"the welds", QT_TRANSLATE_NOOP("MainWindow", "the welds")},
        {"the web's bolts in shear", QT_TRANSLATE_NOOP("MainWindow", "the web's bolts in shear")},
        {"the support's bolts in shear", QT_TRANSLATE_NOOP("MainWindow", "the support's bolts in shear")},
        {"bearing on the angles at the web", QT_TRANSLATE_NOOP("MainWindow", "bearing on the angles at the web")},
        {"bearing on the angles at the support", QT_TRANSLATE_NOOP("MainWindow", "bearing on the angles at the support")},
        {"bearing on the column's flange", QT_TRANSLATE_NOOP("MainWindow", "bearing on the column's flange")},
        {"the angles in shear", QT_TRANSLATE_NOOP("MainWindow", "the angles in shear")},
        {"block tearing of the angles", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the angles")},
        {"the angles in bending", QT_TRANSLATE_NOOP("MainWindow", "the angles in bending")},
        {"the girder's web bent out of its plane", QT_TRANSLATE_NOOP("MainWindow", "the girder's web bent out of its plane")},
        {"the plate pulled off the support", QT_TRANSLATE_NOOP("MainWindow", "the plate pulled off the support")},
        {"the beam's web at the plate", QT_TRANSLATE_NOOP("MainWindow", "the beam's web at the plate")},
        {"the beam at its notch", QT_TRANSLATE_NOOP("MainWindow", "the beam at its notch")},
        {"the girder's web in shear", QT_TRANSLATE_NOOP("MainWindow", "the girder's web in shear")},
        {"bearing on the girder's web", QT_TRANSLATE_NOOP("MainWindow", "bearing on the girder's web")},
        {"the column below the beams in buckling", QT_TRANSLATE_NOOP("MainWindow", "the column below the beams in buckling")},
        {"the column's section under the beams", QT_TRANSLATE_NOOP("MainWindow", "the column's section under the beams")},
        {"the column over the beams in buckling", QT_TRANSLATE_NOOP("MainWindow", "the column over the beams in buckling")},
        {"the column's section over the beams", QT_TRANSLATE_NOOP("MainWindow", "the column's section over the beams")},
        {"the joint does not fit", QT_TRANSLATE_NOOP("MainWindow", "the joint does not fit")},
        {"the column's web in shear", QT_TRANSLATE_NOOP("MainWindow", "the column's web in shear")},
        {"bearing on the column's web", QT_TRANSLATE_NOOP("MainWindow", "bearing on the column's web")},
        {"the column's web bent out of its plane", QT_TRANSLATE_NOOP("MainWindow", "the column's web bent out of its plane")},
        {"the beam at its trimmed flanges", QT_TRANSLATE_NOOP("MainWindow", "the beam at its trimmed flanges")},
        {"the notch's size", QT_TRANSLATE_NOOP("MainWindow", "the notch's size")},
        {"the plate, gross and net", QT_TRANSLATE_NOOP("MainWindow", "the plate, gross and net")},
        {"block tearing of the beam's web", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the beam's web")},
        {"the plate in buckling", QT_TRANSLATE_NOOP("MainWindow", "the plate in buckling")},
        {"the column's web behind the joint", QT_TRANSLATE_NOOP("MainWindow", "the column's web behind the joint")},
        {"the angles, gross and net", QT_TRANSLATE_NOOP("MainWindow", "the angles, gross and net")},
        {"the angles pulled off the support", QT_TRANSLATE_NOOP("MainWindow", "the angles pulled off the support")},
        {"the angles in buckling", QT_TRANSLATE_NOOP("MainWindow", "the angles in buckling")},
        {"the column's flange in bending", QT_TRANSLATE_NOOP("MainWindow", "the column's flange in bending")},
        {"the support's bolts, shear and pull", QT_TRANSLATE_NOOP("MainWindow", "the support's bolts, shear and pull")},
        {"bearing on the gusset", QT_TRANSLATE_NOOP("MainWindow", "bearing on the gusset")},
        {"bearing on the tongue plate", QT_TRANSLATE_NOOP("MainWindow", "bearing on the tongue plate")},
        {"bearing on the angle", QT_TRANSLATE_NOOP("MainWindow", "bearing on the angle")},
        {"the welds of the tongue plate", QT_TRANSLATE_NOOP("MainWindow", "the welds of the tongue plate")},
        {"the tube's walls along the welds", QT_TRANSLATE_NOOP("MainWindow", "the tube's walls along the welds")},
        {"the gusset's welds to the column", QT_TRANSLATE_NOOP("MainWindow", "the gusset's welds to the column")},
        {"the gusset's welds", QT_TRANSLATE_NOOP("MainWindow", "the gusset's welds")},
        {"the gusset's welds to the beam", QT_TRANSLATE_NOOP("MainWindow", "the gusset's welds to the beam")},
        {"the gusset along its welds", QT_TRANSLATE_NOOP("MainWindow", "the gusset along its welds")},
        {"the column's web behind the gusset", QT_TRANSLATE_NOOP("MainWindow", "the column's web behind the gusset")},
        {"the brace, gross", QT_TRANSLATE_NOOP("MainWindow", "the brace, gross")},
        {"the tube at its slot", QT_TRANSLATE_NOOP("MainWindow", "the tube at its slot")},
        {"the angle, net", QT_TRANSLATE_NOOP("MainWindow", "the angle, net")},
        {"block tearing of the tongue plate", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the tongue plate")},
        {"block tearing of the angle", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the angle")},
        {"the tongue plate, gross and net", QT_TRANSLATE_NOOP("MainWindow", "the tongue plate, gross and net")},
        {"the gusset, gross and net", QT_TRANSLATE_NOOP("MainWindow", "the gusset, gross and net")},
        {"block tearing of the gusset", QT_TRANSLATE_NOOP("MainWindow", "block tearing of the gusset")},
        {"the gusset in buckling", QT_TRANSLATE_NOOP("MainWindow", "the gusset in buckling")},
        {"the tongue plate in buckling", QT_TRANSLATE_NOOP("MainWindow", "the tongue plate in buckling")},
        {"the brace at the crossing", QT_TRANSLATE_NOOP("MainWindow", "the brace at the crossing")},
        {"the centre plate, gross and net", QT_TRANSLATE_NOOP("MainWindow", "the centre plate, gross and net")},
        {"the centre plate in buckling", QT_TRANSLATE_NOOP("MainWindow", "the centre plate in buckling")},
        {"the brace in buckling", QT_TRANSLATE_NOOP("MainWindow", "the brace in buckling")}};
    for (const auto& [key, text] : names)
        if (what == key) return MainWindow::tr(text);
    return QString::fromStdString(what);
}

// The wheel over a field that is not being edited scrolls the page, it does not change the number.
class WheelScrolls : public QObject {
public:
    using QObject::QObject;
    bool eventFilter(QObject* watched, QEvent* event) override {
        auto* field = qobject_cast<QWidget*>(watched);
        if (event->type() != QEvent::Wheel || field == nullptr || field->hasFocus()) return false;
        event->ignore();
        return true;
    }
};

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

    // End plate.
    auto* endPlate = new QWidget(tabs);
    auto* epForm = new QFormLayout(endPlate);
    const BeamPick epBeam = beamPick(endPlate);
    auto* epBeamGrade = grades(endPlate);
    auto* epPlateGrade = grades(endPlate);
    auto* epBolt = boltSizeBox(endPlate, QStringLiteral("M20"));
    auto* epClass = boltClassBox(endPlate);
    auto* epT = spin(endPlate, 4.0, 100.0, 15.0, QStringLiteral(" mm"));
    auto* epB = spin(endPlate, 50.0, 1000.0, 150.0, QStringLiteral(" mm"));
    auto* epW = spin(endPlate, 20.0, 800.0, 90.0, QStringLiteral(" mm"));
    auto* epAf = spin(endPlate, 2.0, 40.0, 7.0, QStringLiteral(" mm"));
    auto* epAw = spin(endPlate, 2.0, 40.0, 4.0, QStringLiteral(" mm"));
    auto* epExtended = new QCheckBox(tr("A bolt row above the tension flange"), endPlate);
    epExtended->setChecked(true);
    auto* epX = spin(endPlate, 5.0, 500.0, 45.0, QStringLiteral(" mm"));
    auto* epEx = spin(endPlate, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* epInner = new QSpinBox(endPlate);
    epInner->setRange(0, 10);
    epInner->setValue(2);
    auto* epShearRows = new QSpinBox(endPlate);
    epShearRows->setRange(0, 10);
    epShearRows->setValue(1);
    auto* epD1 = spin(endPlate, 5.0, 500.0, 45.0, QStringLiteral(" mm"));
    auto* epP = spin(endPlate, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* epColumn = new QCheckBox(tr("On a column; else a rigid support"), endPlate);
    epColumn->setChecked(true);
    const BeamPick epCol = beamPick(endPlate);
    epCol.kind->setCurrentIndex(2);  // HEB
    epCol.size->setCurrentText(QStringLiteral("200"));
    auto* epColGrade = grades(endPlate);
    auto* epBeta = new QComboBox(endPlate);
    epBeta->addItem(tr("Beam on one side (β = 1)"), 1.0);
    epBeta->addItem(tr("Balanced beams on both sides (β = 0)"), 0.0);
    epBeta->addItem(tr("Opposite moments on both sides (β = 2)"), 2.0);
    auto* epSigma = spin(endPlate, 0.0, 1000.0, 0.0, QStringLiteral(" N/mm²"));
    auto* epStiffeners = new QCheckBox(tr("Stiffeners level with the beam's flanges"), endPlate);
    auto* epWebPlate = new QCheckBox(tr("A web plate"), endPlate);
    auto* epAs = spin(endPlate, 2.0, 30.0, 5.0, QStringLiteral(" mm"));
    auto* epLength = spin(endPlate, 0.0, 100000.0, 6000.0, QStringLiteral(" mm"), 0);
    epLength->setSpecialValueText(tr("not classified"));
    auto* epFrame = new QComboBox(endPlate);
    epFrame->addItem(tr("Unbraced frame (kb = 25)"));
    epFrame->addItem(tr("Braced frame (kb = 8)"));
    auto* epMoment = spin(endPlate, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* epShear = spin(endPlate, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* epResult = resultLabel(endPlate);
    epForm->addRow(tr("Beam:"), pair(endPlate, epBeam.kind, epBeam.size));
    epForm->addRow(tr("Beam steel / plate steel:"), pair(endPlate, epBeamGrade, epPlateGrade));
    epForm->addRow(tr("Bolt and class:"), pair(endPlate, epBolt, epClass));
    epForm->addRow(tr("Plate thickness / width:"), pair(endPlate, epT, epB));
    epForm->addRow(tr("Gauge w (across):"), epW);
    epForm->addRow(tr("Weld throats, flange / web:"), pair(endPlate, epAf, epAw));
    epForm->addRow(QString(), epExtended);
    epForm->addRow(tr("That row from the flange / to the plate's edge:"), pair(endPlate, epX, epEx));
    epForm->addRow(tr("Rows below the flange / shear rows:"), pair(endPlate, epInner, epShearRows));
    epForm->addRow(tr("First row from the flange / pitch:"), pair(endPlate, epD1, epP));
    epForm->addRow(QString(), epColumn);
    epForm->addRow(tr("Column / steel:"), pair(endPlate, pair(endPlate, epCol.kind, epCol.size), epColGrade));
    epForm->addRow(tr("Beams at the column / web stress σcom:"), pair(endPlate, epBeta, epSigma));
    epForm->addRow(QString(), pair(endPlate, epStiffeners, epWebPlate));
    epForm->addRow(tr("Stiffener welds' throat:"), epAs);
    epForm->addRow(tr("Beam span / frame:"), pair(endPlate, epLength, epFrame));
    epForm->addRow(tr("Moment / shear:"), pair(endPlate, epMoment, epShear));
    epForm->addRow(epResult);
    tabs->addTab(endPlate, tr("End plate"));

    // What a pinned beam end is fixed to, and where a girder and its notches are.
    struct SupportPick {
        QComboBox* on;
        BeamPick member;
        QComboBox* grade;
        QDoubleSpinBox *drop, *first, *top, *bottom, *length;
        QDoubleSpinBox *trim, *trimLength;
        QCheckBox* both;
        QDoubleSpinBox *otherShear, *otherAxial;
    };
    const auto supportPick = [&](QWidget* page, QFormLayout* form, int on) {
        SupportPick pick;
        pick.on = new QComboBox(page);
        pick.on->addItems({tr("An unknown support"), tr("A column's flange"), tr("A girder's web"), tr("A column's web, between its flanges")});
        pick.on->setCurrentIndex(on);
        pick.member = beamPick(page);
        pick.member.kind->setCurrentIndex(2);  // HEB
        pick.member.size->setCurrentText(QStringLiteral("200"));
        pick.grade = grades(page);
        pick.drop = spin(page, -1000.0, 1000.0, 0.0, QStringLiteral(" mm"));
        pick.first = spin(page, 0.0, 2000.0, 0.0, QStringLiteral(" mm"));
        pick.top = spin(page, 0.0, 1000.0, 0.0, QStringLiteral(" mm"));
        pick.bottom = spin(page, 0.0, 1000.0, 0.0, QStringLiteral(" mm"));
        pick.length = spin(page, 0.0, 2000.0, 0.0, QStringLiteral(" mm"));
        pick.trim = spin(page, 0.0, 1000.0, 0.0, QStringLiteral(" mm"));
        pick.trimLength = spin(page, 0.0, 2000.0, 0.0, QStringLiteral(" mm"));
        for (QDoubleSpinBox* each : {pick.first, pick.top, pick.bottom, pick.length, pick.trim, pick.trimLength}) each->setSpecialValueText(tr("worked out"));
        form->addRow(tr("Beam's support:"), pick.on);
        form->addRow(tr("Column or girder / steel:"), pair(page, pair(page, pick.member.kind, pick.member.size), pick.grade));
        form->addRow(tr("Beam's top under the girder's / first bolt under it:"), pair(page, pick.drop, pick.first));
        form->addRow(tr("Notch: top / bottom / length:"), pair(page, pair(page, pick.top, pick.bottom), pick.length));
        form->addRow(tr("Beam's flanges between the column's: width / length:"), pair(page, pick.trim, pick.trimLength));
        pick.both = new QCheckBox(tr("The same beam on the web's other side too"), page);
        pick.otherShear = spin(page, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
        pick.otherAxial = spin(page, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
        form->addRow(QString(), pick.both);
        form->addRow(tr("Its shear / force along it (+ pull):"), pair(page, pick.otherShear, pick.otherAxial));
        // A usual section for what was picked, unless another was set.
        connect(pick.on, &QComboBox::currentIndexChanged, page, [pick](int index) {
            const auto is = [&](int kind, const char* size) { return pick.member.kind->currentIndex() == kind && pick.member.size->currentText() == QLatin1String(size); };
            if (index == 2 && is(2, "200")) {
                pick.member.kind->setCurrentIndex(0);
                pick.member.size->setCurrentText(QStringLiteral("400"));
            } else if (index == 2 && is(2, "300")) {
                pick.member.kind->setCurrentIndex(0);
                pick.member.size->setCurrentText(QStringLiteral("400"));
            } else if (index == 1 && is(0, "400")) {
                pick.member.kind->setCurrentIndex(2);
                pick.member.size->setCurrentText(QStringLiteral("200"));
            } else if (index == 3 && (is(0, "400") || is(2, "200"))) {
                pick.member.kind->setCurrentIndex(2);
                pick.member.size->setCurrentText(QStringLiteral("300"));
            }
        });
        return pick;
    };
    const auto takeSupport = [](const SupportPick& pick, bool& column, core::ToolboxKind& kind, std::string& size, std::string& grade, core::GirderSupport& girder) {
        const int on = pick.on->currentIndex();
        kind = girder.kind = static_cast<core::ToolboxKind>(pick.member.kind->currentData().toInt());
        size = girder.size = pick.member.size->currentText().toStdString();
        grade = girder.grade = pick.grade->currentText().toStdString();
        column = on == 1;
        girder.on = on >= 2;
        girder.upright = on == 3;
        girder.drop = pick.drop->value();
        girder.first = pick.first->value();
        girder.notchTop = pick.top->value();
        girder.notchBottom = pick.bottom->value();
        girder.notchLength = girder.upright ? pick.trimLength->value() : pick.length->value();
        girder.trim = pick.trim->value();
        girder.both = girder.on && pick.both->isChecked();
        girder.otherShear = pick.otherShear->value();
        girder.otherAxial = pick.otherAxial->value();
        for (QWidget* field : {pick.member.kind, pick.member.size, pick.grade}) field->setEnabled(on > 0);
        for (QWidget* field : {pick.drop, pick.top, pick.bottom, pick.length}) field->setEnabled(on == 2);
        for (QWidget* field : {pick.trim, pick.trimLength}) field->setEnabled(on == 3);
        pick.first->setEnabled(girder.on);
        pick.both->setEnabled(girder.on);
        for (QWidget* field : {pick.otherShear, pick.otherAxial}) field->setEnabled(girder.both);
    };
    const auto girderLine = [this](QStringList& lines, const std::optional<core::GirderCheck>& on) {
        if (!on) return;
        const auto kn = [](double value) { return value > 0.0 ? QString::number(value, 'f', 1) : QStringLiteral("-"); };
        if (on->upright) {
            lines << (on->length > 0.0 ? tr("Beam's flanges trimmed to %1 mm over %2 mm, bending there %3 kN; first bolt %4 mm under the beam's top")
                                             .arg(on->trim, 0, 'f', 0).arg(on->length, 0, 'f', 0).arg(kn(on->notchBending)).arg(on->first, 0, 'f', 0)
                                       : tr("The beam goes between the column's flanges whole; first bolt %1 mm under the beam's top").arg(on->first, 0, 'f', 0));
            lines << tr("Column's web: shear %1, bearing %2 kN; out of its plane %3 kN").arg(kn(on->webShear), kn(on->webBearing), kn(on->webOut));
            if (on->both)
                lines << tr("Both beams on the column's web: %1 kN, across it %2 kN, use %3; the joint opposite: use %4")
                             .arg(on->onWeb, 0, 'f', 1).arg(on->across, 0, 'f', 1).arg(percent(on->webUse)).arg(percent(on->otherUse));
            return;
        }
        lines << (on->length > 0.0 ? tr("Notch: top %1, bottom %2, length %3 mm; first bolt %4 mm under the beam's top")
                                         .arg(on->top, 0, 'f', 0).arg(on->bottom, 0, 'f', 0).arg(on->length, 0, 'f', 0).arg(on->first, 0, 'f', 0)
                                   : tr("No notch is needed; first bolt %1 mm under the beam's top").arg(on->first, 0, 'f', 0));
        if (on->length > 0.0)
            lines << tr("Beam at the notch: shear %1, block tearing %2, bending %3 kN").arg(kn(on->notchShear), kn(on->notchTearing), kn(on->notchBending));
        lines << tr("Girder's web: shear %1, bearing %2 kN; out of its plane %3 kN").arg(kn(on->webShear), kn(on->webBearing), kn(on->webOut));
        if (on->both)
            lines << tr("Both beams on the girder's web: %1 kN, across it %2 kN, use %3; the joint opposite: use %4")
                         .arg(on->onWeb, 0, 'f', 1).arg(on->across, 0, 'f', 1).arg(percent(on->webUse)).arg(percent(on->otherUse));
    };
    // Fin plate.
    auto* finPlate = new QWidget(tabs);
    auto* fpForm = new QFormLayout(finPlate);
    const BeamPick fpBeam = beamPick(finPlate);
    auto* fpBeamGrade = grades(finPlate);
    auto* fpPlateGrade = grades(finPlate);
    auto* fpBolt = boltSizeBox(finPlate, QStringLiteral("M20"));
    auto* fpClass = boltClassBox(finPlate);
    auto* fpCount = new QSpinBox(finPlate);
    fpCount->setRange(1, 12);
    fpCount->setValue(3);
    auto* fpP1 = spin(finPlate, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* fpE1 = spin(finPlate, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* fpE2 = spin(finPlate, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* fpT = spin(finPlate, 3.0, 50.0, 10.0, QStringLiteral(" mm"));
    auto* fpZ = spin(finPlate, 5.0, 500.0, 50.0, QStringLiteral(" mm"));
    auto* fpE2b = spin(finPlate, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* fpA = spin(finPlate, 2.0, 30.0, 5.0, QStringLiteral(" mm"));
    auto* fpShear = spin(finPlate, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* fpAxial = spin(finPlate, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* fpResult = resultLabel(finPlate);
    fpForm->addRow(tr("Beam:"), pair(finPlate, fpBeam.kind, fpBeam.size));
    fpForm->addRow(tr("Beam steel / plate steel:"), pair(finPlate, fpBeamGrade, fpPlateGrade));
    fpForm->addRow(tr("Bolt and class:"), pair(finPlate, fpBolt, fpClass));
    fpForm->addRow(tr("Bolts in the line / pitch p1:"), pair(finPlate, fpCount, fpP1));
    fpForm->addRow(tr("Plate edges e1 (top, bottom) / e2:"), pair(finPlate, fpE1, fpE2));
    fpForm->addRow(tr("Plate thickness / weld throat:"), pair(finPlate, fpT, fpA));
    fpForm->addRow(tr("Welds to the bolts z / beam end e2b:"), pair(finPlate, fpZ, fpE2b));
    const SupportPick fpOn = supportPick(finPlate, fpForm, 0);
    fpForm->addRow(tr("Shear / force along the beam (+ pull):"), pair(finPlate, fpShear, fpAxial));
    fpForm->addRow(fpResult);
    tabs->addTab(finPlate, tr("Fin plate"));

    // Web angles.
    auto* cleats = new QWidget(tabs);
    auto* waForm = new QFormLayout(cleats);
    const BeamPick waBeam = beamPick(cleats);
    auto* waBeamGrade = grades(cleats);
    const BeamPick waAngle = anglePick(cleats);
    auto* waAngleGrade = grades(cleats);
    auto* waLong = new QCheckBox(tr("The longer leg on the beam's web"), cleats);
    waLong->setChecked(true);
    auto* waBolt = boltSizeBox(cleats, QStringLiteral("M20"));
    auto* waClass = boltClassBox(cleats);
    auto* waCount = new QSpinBox(cleats);
    waCount->setRange(1, 12);
    waCount->setValue(3);
    auto* waP1 = spin(cleats, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* waE1 = spin(cleats, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* waZ = spin(cleats, 5.0, 500.0, 55.0, QStringLiteral(" mm"));
    auto* waG = spin(cleats, 5.0, 500.0, 50.0, QStringLiteral(" mm"));
    auto* waGap = spin(cleats, 0.0, 100.0, 10.0, QStringLiteral(" mm"));
    auto* waShear = spin(cleats, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* waAxial = spin(cleats, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* waResult = resultLabel(cleats);
    waForm->addRow(tr("Beam:"), pair(cleats, pair(cleats, waBeam.kind, waBeam.size), waBeamGrade));
    waForm->addRow(tr("Angles / steel:"), pair(cleats, pair(cleats, waAngle.kind, waAngle.size), waAngleGrade));
    waForm->addRow(QString(), waLong);
    waForm->addRow(tr("Bolt and class:"), pair(cleats, waBolt, waClass));
    waForm->addRow(tr("Bolt rows / pitch p1:"), pair(cleats, waCount, waP1));
    waForm->addRow(tr("End distance e1 / gap at the beam:"), pair(cleats, waE1, waGap));
    waForm->addRow(tr("Support to the web's bolts z:"), waZ);
    waForm->addRow(tr("Web to the support's bolts g:"), waG);
    const SupportPick waOn = supportPick(cleats, waForm, 1);
    waForm->addRow(tr("Shear / force along the beam (+ pull):"), pair(cleats, waShear, waAxial));
    waForm->addRow(waResult);
    tabs->addTab(cleats, tr("Web angles"));

    // A header plate.
    auto* header = new QWidget(tabs);
    auto* hpForm = new QFormLayout(header);
    const BeamPick hpBeam = beamPick(header);
    auto* hpBeamGrade = grades(header);
    auto* hpTp = spin(header, 3.0, 60.0, 10.0, QStringLiteral(" mm"));
    auto* hpGrade = grades(header);
    auto* hpBolt = boltSizeBox(header, QStringLiteral("M20"));
    auto* hpClass = boltClassBox(header);
    auto* hpCount = new QSpinBox(header);
    hpCount->setRange(1, 12);
    hpCount->setValue(3);
    auto* hpP1 = spin(header, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* hpW = spin(header, 20.0, 500.0, 100.0, QStringLiteral(" mm"));
    auto* hpE1 = spin(header, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* hpE2 = spin(header, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* hpA = spin(header, 2.0, 30.0, 4.0, QStringLiteral(" mm"));
    auto* hpShear = spin(header, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* hpAxial = spin(header, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* hpResult = resultLabel(header);
    hpForm->addRow(tr("Beam:"), pair(header, pair(header, hpBeam.kind, hpBeam.size), hpBeamGrade));
    hpForm->addRow(tr("Plate thickness / steel:"), pair(header, hpTp, hpGrade));
    hpForm->addRow(tr("Bolt and class:"), pair(header, hpBolt, hpClass));
    hpForm->addRow(tr("Bolt rows / pitch p1:"), pair(header, hpCount, hpP1));
    hpForm->addRow(tr("Between the two lines of bolts w:"), hpW);
    hpForm->addRow(tr("Edges: end e1 / side e2:"), pair(header, hpE1, hpE2));
    hpForm->addRow(tr("Throat of the two welds to the web:"), hpA);
    const SupportPick hpOn = supportPick(header, hpForm, 1);
    hpForm->addRow(tr("Shear / force along the beam (+ pull):"), pair(header, hpShear, hpAxial));
    hpForm->addRow(hpResult);
    tabs->addTab(header, tr("Header plate"));

    // A brace on its gusset.
    auto* bracing = new QWidget(tabs);
    auto* brForm = new QFormLayout(bracing);
    const BeamPick brBrace = bracePick(bracing);
    auto* brGrade = grades(bracing);
    auto* brTwo = new QCheckBox(tr("An angle on each side of the gusset"), bracing);
    auto* brLong = new QCheckBox(tr("The longer leg on the gusset"), bracing);
    brLong->setChecked(true);
    auto* brCross = new QCheckBox(tr("Two braces crossing in a bay"), bracing);
    brCross->setToolTip(tr("The bay gives the angle and the length; the model is the whole bay with its columns, beams and both braces"));
    auto* brBay = spin(bracing, 500.0, 50000.0, 6000.0, QStringLiteral(" mm"));
    auto* brStorey = spin(bracing, 500.0, 50000.0, 4000.0, QStringLiteral(" mm"));
    for (QDoubleSpinBox* box : {brBay, brStorey}) box->setSingleStep(100.0);
    auto* brAngle = spin(bracing, 0.0, 75.0, 45.0, QStringLiteral("°"));
    auto* brBolt = boltSizeBox(bracing, QStringLiteral("M20"));
    auto* brClass = boltClassBox(bracing);
    auto* brRows = new QSpinBox(bracing);
    brRows->setRange(1, 12);
    brRows->setValue(3);
    auto* brColumns = new QSpinBox(bracing);
    brColumns->setRange(1, 2);
    auto* brP1 = spin(bracing, 10.0, 500.0, 60.0, QStringLiteral(" mm"));
    auto* brP2 = spin(bracing, 10.0, 500.0, 60.0, QStringLiteral(" mm"));
    auto* brE1 = spin(bracing, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* brE2 = spin(bracing, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* brG = spin(bracing, 0.0, 500.0, 0.0, QStringLiteral(" mm"));
    brG->setSpecialValueText(tr("usual"));
    auto* brTg = spin(bracing, 2.0, 100.0, 10.0, QStringLiteral(" mm"));
    auto* brGussetGrade = grades(bracing);
    auto* brA = spin(bracing, 2.0, 40.0, 5.0, QStringLiteral(" mm"));
    auto* brTt = spin(bracing, 2.0, 100.0, 10.0, QStringLiteral(" mm"));
    auto* brAt = spin(bracing, 2.0, 40.0, 4.0, QStringLiteral(" mm"));
    auto* brSlot = spin(bracing, 0.0, 1000.0, 0.0, QStringLiteral(" mm"));
    brSlot->setSpecialValueText(tr("worked out"));
    auto* brSupport = new QComboBox(bracing);
    brSupport->addItems({tr("In the corner of a column and a beam"), tr("On a column"), tr("Unknown support")});
    const BeamPick brCol = beamPick(bracing);
    brCol.kind->setCurrentIndex(2);  // HEB
    brCol.size->setCurrentText(QStringLiteral("200"));
    auto* brColGrade = grades(bracing);
    const BeamPick brBeam = beamPick(bracing);
    auto* brBeamGrade = grades(bracing);
    auto* brBeamJoint = new QComboBox(bracing);
    brBeamJoint->addItems({tr("Left out"), tr("Fin plate, as on its tab"), tr("Web angles, as on their tab"), tr("Header plate, as on its tab")});
    brBeamJoint->setToolTip(tr("Its plate or angles, bolts and the beam's shear are those of that tab; the beam and the column are the ones here"));
    auto* brForce = spin(bracing, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* brResult = resultLabel(bracing);
    brForm->addRow(tr("Bracing member / steel:"), pair(bracing, pair(bracing, brBrace.kind, brBrace.size), brGrade));
    brForm->addRow(QString(), pair(bracing, brTwo, brLong));
    brForm->addRow(QString(), brCross);
    brForm->addRow(tr("Bay between the columns / between the beams:"), pair(bracing, brBay, brStorey));
    brForm->addRow(tr("Its angle from the level:"), brAngle);
    brForm->addRow(tr("Bolt and class:"), pair(bracing, brBolt, brClass));
    brForm->addRow(tr("Bolts along / across:"), pair(bracing, brRows, brColumns));
    brForm->addRow(tr("Bolt pitches p1 / p2:"), pair(bracing, brP1, brP2));
    brForm->addRow(tr("End distance e1 / gusset's side edge e2:"), pair(bracing, brE1, brE2));
    brForm->addRow(tr("Gauge from the angle's heel:"), brG);
    brForm->addRow(tr("Gusset: thickness / weld throat / steel:"), pair(bracing, pair(bracing, brTg, brA), brGussetGrade));
    brForm->addRow(tr("Tongue: thickness / weld throat / weld length:"), pair(bracing, pair(bracing, brTt, brAt), brSlot));
    brForm->addRow(tr("Gusset welded:"), brSupport);
    brForm->addRow(tr("Column / steel:"), pair(bracing, pair(bracing, brCol.kind, brCol.size), brColGrade));
    brForm->addRow(tr("Beam:"), pair(bracing, pair(bracing, brBeam.kind, brBeam.size), brBeamGrade));
    brForm->addRow(tr("Beam to the column:"), brBeamJoint);
    auto* brLength = spin(bracing, 0.0, 100000.0, 0.0, QStringLiteral(" mm"));
    brLength->setSpecialValueText(tr("not checked"));
    brLength->setSingleStep(100.0);
    brLength->setToolTip(tr("Between the nodes at the brace's two ends: its own buckling is checked with it"));
    auto* brFactor = spin(bracing, 0.1, 3.0, 1.0, QString());
    brFactor->setDecimals(2);
    brFactor->setSingleStep(0.05);
    auto* brPacks = new QSpinBox(bracing);
    brPacks->setRange(0, 100);
    brPacks->setToolTip(tr("Plates as thick as the gusset, bolted between the two angles along the brace"));
    brForm->addRow(tr("Brace's length / its factor / packs:"), pair(bracing, pair(bracing, brLength, brFactor), brPacks));
    auto* brOther = spin(bracing, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    brOther->setToolTip(tr("Pulled, the other brace holds the pushed one at the crossing; 0 when it carries nothing"));
    brForm->addRow(tr("Axial force (+ tension) / in the other brace:"), pair(bracing, brForce, brOther));
    brForm->addRow(brResult);
    tabs->addTab(bracing, tr("Bracing"));

    // Beam splice.
    auto* splice = new QWidget(tabs);
    auto* bsForm = new QFormLayout(splice);
    const BeamPick bsBeam = beamPick(splice);
    auto* bsBeamGrade = grades(splice);
    auto* bsPlateGrade = grades(splice);
    auto* bsBolt = boltSizeBox(splice, QStringLiteral("M20"));
    auto* bsClass = boltClassBox(splice);
    auto* bsFlangeRows = new QSpinBox(splice);
    bsFlangeRows->setRange(1, 12);
    bsFlangeRows->setValue(3);
    auto* bsFp1 = spin(splice, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* bsFe1 = spin(splice, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* bsWf = spin(splice, 20.0, 1000.0, 90.0, QStringLiteral(" mm"));
    auto* bsTfo = spin(splice, 3.0, 100.0, 12.0, QStringLiteral(" mm"));
    auto* bsInner = new QCheckBox(tr("Inner flange plates (double shear)"), splice);
    auto* bsTfi = spin(splice, 3.0, 100.0, 10.0, QStringLiteral(" mm"));
    auto* bsWebRows = new QSpinBox(splice);
    bsWebRows->setRange(1, 20);
    bsWebRows->setValue(3);
    auto* bsWebColumns = new QSpinBox(splice);
    bsWebColumns->setRange(1, 4);
    bsWebColumns->setValue(2);
    auto* bsWp1 = spin(splice, 10.0, 500.0, 70.0, QStringLiteral(" mm"));
    auto* bsWp2 = spin(splice, 10.0, 500.0, 60.0, QStringLiteral(" mm"));
    auto* bsWe1 = spin(splice, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* bsWe2 = spin(splice, 5.0, 500.0, 40.0, QStringLiteral(" mm"));
    auto* bsTwp = spin(splice, 3.0, 100.0, 8.0, QStringLiteral(" mm"));
    auto* bsGap = spin(splice, 0.0, 100.0, 10.0, QStringLiteral(" mm"));
    auto* bsMoment = spin(splice, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* bsShear = spin(splice, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* bsAxial = spin(splice, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* bsResult = resultLabel(splice);
    bsForm->addRow(tr("Beam:"), pair(splice, bsBeam.kind, bsBeam.size));
    bsForm->addRow(tr("Beam steel / plate steel:"), pair(splice, bsBeamGrade, bsPlateGrade));
    bsForm->addRow(tr("Bolt and class:"), pair(splice, bsBolt, bsClass));
    bsForm->addRow(tr("Flange: rows of two each side / gauge:"), pair(splice, bsFlangeRows, bsWf));
    bsForm->addRow(tr("Flange: pitch / end distance:"), pair(splice, bsFp1, bsFe1));
    bsForm->addRow(tr("Outer plate / inner plates:"), pair(splice, bsTfo, bsTfi));
    bsForm->addRow(QString(), bsInner);
    bsForm->addRow(tr("Web: rows / columns each side:"), pair(splice, bsWebRows, bsWebColumns));
    bsForm->addRow(tr("Web: pitch up / along:"), pair(splice, bsWp1, bsWp2));
    bsForm->addRow(tr("Web: plate edge / end distance:"), pair(splice, bsWe1, bsWe2));
    bsForm->addRow(tr("Web plates / gap between the beams:"), pair(splice, bsTwp, bsGap));
    bsForm->addRow(tr("Moment / shear:"), pair(splice, bsMoment, bsShear));
    bsForm->addRow(tr("Axial force (+ tension):"), bsAxial);
    bsForm->addRow(bsResult);
    tabs->addTab(splice, tr("Beam splice"));

    // The column itself under its beams.
    auto* columnPage = new QWidget(tabs);
    auto* cuForm = new QFormLayout(columnPage);
    BeamPick cuCol = beamPick(columnPage);
    cuCol.kind->setCurrentIndex(2);  // HEB
    cuCol.size->setCurrentText(QStringLiteral("200"));
    auto* cuGrade = grades(columnPage);
    auto* cuTake = new QPushButton(tr("Take the beam and the column from the joint's tab"), columnPage);
    cuTake->setToolTip(tr("From the tab of a fin plate, web angles or a header plate on a column that was open last: a beam on the flange goes to flange A, beams on the web to its two sides"));
    cuTake->setAutoDefault(false);
    auto* cuAbove = spin(columnPage, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    struct BeamOn {
        QDoubleSpinBox *shear, *off;
    };
    const auto beamOn = [&](const QString& name) {
        BeamOn on{spin(columnPage, 0.0, 100000.0, 0.0, QStringLiteral(" kN")), spin(columnPage, 0.0, 2000.0, 100.0, QStringLiteral(" mm"))};
        cuForm->addRow(name, pair(columnPage, on.shear, on.off));
        return on;
    };
    cuForm->addRow(tr("Column / steel:"), pair(columnPage, pair(columnPage, cuCol.kind, cuCol.size), cuGrade));
    cuForm->addRow(QString(), cuTake);
    cuForm->addRow(tr("From the storeys above (+ compression):"), cuAbove);
    const BeamOn cuFlangeA = beamOn(tr("Beam on flange A: reaction / off the column's face:"));
    const BeamOn cuFlangeB = beamOn(tr("Beam on flange B:"));
    const BeamOn cuWebA = beamOn(tr("Beam on the web, side A:"));
    const BeamOn cuWebB = beamOn(tr("Beam on the web, side B:"));
    auto* cuMy = spin(columnPage, -100000.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* cuMz = spin(columnPage, -100000.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* cuBelow = spin(columnPage, 100.0, 100000.0, 4000.0, QStringLiteral(" mm"), 0);
    auto* cuOver = spin(columnPage, 0.0, 100000.0, 0.0, QStringLiteral(" mm"), 0);
    cuOver->setSpecialValueText(tr("the column ends here"));
    for (QDoubleSpinBox* box : {cuBelow, cuOver}) box->setSingleStep(100.0);
    auto* cuFactorY = spin(columnPage, 0.1, 10.0, 1.0, QString(), 2);
    auto* cuFactorZ = spin(columnPage, 0.1, 10.0, 1.0, QString(), 2);
    for (QDoubleSpinBox* box : {cuFactorY, cuFactorZ}) box->setSingleStep(0.05);
    auto* cuResult = resultLabel(columnPage);
    cuForm->addRow(tr("Other moments at the floor, strong / weak axis:"), pair(columnPage, cuMy, cuMz));
    cuForm->addRow(tr("Column's length below the beams / over them:"), pair(columnPage, cuBelow, cuOver));
    cuForm->addRow(tr("Buckling length factors, strong / weak axis:"), pair(columnPage, cuFactorY, cuFactorZ));
    cuForm->addRow(cuResult);
    tabs->addTab(columnPage, tr("Column"));

    // Column base.
    auto* base = new QWidget(tabs);
    auto* cbForm = new QFormLayout(base);
    BeamPick cbCol = beamPick(base);
    cbCol.kind->setCurrentIndex(2);  // HEB
    cbCol.size->setCurrentText(QStringLiteral("200"));
    auto* cbColGrade = grades(base);
    auto* cbPlateGrade = grades(base);
    auto* cbLp = spin(base, 50.0, 3000.0, 400.0, QStringLiteral(" mm"));
    auto* cbBp = spin(base, 50.0, 3000.0, 300.0, QStringLiteral(" mm"));
    auto* cbTp = spin(base, 5.0, 150.0, 25.0, QStringLiteral(" mm"));
    auto* cbConcrete = new QComboBox(base);
    for (const auto& [name, fck] : core::concreteClasses()) cbConcrete->addItem(QString::fromStdString(name));
    cbConcrete->setCurrentText(QStringLiteral("C25/30"));
    auto* cbAlpha = spin(base, 1.0, 3.0, 1.5, QString(), 2);
    auto* cbGrout = spin(base, 0.0, 200.0, 30.0, QStringLiteral(" mm"));
    auto* cbAnchor = boltSizeBox(base, QStringLiteral("M20"));
    auto* cbAnchorClass = boltClassBox(base);
    cbAnchorClass->setCurrentText(QStringLiteral("5.6"));
    auto* cbWhere = new QComboBox(base);
    cbWhere->addItem(tr("Outside the flanges"));
    cbWhere->addItem(tr("Between the flanges"));
    auto* cbEa = spin(base, 10.0, 500.0, 50.0, QStringLiteral(" mm"));
    auto* cbWa = spin(base, 20.0, 3000.0, 200.0, QStringLiteral(" mm"));
    auto* cbAf = spin(base, 2.0, 40.0, 8.0, QStringLiteral(" mm"));
    auto* cbAw = spin(base, 2.0, 40.0, 5.0, QStringLiteral(" mm"));
    auto* cbAxial = spin(base, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* cbMoment = spin(base, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* cbShear = spin(base, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* cbMomentZ = spin(base, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m"));
    auto* cbHef = spin(base, 40.0, 2000.0, 200.0, QStringLiteral(" mm"), 0);
    auto* cbCracked = new QCheckBox(tr("Cracked concrete"), base);
    cbCracked->setChecked(true);
    auto* cbCx = spin(base, 0.0, 10000.0, 0.0, QStringLiteral(" mm"), 0);
    cbCx->setSpecialValueText(tr("far"));
    auto* cbCy = spin(base, 0.0, 10000.0, 0.0, QStringLiteral(" mm"), 0);
    cbCy->setSpecialValueText(tr("far"));
    auto* cbDepth = spin(base, 0.0, 10000.0, 0.0, QStringLiteral(" mm"), 0);
    cbDepth->setSpecialValueText(tr("deep"));
    auto* cbLength = spin(base, 0.0, 100000.0, 4000.0, QStringLiteral(" mm"), 0);
    cbLength->setSpecialValueText(tr("not classified"));
    auto* cbResult = resultLabel(base);
    cbForm->addRow(tr("Column / steel:"), pair(base, pair(base, cbCol.kind, cbCol.size), cbColGrade));
    cbForm->addRow(tr("Base plate along the web / across:"), pair(base, cbLp, cbBp));
    cbForm->addRow(tr("Plate thickness / steel:"), pair(base, cbTp, cbPlateGrade));
    cbForm->addRow(tr("Concrete / α (EN 1992-1-1 6.7):"), pair(base, cbConcrete, cbAlpha));
    cbForm->addRow(tr("Grout:"), cbGrout);
    cbForm->addRow(tr("Anchors (two a side) and class:"), pair(base, cbAnchor, cbAnchorClass));
    cbForm->addRow(tr("Anchors:"), cbWhere);
    cbForm->addRow(tr("From the flange's face / gauge across:"), pair(base, cbEa, cbWa));
    cbForm->addRow(tr("Weld throats, flange / web:"), pair(base, cbAf, cbAw));
    cbForm->addRow(tr("Axial force (+ compression) / moment:"), pair(base, cbAxial, cbMoment));
    cbForm->addRow(tr("Shear / column length:"), pair(base, cbShear, cbLength));
    cbForm->addRow(tr("Moment about the weak axis:"), cbMomentZ);
    cbForm->addRow(tr("Anchors' embedment hef (EN 1992-4):"), pair(base, cbHef, cbCracked));
    cbForm->addRow(tr("Foundation's edges along / across / depth:"), pair(base, pair(base, cbCx, cbCy), cbDepth));
    cbForm->addRow(cbResult);
    tabs->addTab(base, tr("Column base"));

    // A column on a column.
    auto* columnSplice = new QWidget(tabs);
    auto* csForm = new QFormLayout(columnSplice);
    BeamPick csUp = beamPick(columnSplice), csLow = beamPick(columnSplice);
    for (const BeamPick& each : {csUp, csLow}) {
        each.kind->setCurrentIndex(2);  // HEB
        each.size->setCurrentText(QStringLiteral("200"));
    }
    auto* csGrade = grades(columnSplice);
    auto* csPlateGrade = grades(columnSplice);
    auto* csBolt = boltSizeBox(columnSplice, QStringLiteral("M20"));
    auto* csClass = boltClassBox(columnSplice);
    auto* csType = new QComboBox(columnSplice);
    csType->addItem(tr("Cover plates bolted to the flanges and the web"));
    csType->addItem(tr("End plates welded to the columns, bolted together"));
    const auto csSpin = [&](double low, double high, double value) { return spin(columnSplice, low, high, value, QStringLiteral(" mm")); };
    const auto csForce = [&](double low, const QString& unit) { return spin(columnSplice, low, 100000.0, 0.0, unit); };
    const auto csCount = [&](int most, int value) {
        auto* box = new QSpinBox(columnSplice);
        box->setRange(1, most);
        box->setValue(value);
        return box;
    };
    auto* csEnds = new QComboBox(columnSplice);
    csEnds->addItem(tr("Machined for contact"));
    csEnds->addItem(tr("With a gap"));
    auto* csGap = csSpin(0.0, 100.0, 10.0);
    auto *csFlangeRows = csCount(12, 2), *csWebRows = csCount(12, 1), *csWebLines = csCount(8, 2);
    auto *csFp1 = csSpin(10.0, 500.0, 70.0), *csFe1 = csSpin(5.0, 500.0, 40.0), *csWf = csSpin(20.0, 1000.0, 120.0);
    auto *csTfo = csSpin(3.0, 100.0, 12.0), *csTfi = csSpin(3.0, 100.0, 10.0);
    auto* csInner = new QCheckBox(tr("Inner flange plates (double shear)"), columnSplice);
    auto *csWp1 = csSpin(10.0, 500.0, 70.0), *csWe1 = csSpin(5.0, 500.0, 40.0), *csWp2 = csSpin(10.0, 500.0, 60.0), *csWe2 = csSpin(5.0, 500.0, 35.0);
    auto* csTwp = csSpin(3.0, 100.0, 8.0);
    auto *csLp = csSpin(50.0, 3000.0, 230.0), *csBp = csSpin(50.0, 3000.0, 230.0), *csTp = csSpin(3.0, 150.0, 20.0);
    auto* csWhere = new QComboBox(columnSplice);
    csWhere->addItem(tr("Between the flanges"));
    csWhere->addItem(tr("Outside the flanges"));
    auto *csEa = csSpin(10.0, 1000.0, 45.0), *csW = csSpin(20.0, 1000.0, 110.0), *csAf = csSpin(2.0, 40.0, 6.0), *csAw = csSpin(2.0, 40.0, 4.0);
    auto* csAxial = csForce(-100000.0, QStringLiteral(" kN"));
    auto *csMy = csForce(0.0, QStringLiteral(" kN·m")), *csMz = csForce(0.0, QStringLiteral(" kN·m"));
    auto *csVz = csForce(0.0, QStringLiteral(" kN")), *csVy = csForce(0.0, QStringLiteral(" kN"));
    auto* csResult = resultLabel(columnSplice);
    csForm->addRow(tr("Upper column:"), pair(columnSplice, csUp.kind, csUp.size));
    csForm->addRow(tr("Lower column:"), pair(columnSplice, csLow.kind, csLow.size));
    csForm->addRow(tr("Column steel / plate steel:"), pair(columnSplice, csGrade, csPlateGrade));
    csForm->addRow(tr("Bolt and class:"), pair(columnSplice, csBolt, csClass));
    csForm->addRow(tr("Joined by:"), csType);
    std::vector<QWidget*> csCovers, csPlates;
    const auto csRow = [&](std::vector<QWidget*>& of, const QString& name, QWidget* field) {
        csForm->addRow(name, field);
        of.push_back(field);
    };
    csRow(csCovers, tr("The columns' ends / gap:"), pair(columnSplice, csEnds, csGap));
    csRow(csCovers, tr("Flange: rows of two each side / gauge:"), pair(columnSplice, csFlangeRows, csWf));
    csRow(csCovers, tr("Flange: pitch / end distance:"), pair(columnSplice, csFp1, csFe1));
    csRow(csCovers, tr("Outer plate / inner plates:"), pair(columnSplice, csTfo, csTfi));
    csRow(csCovers, QString(), csInner);
    csRow(csCovers, tr("Web: rows along the column / lines each side:"), pair(columnSplice, csWebRows, csWebLines));
    csRow(csCovers, tr("Web: pitch along / across:"), pair(columnSplice, csWp1, csWp2));
    csRow(csCovers, tr("Web: end distance / plate edge:"), pair(columnSplice, csWe1, csWe2));
    csRow(csCovers, tr("Thickness of the two web plates:"), csTwp);
    csRow(csPlates, tr("End plates along the web / across:"), pair(columnSplice, csLp, csBp));
    csRow(csPlates, tr("Thickness of each end plate:"), csTp);
    csRow(csPlates, tr("Four bolts:"), csWhere);
    csRow(csPlates, tr("From the flange's face / gauge across:"), pair(columnSplice, csEa, csW));
    csRow(csPlates, tr("Weld throats, flange / web:"), pair(columnSplice, csAf, csAw));
    csForm->addRow(tr("Axial force (+ compression):"), csAxial);
    csForm->addRow(tr("Moment, strong / weak axis:"), pair(columnSplice, csMy, csMz));
    csForm->addRow(tr("Shear along the web / across it:"), pair(columnSplice, csVz, csVy));
    auto *csLength = csSpin(0.0, 50000.0, 4000.0), *csAbove = csSpin(0.0, 50000.0, 500.0);
    csLength->setSpecialValueText(tr("buckling not counted"));
    csLength->setToolTip(tr("The moments the column's own buckling brings to the splice; the column is held at both floors"));
    csForm->addRow(tr("Column between the floors / splice above the lower one:"), pair(columnSplice, csLength, csAbove));
    auto* csTake = new QPushButton(tr("Take the column from the Column tab"), columnSplice);
    csTake->setToolTip(tr("Its size, steel, length, force and the whole moments at the floor: over the beams when it goes on there, else below them"));
    csTake->setAutoDefault(false);
    csForm->addRow(QString(), csTake);
    csForm->addRow(csResult);
    tabs->insertTab(tabs->indexOf(base), columnSplice, tr("Column splice"));

    // A portal frame's corner: the end plate with a haunch, on a column that ends there.
    auto* corner = new QWidget(tabs);
    auto* fcForm = new QFormLayout(corner);
    const auto fcSpin = [&](double low, double high, double value) { return spin(corner, low, high, value, QStringLiteral(" mm")); };
    const BeamPick fcBeam = beamPick(corner), fcCol = beamPick(corner);
    fcBeam.size->setCurrentText(QStringLiteral("360"));
    fcCol.kind->setCurrentIndex(2);  // HEB
    fcCol.size->setCurrentText(QStringLiteral("240"));
    auto *fcBeamGrade = grades(corner), *fcColGrade = grades(corner), *fcPlateGrade = grades(corner);
    auto* fcBolt = boltSizeBox(corner, QStringLiteral("M24"));
    auto* fcClass = boltClassBox(corner);
    auto *fcT = fcSpin(4.0, 100.0, 20.0), *fcB = fcSpin(50.0, 1000.0, 200.0), *fcW = fcSpin(20.0, 800.0, 110.0);
    auto* fcExtended = new QCheckBox(tr("A bolt row outside the pulled flange"), corner);
    fcExtended->setChecked(true);
    auto *fcX = fcSpin(5.0, 500.0, 50.0), *fcEx = fcSpin(5.0, 500.0, 45.0), *fcD1 = fcSpin(5.0, 500.0, 50.0), *fcP = fcSpin(10.0, 500.0, 80.0);
    auto *fcInner = new QSpinBox(corner), *fcShearRows = new QSpinBox(corner);
    for (QSpinBox* each : {fcInner, fcShearRows}) each->setRange(0, 10);
    fcInner->setValue(3);
    fcShearRows->setValue(2);
    auto *fcDepth = fcSpin(0.0, 3000.0, 350.0), *fcLength = fcSpin(50.0, 10000.0, 1000.0);
    auto *fcTf = fcSpin(0.0, 60.0, 14.0), *fcTw = fcSpin(0.0, 60.0, 10.0);
    for (QDoubleSpinBox* each : {fcTf, fcTw}) each->setSpecialValueText(tr("as the beam"));
    fcDepth->setSpecialValueText(tr("no haunch"));
    auto* fcTip = new QCheckBox(tr("Stiffeners in the beam where the haunch ends"), corner);
    fcTip->setChecked(true);
    auto* fcSlope = spin(corner, -30.0, 45.0, 6.0, QStringLiteral("°"));
    auto *fcTop = fcSpin(0.0, 5000.0, 95.0), *fcCap = fcSpin(0.0, 60.0, 15.0);
    fcTop->setSpecialValueText(tr("the column runs on"));
    fcCap->setSpecialValueText(tr("no plate"));
    auto* fcStiffeners = new QCheckBox(tr("Stiffeners level with the beam's flanges"), corner);
    auto* fcWebPlate = new QCheckBox(tr("A web plate"), corner);
    fcStiffeners->setChecked(true);
    auto* fcDiagonal = fcSpin(0.0, 60.0, 0.0);
    fcDiagonal->setSpecialValueText(tr("none"));
    fcWebPlate->setChecked(true);
    auto *fcTs = fcSpin(0.0, 60.0, 12.0), *fcAs = fcSpin(2.0, 30.0, 5.0), *fcAf = fcSpin(2.0, 40.0, 8.0), *fcAw = fcSpin(2.0, 40.0, 5.0);
    fcTs->setSpecialValueText(tr("as the beam"));
    auto *fcMoment = spin(corner, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m")), *fcShear = spin(corner, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* fcAxial = spin(corner, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto *fcMomentUp = spin(corner, 0.0, 100000.0, 0.0, QStringLiteral(" kN·m")), *fcShearUp = spin(corner, 0.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* fcAxialUp = spin(corner, -100000.0, 100000.0, 0.0, QStringLiteral(" kN"));
    auto* fcWhere = new QComboBox(corner);
    fcWhere->addItem(tr("At the eaves: a beam on a column"));
    fcWhere->addItem(tr("At the ridge: two beams plate to plate"));
    auto* fcResult = resultLabel(corner);
    fcForm->addRow(tr("Where in the frame:"), fcWhere);
    fcForm->addRow(tr("Beam:"), pair(corner, pair(corner, fcBeam.kind, fcBeam.size), fcBeamGrade));
    auto* fcColRow = pair(corner, pair(corner, fcCol.kind, fcCol.size), fcColGrade);
    fcForm->addRow(tr("Column / steel:"), fcColRow);
    fcForm->addRow(tr("Bolt and class:"), pair(corner, fcBolt, fcClass));
    fcForm->addRow(tr("Plate thickness / width / steel:"), pair(corner, pair(corner, fcT, fcB), fcPlateGrade));
    fcForm->addRow(tr("Gauge w (across):"), pair(corner, fcW, fcExtended));
    fcForm->addRow(tr("That row from the flange / to the plate's edge:"), pair(corner, fcX, fcEx));
    fcForm->addRow(tr("Rows inside the pulled flange / at the other one:"), pair(corner, fcInner, fcShearRows));
    fcForm->addRow(tr("First row from the flange / pitch:"), pair(corner, fcD1, fcP));
    fcForm->addRow(tr("Haunch: depth at the plate / length:"), pair(corner, fcDepth, fcLength));
    fcForm->addRow(tr("Haunch: flange / web thickness:"), pair(corner, fcTf, fcTw));
    fcForm->addRow(tr("The roof's slope:"), pair(corner, fcSlope, fcTip));
    auto *fcEndRow = pair(corner, fcTop, fcCap), *fcStiffRow = pair(corner, fcStiffeners, fcWebPlate);
    fcForm->addRow(tr("Column's end over the beam's top / plate on it:"), fcEndRow);
    fcForm->addRow(QString(), fcStiffRow);
    fcForm->addRow(tr("Diagonal stiffeners in the web panel:"), fcDiagonal);
    fcForm->addRow(tr("Stiffeners' thickness / their welds' throat:"), pair(corner, fcTs, fcAs));
    fcForm->addRow(tr("Weld throats, flange / web:"), pair(corner, fcAf, fcAw));
    auto *fcMomentName = new QLabel(corner), *fcMomentUpName = new QLabel(corner);
    fcForm->addRow(fcMomentName, pair(corner, fcMoment, pair(corner, fcShear, fcAxial)));
    fcForm->addRow(fcMomentUpName, pair(corner, fcMomentUp, pair(corner, fcShearUp, fcAxialUp)));
    fcForm->addRow(fcResult);
    tabs->insertTab(tabs->indexOf(endPlate) + 1, corner, tr("Frame corner / ridge"));
    tabs->setMinimumWidth(tabs->tabBar()->sizeHint().width() + 12);  // every tab in sight, in any language
    // A page taller than the screen scrolls; the buttons stay in sight.
    for (int i = 0; i < tabs->count(); ++i) {
        QWidget* page = tabs->widget(i);
        const QString title = tabs->tabText(i);
        tabs->removeTab(i);
        auto* scroll = new QScrollArea(tabs);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        scroll->setWidgetResizable(true);
        scroll->setWidget(page);
        tabs->insertTab(i, scroll, title);
    }
    tabs->setCurrentIndex(0);
    auto* wheel = new WheelScrolls(&dialog);
    for (QWidget* field : tabs->findChildren<QWidget*>()) {
        if (qobject_cast<QAbstractSpinBox*>(field) == nullptr && qobject_cast<QComboBox*>(field) == nullptr) continue;
        field->setFocusPolicy(Qt::StrongFocus);
        field->installEventFilter(wheel);
    }
    const auto shownPage = [tabs] { return static_cast<QScrollArea*>(tabs->currentWidget())->widget(); };

    // What the tabs hold, for the 3D model.
    core::BoltedJoint lastBolts;
    core::FilletWeld lastWeld;
    core::EndPlateJoint lastEnd, lastCorner;
    core::FinPlateJoint lastFin;
    core::CleatJoint lastCleats;
    core::HeaderPlateJoint lastHeader;
    core::BraceJoint lastBrace;
    core::BeamSplice lastSplice;
    core::ColumnBase lastBase;
    core::ColumnUnderBeams lastColumn;
    core::ColumnSplice lastColumnSplice;
    QWidget* lastPinned = finPlate;  // the tab the column's page takes its beam from
    auto* model = new QPushButton(Icons::get("cube"), tr("Create 3D Model and Drawing..."), &dialog);
    model->setToolTip(tr("Writes the plates with their holes, the beams, the bolts and the welds as parts and an assembly, and their drawing"));
    auto* report = new QPushButton(Icons::get("file-export"), tr("Calculation (PDF)..."), &dialog);
    report->setToolTip(tr("Writes what was given, worked out and checked, with the clauses, as a PDF"));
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
        core::EndPlateJoint ep;
        ep.beamKind = static_cast<core::ToolboxKind>(epBeam.kind->currentData().toInt());
        ep.beamSize = epBeam.size->currentText().toStdString();
        ep.beamGrade = epBeamGrade->currentText().toStdString();
        ep.plateGrade = epPlateGrade->currentText().toStdString();
        ep.size = epBolt->currentText().toStdString();
        ep.boltClass = epClass->currentText().toStdString();
        ep.tp = epT->value();
        ep.bp = epB->value();
        ep.w = epW->value();
        ep.af = epAf->value();
        ep.aw = epAw->value();
        ep.extended = epExtended->isChecked();
        ep.x = epX->value();
        ep.ex = epEx->value();
        ep.innerRows = epInner->value();
        ep.shearRows = epShearRows->value();
        ep.d1 = epD1->value();
        ep.p = epP->value();
        ep.moment = epMoment->value();
        ep.shear = epShear->value();
        ep.column = epColumn->isChecked();
        ep.columnKind = static_cast<core::ToolboxKind>(epCol.kind->currentData().toInt());
        ep.columnSize = epCol.size->currentText().toStdString();
        ep.columnGrade = epColGrade->currentText().toStdString();
        ep.beta = epBeta->currentData().toDouble();
        ep.sigmaCom = epSigma->value();
        ep.stiffeners = epStiffeners->isChecked();
        ep.webPlate = epWebPlate->isChecked();
        ep.as = epAs->value();
        epAs->setEnabled(ep.column && ep.stiffeners);
        ep.beamLength = epLength->value();
        ep.braced = epFrame->currentIndex() == 1;
        for (QWidget* field : {static_cast<QWidget*>(epCol.kind), static_cast<QWidget*>(epCol.size), static_cast<QWidget*>(epColGrade),
                               static_cast<QWidget*>(epBeta), static_cast<QWidget*>(epSigma),
                               static_cast<QWidget*>(epStiffeners), static_cast<QWidget*>(epWebPlate)})
            field->setEnabled(ep.column);
        epX->setEnabled(ep.extended);
        epEx->setEnabled(ep.extended);
        epP->setEnabled(ep.innerRows > 1);
        if (const auto c = core::checkEndPlate(ep)) {
            QStringList lines;
            lines << tr("α (Figure 6.11) %1; the compression flange Fc,Rd %2 kN").arg(c->alpha, 0, 'f', 2).arg(c->FcfbRd, 0, 'f', 1);
            if (ep.column)
                lines << tr("Column: web panel Vwp,Rd %1 kN, web in compression Fc,wc,Rd %2 kN (beff %3 mm, ω %4, ρ %5)")
                             .arg(c->VwpRd, 0, 'f', 1).arg(c->FcwcRd, 0, 'f', 1).arg(c->beffCwc, 0, 'f', 0)
                             .arg(c->omegaC, 0, 'f', 3).arg(c->rhoC, 0, 'f', 3);
            int number = 1;
            for (const core::EndPlateRow& row : c->rows) {
                lines << tr("Row %1: h %2 mm, alone %3 kN, carries %4 kN (%5)")
                             .arg(number++).arg(row.h, 0, 'f', 0).arg(row.alone, 0, 'f', 1).arg(row.Ft, 0, 'f', 1)
                             .arg(limitText(row));
            }
            lines << tr("Mj,Rd %1 kN·m, Vj,Rd %2 kN").arg(c->MjRd, 0, 'f', 1).arg(c->VRd, 0, 'f', 1);
            lines << tr("Stiffness Sj,ini %1 kN·m/rad (zeq %2 mm), at the moment Sj %3 kN·m/rad")
                         .arg(c->SjIni, 0, 'f', 0).arg(c->zeq, 0, 'f', 0).arg(c->Sj, 0, 'f', 0);
            if (!c->stiffnessClass.empty())
                lines << tr("By stiffness %1 (rigid over %2, pinned under %3 kN·m/rad)")
                             .arg(classText(c->stiffnessClass)).arg(c->rigidLimit, 0, 'f', 0).arg(c->pinnedLimit, 0, 'f', 0);
            lines << tr("By strength %1 (Mpl,Rd %2 kN·m)").arg(classText(c->strengthClass)).arg(c->MplRd, 0, 'f', 1);
            const auto& w = c->welds;
            lines << tr("Flange welds: %1 kN across, %2 kN at the moment, %3 kN at Mj,Rd%4")
                         .arg(w.flangeRd, 0, 'f', 1).arg(w.flangeEd, 0, 'f', 1).arg(w.flangeAtMj, 0, 'f', 1)
                         .arg(w.flangeFullStrength ? tr(" (full strength)") : QString());
            lines << tr("Web welds: %1 N/mm² at the moment, %2 at Mj,Rd, limit %3 N/mm²")
                         .arg(w.webStress, 0, 'f', 0).arg(w.webStressAtMj, 0, 'f', 0).arg(w.fuw, 0, 'f', 0);
            if (w.stiffenerRd > 0.0)
                lines << tr("Stiffener welds: %1 kN, at the moment %2 kN, at Mj,Rd %3 kN")
                             .arg(w.stiffenerRd, 0, 'f', 1).arg(w.stiffenerForce, 0, 'f', 1).arg(w.stiffenerForceAtMj, 0, 'f', 1);
            lines << tr("Use: moment %1, shear %2, welds %3 (at Mj,Rd %4)")
                         .arg(percent(c->useMoment), percent(c->useShear), percent(w.use), percent(w.useAtMj));
            epResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->worst, c->notes));
        } else {
            epResult->setText(tr("No room for the bolts: the gauge, the plate or the distances do not fit the beam."));
        }
        core::EndPlateJoint fc;
        fc.beamKind = static_cast<core::ToolboxKind>(fcBeam.kind->currentData().toInt());
        fc.beamSize = fcBeam.size->currentText().toStdString();
        fc.beamGrade = fcBeamGrade->currentText().toStdString();
        fc.column = true;
        fc.columnKind = static_cast<core::ToolboxKind>(fcCol.kind->currentData().toInt());
        fc.columnSize = fcCol.size->currentText().toStdString();
        fc.columnGrade = fcColGrade->currentText().toStdString();
        fc.plateGrade = fcPlateGrade->currentText().toStdString();
        fc.size = fcBolt->currentText().toStdString();
        fc.boltClass = fcClass->currentText().toStdString();
        fc.tp = fcT->value();
        fc.bp = fcB->value();
        fc.w = fcW->value();
        fc.extended = fcExtended->isChecked();
        fc.x = fcX->value();
        fc.ex = fcEx->value();
        fc.innerRows = fcInner->value();
        fc.shearRows = fcShearRows->value();
        fc.d1 = fcD1->value();
        fc.p = fcP->value();
        fc.haunchDepth = fcDepth->value();
        fc.haunchLength = fcLength->value();
        fc.haunchTf = fcTf->value();
        fc.haunchTw = fcTw->value();
        fc.tipStiffeners = fcTip->isChecked();
        fc.slope = fcSlope->value();
        fc.columnTop = fcTop->value();
        fc.cap = fcCap->value();
        fc.stiffeners = fcStiffeners->isChecked();
        fc.webPlate = fcWebPlate->isChecked();
        fc.diagonal = fcDiagonal->value();
        fc.ts = fcTs->value();
        fc.as = fcAs->value();
        fc.af = fcAf->value();
        fc.aw = fcAw->value();
        fc.moment = fcMoment->value();
        fc.shear = fcShear->value();
        fc.axial = fcAxial->value();
        fc.momentUp = fcMomentUp->value();
        fc.shearUp = fcShearUp->value();
        fc.axialUp = fcAxialUp->value();
        fc.ridge = fcWhere->currentIndex() == 1;
        for (QWidget* row : {fcColRow, fcEndRow, fcStiffRow, static_cast<QWidget*>(fcDiagonal)}) fcForm->setRowVisible(row, !fc.ridge);
        const QString pullsTop = tr("Moment that pulls the top / shear / axial force (+ compression):");
        const QString pullsBottom = tr("Moment that pulls the bottom / shear / axial force (+ compression):");
        fcMomentName->setText(fc.ridge ? pullsBottom : pullsTop);
        fcMomentUpName->setText(tr("Wind:") + QLatin1Char(' ') + (fc.ridge ? pullsTop : pullsBottom));
        for (QWidget* field : std::initializer_list<QWidget*>{fcLength, fcTf, fcTw, fcTip}) field->setEnabled(fc.haunchDepth > 0.0);
        fcX->setEnabled(fc.extended);
        fcEx->setEnabled(fc.extended);
        fcCap->setEnabled(fc.columnTop > 0.0);
        fcAs->setEnabled(fc.stiffeners && !fc.ridge);
        fcTs->setEnabled((fc.stiffeners && !fc.ridge) || (fc.tipStiffeners && fc.haunchDepth > 0.0));
        const auto cornered = core::checkEndPlate(fc);
        if (cornered) {
            const auto& c = *cornered;
            QStringList lines;
            const auto told = [&](const core::EndPlateCheck& one, const QString& of) {
                QStringList shares;
                for (const core::EndPlateRow& row : one.rows) shares << QStringLiteral("%1 kN (%2)").arg(row.Ft, 0, 'f', 0).arg(limitText(row));
                lines << of + (one.pullsTop ? tr("Bolt rows from the top: %1") : tr("Bolt rows from the bottom: %1")).arg(shares.join(QStringLiteral("; ")));
                lines << of + tr("Mj,Rd %1 kN·m, Vj,Rd %2 kN").arg(one.MjRd, 0, 'f', 1).arg(one.VRd, 0, 'f', 1);
                if (!fc.ridge)
                    lines << of + tr("Column: web panel Vwp,Rd %1 kN, web in compression Fc,wc,Rd %2 kN (beff %3 mm, ω %4, ρ %5)")
                                 .arg(one.VwpRd, 0, 'f', 1).arg(one.FcwcRd, 0, 'f', 1).arg(one.beffCwc, 0, 'f', 0).arg(one.omegaC, 0, 'f', 3).arg(one.rhoC, 0, 'f', 3);
                if (fc.haunchDepth > 0.0) {
                    lines << of + tr("Where the haunch ends: %1 kN across the beam's web, it carries %2 kN; the haunch's welds %3 of %4 kN")
                                 .arg(one.tipForce, 0, 'f', 1).arg(one.tipRd, 0, 'f', 1).arg(one.haunchWeldForce, 0, 'f', 1).arg(one.haunchWeldRd, 0, 'f', 1);
                    lines << of + tr("Use: moment %1, shear %2, compression %3, haunch's end %4, welds %5")
                                 .arg(percent(one.useMoment), percent(one.useShear), percent(one.useCompression), percent(one.useTip), percent(std::max(one.welds.use, one.useHaunchWeld)));
                } else {
                    lines << of + tr("Use: moment %1, shear %2, compression %3, welds %4")
                                 .arg(percent(one.useMoment), percent(one.useShear), percent(one.useCompression), percent(one.welds.use));
                }
            };
            told(c, QString());
            if (!c.turned.empty()) told(c.turned.front(), tr("Wind:") + QLatin1Char(' '));
            fcResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c.worst, c.notes));
        } else {
            fcResult->setText(tr("No room for the bolts: the gauge, the plate or the distances do not fit the beam."));
        }
        core::FinPlateJoint fp;
        fp.beamKind = static_cast<core::ToolboxKind>(fpBeam.kind->currentData().toInt());
        fp.beamSize = fpBeam.size->currentText().toStdString();
        fp.beamGrade = fpBeamGrade->currentText().toStdString();
        fp.plateGrade = fpPlateGrade->currentText().toStdString();
        fp.size = fpBolt->currentText().toStdString();
        fp.boltClass = fpClass->currentText().toStdString();
        fp.bolts = fpCount->value();
        fp.p1 = fpP1->value();
        fp.e1 = fpE1->value();
        fp.e2 = fpE2->value();
        fp.tp = fpT->value();
        fp.a = fpA->value();
        fp.z = fpZ->value();
        fp.e2b = fpE2b->value();
        fp.shear = fpShear->value();
        fp.axial = fpAxial->value();
        takeSupport(fpOn, fp.column, fp.columnKind, fp.columnSize, fp.columnGrade, fp.girder);
        // The two ways along the beam, and what the forces given come to.
        const auto alongLines = [&](QStringList& lines, const core::AlongCheck& along, double use, const std::string& decides) {
            lines << tr("Along the beam: pulled %1 kN (%2), pushed %3 kN (%4)")
                         .arg(along.pull, 0, 'f', 1).arg(finGoverns(along.governsPull)).arg(along.push, 0, 'f', 1).arg(finGoverns(along.governsPush));
            lines << tr("Use %1").arg(percent(use)) + QStringLiteral(": ") + finGoverns(decides);
        };
        fpP1->setEnabled(fp.bolts > 1);
        if (const auto c = core::checkFinPlate(fp)) {
            QStringList lines;
            lines << tr("Bolts %1, bearing on the plate %2 / on the web %3 kN")
                         .arg(c->boltGroup, 0, 'f', 1).arg(c->plateBearing, 0, 'f', 1).arg(c->webBearing, 0, 'f', 1);
            lines << tr("Plate: shear %1 kN, block tearing %2 kN, bending %3")
                         .arg(c->plateShear, 0, 'f', 1).arg(c->blockTearing, 0, 'f', 1)
                         .arg(c->plateBending > 0.0 ? QString::number(c->plateBending, 'f', 1) + QStringLiteral(" kN") : tr("not needed"));
            girderLine(lines, c->girder);
            lines << tr("Web in shear %1, welds %2 kN").arg(c->webShear, 0, 'f', 1).arg(c->welds, 0, 'f', 1);
            lines << tr("VRd %1 kN: %2").arg(c->VRd, 0, 'f', 1).arg(finGoverns(c->governs));
            alongLines(lines, c->along, c->use, c->decides);
            fpResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        }
        core::CleatJoint wa;
        wa.beamKind = static_cast<core::ToolboxKind>(waBeam.kind->currentData().toInt());
        wa.beamSize = waBeam.size->currentText().toStdString();
        wa.beamGrade = waBeamGrade->currentText().toStdString();
        wa.angleKind = static_cast<core::ToolboxKind>(waAngle.kind->currentData().toInt());
        wa.angleSize = waAngle.size->currentText().toStdString();
        wa.angleGrade = waAngleGrade->currentText().toStdString();
        wa.longOnBeam = waLong->isChecked();
        wa.size = waBolt->currentText().toStdString();
        wa.boltClass = waClass->currentText().toStdString();
        wa.bolts = waCount->value();
        wa.p1 = waP1->value();
        wa.e1 = waE1->value();
        wa.z = waZ->value();
        wa.g = waG->value();
        wa.gap = waGap->value();
        takeSupport(waOn, wa.column, wa.columnKind, wa.columnSize, wa.columnGrade, wa.girder);
        wa.shear = waShear->value();
        wa.axial = waAxial->value();
        waLong->setEnabled(wa.angleKind == core::ToolboxKind::UnequalAngle);
        waP1->setEnabled(wa.bolts > 1);
        if (const auto c = core::checkCleats(wa)) {
            QStringList lines;
            lines << tr("Angles %1 mm long; bolts on the web %2 kN, on the support %3 kN")
                         .arg(c->length, 0, 'f', 0).arg(c->webBolts, 0, 'f', 1).arg(c->supportBolts, 0, 'f', 1);
            lines << tr("Bearing: web %1, angles at the web %2 / at the support %3, column %4 kN")
                         .arg(c->webBearing, 0, 'f', 1).arg(c->angleBearingWeb, 0, 'f', 1).arg(c->angleBearingSupport, 0, 'f', 1)
                         .arg(wa.column ? QString::number(c->columnBearing, 'f', 1) : QStringLiteral("-"));
            lines << tr("Angles: shear %1 kN, block tearing %2 kN, bending %3")
                         .arg(c->angleShear, 0, 'f', 1).arg(c->blockTearing, 0, 'f', 1)
                         .arg(c->angleBending > 0.0 ? QString::number(c->angleBending, 'f', 1) + QStringLiteral(" kN") : tr("not needed"));
            girderLine(lines, c->girder);
            lines << tr("Web in shear %1 kN").arg(c->webShear, 0, 'f', 1);
            lines << tr("VRd %1 kN: %2").arg(c->VRd, 0, 'f', 1).arg(finGoverns(c->governs));
            alongLines(lines, c->along, c->use, c->decides);
            waResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        } else {
            waResult->setText(tr("No room for the bolts: they are off a leg of the angle, the beam's end or the column's flange."));
        }
        core::HeaderPlateJoint hp;
        hp.beamKind = static_cast<core::ToolboxKind>(hpBeam.kind->currentData().toInt());
        hp.beamSize = hpBeam.size->currentText().toStdString();
        hp.beamGrade = hpBeamGrade->currentText().toStdString();
        hp.plateGrade = hpGrade->currentText().toStdString();
        hp.tp = hpTp->value();
        hp.size = hpBolt->currentText().toStdString();
        hp.boltClass = hpClass->currentText().toStdString();
        hp.bolts = hpCount->value();
        hp.p1 = hpP1->value();
        hp.w = hpW->value();
        hp.e1 = hpE1->value();
        hp.e2 = hpE2->value();
        hp.a = hpA->value();
        takeSupport(hpOn, hp.column, hp.columnKind, hp.columnSize, hp.columnGrade, hp.girder);
        hp.shear = hpShear->value();
        hp.axial = hpAxial->value();
        hpP1->setEnabled(hp.bolts > 1);
        if (const auto c = core::checkHeaderPlate(hp)) {
            const auto kn = [](double value) { return QString::number(value, 'f', 1); };
            QStringList lines;
            lines << tr("Plate %1 x %2 x %3 mm; bolts in shear %4 kN").arg(c->width, 0, 'f', 0).arg(c->height, 0, 'f', 0).arg(hp.tp, 0, 'g', 4).arg(kn(c->supportBolts));
            lines << tr("Bearing: plate %1, column %2 kN").arg(kn(c->plateBearing), hp.column ? kn(c->columnBearing) : QStringLiteral("-"));
            lines << tr("Plate: shear %1 kN, block tearing %2 kN, bending %3")
                         .arg(kn(c->plateShear), kn(c->blockTearing), c->plateBending > 0.0 ? kn(c->plateBending) + QStringLiteral(" kN") : tr("not needed"));
            girderLine(lines, c->girder);
            lines << tr("Web in shear %1, welds %2 kN").arg(kn(c->webShear), kn(c->welds));
            lines << tr("VRd %1 kN: %2").arg(c->VRd, 0, 'f', 1).arg(finGoverns(c->governs));
            alongLines(lines, c->along, c->use, c->decides);
            hpResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        } else {
            hpResult->setText(tr("No room for the bolts: they are off the plate or the column's flange, or on the beam's web."));
        }
        core::BraceJoint br;
        br.braceKind = static_cast<core::ToolboxKind>(brBrace.kind->currentData().toInt());
        br.braceSize = brBrace.size->currentText().toStdString();
        br.braceGrade = brGrade->currentText().toStdString();
        const bool ofAngles = br.braceKind == core::ToolboxKind::EqualAngle || br.braceKind == core::ToolboxKind::UnequalAngle;
        br.two = brTwo->isChecked();
        br.longOnGusset = brLong->isChecked();
        br.angle = brAngle->value();
        br.size = brBolt->currentText().toStdString();
        br.boltClass = brClass->currentText().toStdString();
        br.rows = brRows->value();
        br.columns = ofAngles ? 1 : brColumns->value();
        br.p1 = brP1->value();
        br.p2 = brP2->value();
        br.e1 = brE1->value();
        br.e2 = brE2->value();
        br.g = brG->value();
        br.tg = brTg->value();
        br.a = brA->value();
        br.gussetGrade = brGussetGrade->currentText().toStdString();
        br.tt = brTt->value();
        br.at = brAt->value();
        br.slot = brSlot->value();
        br.support = static_cast<core::BraceSupport>(brSupport->currentIndex());
        br.columnKind = static_cast<core::ToolboxKind>(brCol.kind->currentData().toInt());
        br.columnSize = brCol.size->currentText().toStdString();
        br.columnGrade = brColGrade->currentText().toStdString();
        br.beamKind = static_cast<core::ToolboxKind>(brBeam.kind->currentData().toInt());
        br.beamSize = brBeam.size->currentText().toStdString();
        br.beamGrade = brBeamGrade->currentText().toStdString();
        br.force = brForce->value();
        br.length = brLength->value();
        br.lengthFactor = brFactor->value();
        br.packs = brPacks->value();
        br.cross = brCross->isChecked();
        br.bay = brBay->value();
        br.storey = brStorey->value();
        br.otherForce = brOther->value();
        if (br.cross) {
            br.two = false;
            br.support = core::BraceSupport::Corner;
            // What the bay says, shown in the fields it takes the place of.
            const core::BraceJoint whole = core::braceInBay(br);
            for (const auto& [box, value] : {std::pair{brAngle, whole.angle}, std::pair{brLength, whole.length}}) {
                const QSignalBlocker quiet(box);
                box->setValue(value);
            }
        }
        if (brBeamJoint->currentIndex() == 1) br.finPlate = fp;
        if (brBeamJoint->currentIndex() == 2) br.cleats = wa;
        if (brBeamJoint->currentIndex() == 3) br.headerPlate = hp;
        brBeamJoint->setEnabled(br.support == core::BraceSupport::Corner);
        for (QWidget* field : {brBay, brStorey, brOther}) field->setEnabled(br.cross);
        for (QWidget* field : std::initializer_list<QWidget*>{brAngle, brLength, brSupport}) field->setEnabled(!br.cross);
        brFactor->setEnabled(br.length > 0.0 || br.cross);
        brPacks->setEnabled(br.length > 0.0 && ofAngles && br.two);
        for (QWidget* field : std::initializer_list<QWidget*>{brTwo, brG}) field->setEnabled(ofAngles && !(field == brTwo && br.cross));
        brLong->setEnabled(br.braceKind == core::ToolboxKind::UnequalAngle);
        for (QWidget* field : std::initializer_list<QWidget*>{brColumns, brTt, brAt, brSlot}) field->setEnabled(!ofAngles);
        brP1->setEnabled(br.rows > 1);
        brP2->setEnabled(br.columns > 1);
        for (QWidget* field : {brCol.kind, brCol.size, brColGrade}) field->setEnabled(br.support != core::BraceSupport::Unknown);
        for (QWidget* field : {brBeam.kind, brBeam.size, brBeamGrade}) field->setEnabled(br.support == core::BraceSupport::Corner);
        if (const auto c = core::checkBrace(br)) {
            const auto kn = [](double value) { return QString::number(value, 'f', 1); };
            const bool corner = br.support == core::BraceSupport::Corner;
            QStringList lines;
            lines << tr("Bolts %1 kN; bearing: brace %2, gusset %3 kN").arg(kn(c->bolts), kn(c->braceBearing), kn(c->gussetBearing));
            lines << tr("Brace: gross %1, net %2, block tearing %3 kN").arg(kn(c->braceGross), kn(c->braceNet), kn(c->braceBlock));
            if (c->at.tube)
                lines << tr("Tongue %1 mm wide, welds %2 mm: section %3, buckling %4, welds %5, tube's walls %6 kN")
                             .arg(c->at.tongueWidth, 0, 'f', 0).arg(c->at.slot, 0, 'f', 0)
                             .arg(kn(c->tongueSection), kn(c->tongueBuckling), kn(c->tongueWelds), kn(c->tubeWalls));
            lines << tr("Gusset: section %1, block tearing %2, buckling %3 kN").arg(kn(c->gussetSection), kn(c->gussetBlock), kn(c->gussetBuckling));
            lines << (corner ? tr("Welds: to the column %1, to the beam %2 kN").arg(kn(c->columnWelds), kn(c->beamWelds))
                             : tr("Welds %1 kN, column's web %2").arg(kn(c->columnWelds), c->columnWeb > 0.0 ? kn(c->columnWeb) + QStringLiteral(" kN") : QStringLiteral("-")));
            if (c->member > 0.0)
                lines << tr("Brace in buckling: slenderness %1, reduction %2, Nb,Rd %3 kN")
                             .arg(c->memberSlenderness, 0, 'f', 2).arg(c->memberChi, 0, 'f', 2).arg(kn(c->member));
            if (br.cross) {
                lines << tr("Buckling lengths: in the plane %1, out of it %2 mm").arg(c->lengthIn, 0, 'f', 0).arg(c->lengthOut, 0, 'f', 0);
                lines << (c->centrePlate > 0.0
                              ? tr("Crossing: tube %1 (pushed %2), centre plate %3, its buckling %4 kN")
                                    .arg(kn(c->crossing), kn(c->crossingPushed), kn(c->centrePlate), kn(c->centreBuckling))
                              : tr("Crossing: the angle at its bolt %1 kN").arg(kn(c->crossing)));
            }
            if (c->beamJoint > 0.0)
                lines << (c->beamAxial == 0.0
                              ? tr("Beam to the column: VRd %1 kN for %2 kN: %3").arg(kn(c->beamJoint), kn(c->beamShear), finGoverns(c->governsBeam))
                              : tr("Beam to the column: use %1 with the shear %2 and %3 kN along the beam: %4")
                                    .arg(percent(c->beamJointUse), kn(c->beamShear), kn(c->beamAxial), finGoverns(c->governsBeam)));
            lines << tr("Tension NRd %1 kN: %2").arg(kn(c->tension), finGoverns(c->governsTension));
            lines << tr("Compression NRd %1 kN: %2").arg(kn(c->compression), finGoverns(c->governsCompression));
            lines << tr("Use %1").arg(percent(c->use));
            brResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        } else {
            brResult->setText(tr("No room: the bolts are off the brace or the gusset, or the brace is too steep or too flat for a corner."));
        }
        core::BeamSplice bs;
        bs.beamKind = static_cast<core::ToolboxKind>(bsBeam.kind->currentData().toInt());
        bs.beamSize = bsBeam.size->currentText().toStdString();
        bs.beamGrade = bsBeamGrade->currentText().toStdString();
        bs.plateGrade = bsPlateGrade->currentText().toStdString();
        bs.size = bsBolt->currentText().toStdString();
        bs.boltClass = bsClass->currentText().toStdString();
        bs.flangeRows = bsFlangeRows->value();
        bs.fp1 = bsFp1->value();
        bs.fe1 = bsFe1->value();
        bs.wf = bsWf->value();
        bs.tfo = bsTfo->value();
        bs.innerPlates = bsInner->isChecked();
        bs.tfi = bsTfi->value();
        bs.webRows = bsWebRows->value();
        bs.webColumns = bsWebColumns->value();
        bs.wp1 = bsWp1->value();
        bs.wp2 = bsWp2->value();
        bs.we1 = bsWe1->value();
        bs.we2 = bsWe2->value();
        bs.twp = bsTwp->value();
        bs.gap = bsGap->value();
        bs.moment = bsMoment->value();
        bs.shear = bsShear->value();
        bs.axial = bsAxial->value();
        bsTfi->setEnabled(bs.innerPlates);
        bsWp2->setEnabled(bs.webColumns > 1);
        if (const auto c = core::checkBeamSplice(bs)) {
            QStringList lines;
            lines << tr("Moment to the flanges %1, to the web %2 kN·m; flange force %3 kN")
                         .arg(c->Mf, 0, 'f', 1).arg(c->Mw, 0, 'f', 1).arg(c->Ff, 0, 'f', 1);
            lines << tr("Flange: bolts %1, plates %2, the beam's flange net %3 kN")
                         .arg(c->flangeBolts, 0, 'f', 1).arg(c->flangePlates, 0, 'f', 1).arg(c->flangeNet, 0, 'f', 1);
            lines << tr("Web: the worst bolt %1 of %2 kN (eccentricity %3 mm)")
                         .arg(c->webBoltForce, 0, 'f', 1).arg(c->webBoltRd, 0, 'f', 1).arg(c->ecc, 0, 'f', 0);
            lines << tr("Web plates %1 mm high: %2 of %3 N/mm², shear %4 kN")
                         .arg(c->webPlateHeight, 0, 'f', 0).arg(c->webPlateStress, 0, 'f', 0).arg(c->webPlateLimit, 0, 'f', 0)
                         .arg(c->webPlateShear, 0, 'f', 1);
            lines << tr("Use: flange %1, web %2").arg(percent(c->useFlange), percent(c->useWeb));
            bsResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->worst, c->notes));
        } else {
            bsResult->setText(tr("No room for the bolts: the gauge, the plate or the distances do not fit the beam."));
        }
        core::ColumnUnderBeams cu;
        cu.kind = static_cast<core::ToolboxKind>(cuCol.kind->currentData().toInt());
        cu.size = cuCol.size->currentText().toStdString();
        cu.grade = cuGrade->currentText().toStdString();
        cu.above = cuAbove->value();
        cu.flangeA = {cuFlangeA.shear->value(), cuFlangeA.off->value()};
        cu.flangeB = {cuFlangeB.shear->value(), cuFlangeB.off->value()};
        cu.webA = {cuWebA.shear->value(), cuWebA.off->value()};
        cu.webB = {cuWebB.shear->value(), cuWebB.off->value()};
        cu.momentY = cuMy->value();
        cu.momentZ = cuMz->value();
        cu.below = cuBelow->value();
        cu.over = cuOver->value();
        cu.factorY = cuFactorY->value();
        cu.factorZ = cuFactorZ->value();
        if (const auto c = core::checkColumnUnderBeams(cu)) {
            QStringList lines;
            lines << tr("At the floor: the beams bring %1 kN and turn the column with %2 kN·m about the strong axis, %3 kN·m about the weak one")
                         .arg(c->beams, 0, 'f', 1).arg(std::fabs(c->My), 0, 'f', 1).arg(std::fabs(c->Mz), 0, 'f', 1);
            const auto length = [&](const QString& name, const core::ColumnLength& one) {
                const auto& m = one.member;
                lines << tr("%1: N %2 kN, My %3, Mz %4 kN·m; class %5").arg(name).arg(one.N, 0, 'f', 1).arg(std::fabs(one.My), 0, 'f', 1).arg(std::fabs(one.Mz), 0, 'f', 1).arg(m.sectionClass);
                if (one.N > 0.0)
                    lines << tr("Buckling: Nb,Rd %1 kN about the strong axis (χ %2), %3 kN about the weak one (χ %4); Mb,Rd %5 kN·m")
                                 .arg(m.NbRdY, 0, 'f', 1).arg(m.chiY, 0, 'f', 3).arg(m.NbRdZ, 0, 'f', 1).arg(m.chiZ, 0, 'f', 3).arg(m.MbRd, 0, 'f', 1);
                lines << tr("Use: section %1, buckling with both moments %2").arg(percent(one.section)).arg(percent(m.worst));
            };
            length(tr("Below the beams"), c->below);
            if (c->over) length(tr("Over the beams"), *c->over);
            lines << tr("Use %1").arg(percent(c->use)) + QStringLiteral(": ") + finGoverns(c->decides);
            cuResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->use, c->notes));
        }
        core::ColumnSplice cs;
        cs.upperKind = static_cast<core::ToolboxKind>(csUp.kind->currentData().toInt());
        cs.upperSize = csUp.size->currentText().toStdString();
        cs.lowerKind = static_cast<core::ToolboxKind>(csLow.kind->currentData().toInt());
        cs.lowerSize = csLow.size->currentText().toStdString();
        cs.grade = csGrade->currentText().toStdString();
        cs.plateGrade = csPlateGrade->currentText().toStdString();
        cs.size = csBolt->currentText().toStdString();
        cs.boltClass = csClass->currentText().toStdString();
        cs.endPlates = csType->currentIndex() == 1;
        cs.contact = csEnds->currentIndex() == 0;
        cs.gap = csGap->value();
        cs.flangeRows = csFlangeRows->value();
        cs.fp1 = csFp1->value();
        cs.fe1 = csFe1->value();
        cs.wf = csWf->value();
        cs.tfo = csTfo->value();
        cs.innerPlates = csInner->isChecked();
        cs.tfi = csTfi->value();
        cs.webRows = csWebRows->value();
        cs.webLines = csWebLines->value();
        cs.wp1 = csWp1->value();
        cs.we1 = csWe1->value();
        cs.wp2 = csWp2->value();
        cs.we2 = csWe2->value();
        cs.twp = csTwp->value();
        cs.lp = csLp->value();
        cs.bp = csBp->value();
        cs.tp = csTp->value();
        cs.outside = csWhere->currentIndex() == 1;
        cs.ea = csEa->value();
        cs.w = csW->value();
        cs.af = csAf->value();
        cs.aw = csAw->value();
        cs.axial = csAxial->value();
        cs.momentY = csMy->value();
        cs.momentZ = csMz->value();
        cs.shearZ = csVz->value();
        cs.shearY = csVy->value();
        cs.length = csLength->value();
        cs.above = csAbove->value();
        csAbove->setEnabled(cs.length > 0.0);
        csGap->setEnabled(!cs.contact);
        csTfi->setEnabled(cs.innerPlates);
        for (QWidget* field : csCovers) csForm->setRowVisible(field, !cs.endPlates);
        for (QWidget* field : csPlates) csForm->setRowVisible(field, cs.endPlates);
        const auto spliced = core::checkColumnSplice(cs);
        if (spliced) {
            const auto& c = *spliced;
            QStringList lines;
            if (cs.endPlates) {
                lines << tr("Two bolts and the plate: m %1 mm, FT,Rd %2 kN; pulled with %3 kN").arg(c.m, 0, 'f', 1).arg(c.FtRd, 0, 'f', 1).arg(c.flangeForce, 0, 'f', 1);
            } else {
                if (cs.contact) lines << (c.pulled ? tr("A part of the section is pulled") : tr("The whole section stays pressed: the compression goes through the contact"));
                lines << tr("In the plates of a flange %1 kN; in the web's %2 kN and %3 kN·m").arg(c.flangeForce, 0, 'f', 1).arg(c.webForce, 0, 'f', 1).arg(c.webMoment, 0, 'f', 1);
                if (c.packFlange > 0.01 || c.packWeb > 0.01) lines << tr("Packs: %1 mm at the flanges, %2 mm at the web").arg(c.packFlange, 0, 'f', 1).arg(c.packWeb, 0, 'f', 2);
            }
            if (cs.length > 0.0 && c.growZ > 1.0)
                lines << tr("From the column's buckling: %1 kN·m with %2 kN about the strong axis, or %3 kN·m with %4 kN about the weak one; the given moments × %5 and × %6")
                             .arg(c.bowY, 0, 'f', 1).arg(c.bowShearZ, 0, 'f', 1).arg(c.bowZ, 0, 'f', 1).arg(c.bowShearY, 0, 'f', 1).arg(c.growY, 0, 'f', 2).arg(c.growZ, 0, 'f', 2);
            if (c.clash.empty()) {
                QStringList uses;
                for (const core::SpliceRow& row : c.rows) uses << finGoverns(row.name) + QStringLiteral(" ") + percent(row.use);
                if (!uses.isEmpty()) lines << uses.join(QStringLiteral("; "));
            }
            if (!c.decides.empty()) lines << tr("Use %1").arg(percent(c.use)) + QStringLiteral(": ") + finGoverns(c.decides);
            csResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c.use, c.notes));
        } else {
            csResult->setText(tr("No room for the bolts in the flange or in the web plates."));
        }
        core::ColumnBase cb;
        cb.columnKind = static_cast<core::ToolboxKind>(cbCol.kind->currentData().toInt());
        cb.columnSize = cbCol.size->currentText().toStdString();
        cb.columnGrade = cbColGrade->currentText().toStdString();
        cb.plateGrade = cbPlateGrade->currentText().toStdString();
        cb.lp = cbLp->value();
        cb.bp = cbBp->value();
        cb.tp = cbTp->value();
        cb.concrete = cbConcrete->currentText().toStdString();
        cb.alpha = cbAlpha->value();
        cb.grout = cbGrout->value();
        cb.anchor = cbAnchor->currentText().toStdString();
        cb.anchorClass = cbAnchorClass->currentText().toStdString();
        cb.outside = cbWhere->currentIndex() == 0;
        cb.ea = cbEa->value();
        cb.wa = cbWa->value();
        cb.af = cbAf->value();
        cb.aw = cbAw->value();
        cb.axial = cbAxial->value();
        cb.moment = cbMoment->value();
        cb.shear = cbShear->value();
        cb.columnLength = cbLength->value();
        cb.momentZ = cbMomentZ->value();
        cb.hef = cbHef->value();
        cb.cracked = cbCracked->isChecked();
        cb.cx = cbCx->value();
        cb.cy = cbCy->value();
        cb.foundation = cbDepth->value();
        if (const auto c = core::checkColumnBase(cb)) {
            QStringList lines;
            lines << tr("fjd %1 N/mm², c %2 mm; under a flange %3 x %4 mm: FC,Rd %5 kN; in compression alone %6 kN")
                         .arg(c->fjd, 0, 'f', 2).arg(c->c, 0, 'f', 1).arg(c->beff, 0, 'f', 0).arg(c->leff, 0, 'f', 0)
                         .arg(c->FcRd, 0, 'f', 1).arg(c->NjRd, 0, 'f', 1);
            lines << tr("Anchors' side: m %1, leff %2 mm, Lb %3 / Lb* %4 mm (%5): FT,Rd %6 kN")
                         .arg(c->m, 0, 'f', 1).arg(c->leffT, 0, 'f', 0).arg(c->Lb, 0, 'f', 0).arg(c->LbStar, 0, 'f', 0)
                         .arg(c->prying ? tr("prying") : tr("no prying")).arg(c->FtRd, 0, 'f', 1);
            lines << tr("%1: tension %2 kN, compression %3 kN; Mj,Rd %4 kN·m at this axial force")
                         .arg(baseState(c->state)).arg(c->Ft, 0, 'f', 1).arg(c->Fc, 0, 'f', 1).arg(c->MjRd, 0, 'f', 1);
            lines << tr("Shear: friction %1 + anchors %2 = %3 kN; flange welds %4 kN")
                         .arg(c->friction, 0, 'f', 1).arg(c->anchorsShear, 0, 'f', 1).arg(c->VRd, 0, 'f', 1).arg(c->weldRd, 0, 'f', 1);
            QString stiffness = tr("Stiffness Sj,ini %1 kN·m/rad").arg(c->SjIni, 0, 'f', 0);
            if (!c->stiffnessClass.empty())
                stiffness += tr(": %1 (rigid over %2)").arg(classText(c->stiffnessClass)).arg(c->rigidLimit, 0, 'f', 0);
            lines << stiffness;
            if (cb.momentZ > 0.0)
                lines << tr("Weak axis, %1: Mj,Rd,z %2 kN·m; both moments %3")
                             .arg(baseState(c->stateZ)).arg(c->MjRdZ, 0, 'f', 1).arg(percent(c->useBiaxial));
            const auto& a = c->anchorage;
            lines << tr("Anchors (EN 1992-4): steel %1, pull-out %2, cone %3 kN against %4 / %5 kN")
                         .arg(a.NRds, 0, 'f', 1).arg(a.NRdp, 0, 'f', 1).arg(a.NRdc, 0, 'f', 1).arg(a.NEd1, 0, 'f', 1).arg(a.NEdg, 0, 'f', 1);
            lines << tr("In shear: steel %1, pry-out %2, edge %3 kN against %4 kN; governs %5 (%6)")
                         .arg(a.VRds, 0, 'f', 1).arg(a.VRdcp, 0, 'f', 1)
                         .arg(a.VRdc > 0.0 ? QString::number(a.VRdc, 'f', 1) : tr("far"))
                         .arg(a.VEdg, 0, 'f', 1).arg(anchorGoverns(a.governs)).arg(percent(a.use));
            lines << tr("Use: tension %1, compression %2, shear %3, welds %4")
                         .arg(percent(c->useTension), percent(c->useCompression), percent(c->useShear), percent(c->useWeld));
            cbResult->setText(lines.join(QStringLiteral("<br>")) + QStringLiteral("<br>") + verdictOf(c->worst, c->notes));
        } else {
            cbResult->setText(tr("No room: the plate smaller than the column, or the anchors off the plate or on the column."));
        }
        lastBolts = joint;
        lastWeld = weld;
        lastEnd = ep;
        lastCorner = fc;
        lastFin = fp;
        lastCleats = wa;
        lastHeader = hp;
        lastBrace = br;
        lastSplice = bs;
        lastBase = cb;
        lastColumn = cu;
        lastColumnSplice = cs;
        QWidget* shown = shownPage();
        if (shown == finPlate || shown == cleats || shown == header) lastPinned = shown;
        const auto onColumn = [](const auto& j) { return j.column || (j.girder.on && j.girder.upright); };
        cuTake->setEnabled(lastPinned == finPlate ? onColumn(fp) : lastPinned == cleats ? onColumn(wa) : onColumn(hp));
        model->setEnabled((shown == endPlate && core::checkEndPlate(ep)) || (shown == corner && cornered && cornered->clash.empty()) || (shown == finPlate && core::checkFinPlate(fp)) || (shown == cleats && core::checkCleats(wa)) || (shown == header && core::checkHeaderPlate(hp)) || (shown == bracing && core::checkBrace(br)) ||
                          (shown == splice && core::checkBeamSplice(bs)) || (shown == columnSplice && spliced && spliced->clash.empty()) || (shown == base && core::checkColumnBase(cb)));
        report->setEnabled(model->isEnabled() || (shown == bolts && core::checkBolts(joint)) || (shown == welds && core::checkWeld(weld)) || (shown == columnPage && core::checkColumnUnderBeams(cu)) || (shown == columnSplice && spliced) || (shown == corner && cornered));
        // Each result as tall as its wrapped text.
        for (QLabel* label : {boltResult, weldResult, epResult, fpResult, waResult, hpResult, brResult, bsResult, cbResult, cuResult, csResult, fcResult}) {
            label->setMinimumHeight(label->heightForWidth(std::max(label->width(), label->minimumWidth())));
        }
        int needed = 0;
        for (int i = 0; i < tabs->count(); ++i) {
            auto* scroll = static_cast<QScrollArea*>(tabs->widget(i));
            needed = std::max(needed, scroll->widget()->sizeHint().height());
            scroll->setMinimumWidth(scroll->widget()->minimumSizeHint().width() + scroll->verticalScrollBar()->sizeHint().width());
        }
        const int room = (screen() != nullptr ? screen()->availableGeometry().height() : 1000) - 160;
        for (int i = 0; i < tabs->count(); ++i) tabs->widget(i)->setMinimumHeight(std::min(needed, std::max(room, 300)));
        dialog.adjustSize();
    };
    for (QComboBox* box : {size, cls, boltGrade, weldGrade, direction, fcWhere, fcBeam.kind, fcBeam.size, fcBeamGrade, fcCol.kind, fcCol.size, fcColGrade, fcPlateGrade, fcBolt, fcClass, cuCol.kind, cuCol.size, cuGrade, csUp.kind, csUp.size, csLow.kind, csLow.size, csGrade, csPlateGrade, csBolt, csClass, csType, csEnds, csWhere, cbCol.kind, cbCol.size, cbColGrade, cbPlateGrade, cbConcrete, cbAnchor, cbAnchorClass, cbWhere, bsBeam.kind, bsBeam.size, bsBeamGrade, bsPlateGrade, bsBolt, bsClass, epBeam.kind, epBeam.size, epBeamGrade, epPlateGrade, epBolt,
                           epClass, epCol.kind, epCol.size, epColGrade, epBeta, fpBeam.kind, fpBeam.size, fpBeamGrade, fpPlateGrade, fpBolt, fpClass, fpOn.on, fpOn.member.kind, fpOn.member.size, fpOn.grade, waBeam.kind, waBeam.size, waBeamGrade, waAngle.kind, waAngle.size, waAngleGrade, waBolt, waClass, waOn.on, waOn.member.kind, waOn.member.size, waOn.grade,
                           hpBeam.kind, hpBeam.size, hpBeamGrade, hpGrade, hpBolt, hpClass, hpOn.on, hpOn.member.kind, hpOn.member.size, hpOn.grade,
                           brBrace.kind, brBrace.size, brGrade, brBolt, brClass, brGussetGrade, brSupport, brBeamJoint, brCol.kind, brCol.size, brColGrade, brBeam.kind, brBeam.size, brBeamGrade})
        connect(box, &QComboBox::currentIndexChanged, &dialog, recheck);
    for (QSpinBox* box : {rows, columns, planes, count, epInner, epShearRows, fpCount, waCount, brRows, brColumns, brPacks, bsFlangeRows, bsWebRows, bsWebColumns, csFlangeRows, csWebRows, csWebLines, fcInner, fcShearRows}) connect(box, &QSpinBox::valueChanged, &dialog, recheck);
    for (QDoubleSpinBox* box : {t, e1, e2, p1, p2, width, shear, tension, throat, length, force, epT, epB, epW, epAf, epAw, epX,
                                epEx, epD1, epP, epSigma, epMoment, epShear, epAs, bsFp1, bsFe1, bsWf, bsTfo, bsTfi, bsWp1, bsWp2, bsWe1, bsWe2, bsTwp, bsGap,
                                bsMoment, bsShear, bsAxial, cuAbove, cuFlangeA.shear, cuFlangeA.off, cuFlangeB.shear, cuFlangeB.off, cuWebA.shear, cuWebA.off, cuWebB.shear, cuWebB.off, cuMy, cuMz, cuBelow, cuOver, cuFactorY, cuFactorZ, fcT, fcB, fcW, fcX, fcEx, fcD1, fcP, fcDepth, fcLength, fcTf, fcTw, fcSlope, fcTop, fcCap, fcTs, fcAs, fcDiagonal, fcAf, fcAw, fcMoment, fcShear, fcAxial, fcMomentUp, fcShearUp, fcAxialUp, csGap, csFp1, csFe1, csWf, csTfo, csTfi, csWp1, csWe1, csWp2, csWe2, csTwp, csLp, csBp, csTp, csEa, csW, csAf, csAw, csAxial, csMy, csMz, csVz, csVy, csLength, csAbove, cbLp, cbBp, cbTp, cbAlpha, cbGrout, cbEa, cbWa, cbAf, cbAw, cbAxial, cbMoment, cbShear, cbLength, cbMomentZ, cbHef, cbCx, cbCy, cbDepth, fpP1, fpE1, fpE2, fpT, fpZ, fpE2b, fpA, fpShear, fpAxial, fpOn.drop, fpOn.first, fpOn.top, fpOn.bottom, fpOn.length, fpOn.trim, fpOn.trimLength, fpOn.otherShear, fpOn.otherAxial, waP1, waE1, waZ, waG, waGap, waShear, waAxial, waOn.drop, waOn.first, waOn.top, waOn.bottom, waOn.length, waOn.trim, waOn.trimLength, waOn.otherShear, waOn.otherAxial, hpTp, hpP1, hpW, hpE1, hpE2, hpA, hpShear, hpAxial, hpOn.drop, hpOn.first, hpOn.top, hpOn.bottom, hpOn.length, hpOn.trim, hpOn.trimLength, hpOn.otherShear, hpOn.otherAxial,
                                brAngle, brP1, brP2, brE1, brE2, brG, brTg, brA, brTt, brAt, brSlot, brForce, brLength, brFactor, brBay, brStorey, brOther}) {
        connect(box, &QDoubleSpinBox::valueChanged, &dialog, recheck);
    }
    connect(epFrame, &QComboBox::currentIndexChanged, &dialog, recheck);
    connect(epLength, &QDoubleSpinBox::valueChanged, &dialog, recheck);
    for (QCheckBox* box : {thread, returned, epExtended, epColumn, epStiffeners, epWebPlate, waLong, fpOn.both, waOn.both, hpOn.both, brTwo, brLong, brCross, bsInner, csInner, fcExtended, fcTip, fcStiffeners, fcWebPlate, cbCracked}) connect(box, &QCheckBox::toggled, &dialog, recheck);
    connect(tabs, &QTabWidget::currentChanged, &dialog, recheck);
    connect(csTake, &QPushButton::clicked, &dialog, [&] {
        const auto c = core::checkColumnUnderBeams(lastColumn);
        if (!c) return;
        for (const BeamPick& each : {csUp, csLow}) {
            each.kind->setCurrentIndex(each.kind->findData(static_cast<int>(lastColumn.kind)));
            each.size->setCurrentText(QString::fromStdString(lastColumn.size));
        }
        csGrade->setCurrentText(QString::fromStdString(lastColumn.grade));
        const core::ColumnLength& on = c->over ? *c->over : c->below;
        csAxial->setValue(on.N);
        csMy->setValue(std::fabs(on.My));
        csMz->setValue(std::fabs(on.Mz));
        csLength->setValue(c->over ? lastColumn.over : lastColumn.below);
    });
    connect(cuTake, &QPushButton::clicked, &dialog, [&] {
        const auto take = [&](const auto& j, double line) {
            const bool web = j.girder.on;
            cuCol.kind->setCurrentIndex(cuCol.kind->findData(static_cast<int>(web ? j.girder.kind : j.columnKind)));
            cuCol.size->setCurrentText(QString::fromStdString(web ? j.girder.size : j.columnSize));
            cuGrade->setCurrentText(QString::fromStdString(web ? j.girder.grade : j.columnGrade));
            const BeamOn& on = web ? cuWebA : cuFlangeA;
            const double off = std::max(100.0, line);  // the bolts' line when it is further out
            on.shear->setValue(j.shear);
            on.off->setValue(off);
            if (web) {
                cuWebB.shear->setValue(j.girder.both ? j.girder.otherShear : 0.0);
                cuWebB.off->setValue(off);
            }
        };
        if (lastPinned == finPlate) take(lastFin, lastFin.z);
        else if (lastPinned == cleats) take(lastCleats, lastCleats.z);
        else take(lastHeader, 0.0);
    });
    recheck();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    buttons->addButton(model, QDialogButtonBox::ActionRole);
    model->setAutoDefault(false);  // Enter in a field must not write files
    buttons->addButton(report, QDialogButtonBox::ActionRole);
    report->setAutoDefault(false);
    // The sheet a new drawing starts from: the settings' standard and title block.
    const auto drawingOf = [&](const core::JointModel& joint, const std::string& path) {
        if (!m_drawingBuilder) refreshDrawingBuilder();
        core::Document made = ctrl3d::geom::jointDrawing(*m_drawingBuilder, joint, path,
                                                         freshDrawing(QString::fromStdString(path)).sheets.front());
        core::Drawing named = made.drawing();
        named.sheets[0].name = tr("Steel joint").toStdString();
        nameDrawingViews(named);
        if (named.sheets.size() > 1 && !joint.plates.empty()) {
            QString plates = QString::fromStdString(joint.plates);
            plates[0] = plates[0].toUpper();
            named.sheets[1].name = plates.toStdString();
        }
        if (named.sheets.size() > 2) {
            QString bars = QString::fromStdString(joint.bars);
            bars[0] = bars[0].toUpper();
            named.sheets[2].name = bars.toStdString();
        }
        made.setDrawing(std::move(named));
        return made;
    };
    const auto jointOf = [&](std::string* error) {
        QWidget* shown = shownPage();
        auto model = shown == endPlate   ? core::endPlateModel(lastEnd, 0.0, error)
                     : shown == corner     ? core::endPlateModel(lastCorner, 0.0, error)
                     : shown == finPlate ? core::finPlateModel(lastFin, 0.0, error)
                     : shown == cleats   ? core::cleatModel(lastCleats, 0.0, error)
                     : shown == header   ? core::headerPlateModel(lastHeader, 0.0, error)
                     : shown == bracing  ? core::braceModel(lastBrace, 0.0, error)
                     : shown == splice   ? core::beamSpliceModel(lastSplice, 0.0, error)
                     : shown == columnSplice ? core::columnSpliceModel(lastColumnSplice, 0.0, error)
                                         : core::columnBaseModel(lastBase, 0.0, error);
        if (model) core::nameJoint(*model, inWindow);
        return model;
    };
    connect(report, &QPushButton::clicked, &dialog, [&] {
        QWidget* shown = shownPage();
        const auto written = shown == bolts      ? core::jointReport(lastBolts, inWindow)
                             : shown == welds    ? core::jointReport(lastWeld, inWindow)
                             : shown == endPlate ? core::jointReport(lastEnd, inWindow)
                             : shown == corner ? core::jointReport(lastCorner, inWindow)
                             : shown == finPlate ? core::jointReport(lastFin, inWindow)
                             : shown == cleats   ? core::jointReport(lastCleats, inWindow)
                             : shown == header   ? core::jointReport(lastHeader, inWindow)
                             : shown == bracing  ? core::jointReport(lastBrace, inWindow)
                             : shown == splice   ? core::jointReport(lastSplice, inWindow)
                             : shown == columnPage ? core::jointReport(lastColumn, inWindow)
                             : shown == columnSplice ? core::jointReport(lastColumnSplice, inWindow)
                                                 : core::jointReport(lastBase, inWindow);
        if (!written) return;
        QSettings settings;
        const QString start = settings.value(QStringLiteral("joint/modelFolder"),
                                             QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
        QString name = QString::fromStdString(written->subtitle + ".pdf");
        name.replace(QLatin1Char('/'), QLatin1Char('-'));
        QString file = QFileDialog::getSaveFileName(&dialog, tr("Calculation"), QDir(start).filePath(name), QStringLiteral("PDF (*.pdf)"));
        if (file.isEmpty()) return;
        if (!file.endsWith(QStringLiteral(".pdf"), Qt::CaseInsensitive)) file += QStringLiteral(".pdf");
        QApplication::setOverrideCursor(Qt::WaitCursor);
        // The joint's picture comes from its model, written where it does not stay.
        std::string error;
        std::optional<ctrl3d::core::Document> drawing;
        QTemporaryDir passing;
        if (shown != bolts && shown != welds && shown != columnPage && passing.isValid()) {
            if (const auto joint = jointOf(&error)) {
                const std::string path = ctrl3d::io::writeJointModel(*joint, passing.path().toStdString(), error);
                if (!path.empty()) drawing = drawingOf(*joint, path);
            }
        }
        ctrl3d::geom::ReportHeader header;
        header.company = m_settings.drawingCompany.toStdString();
        header.author = m_settings.drawingAuthor.toStdString();
        header.date = QLocale().toString(QDate::currentDate(), QLocale::ShortFormat).toStdString();
        const auto pages = ctrl3d::geom::jointReportPages(*written, header, drawing ? &drawing->drawing() : nullptr, m_drawingBuilder.get());
        const bool ok = ctrl3d::geom::writeDrawing(pages, file.toStdString(), error);
        QApplication::restoreOverrideCursor();
        if (!ok) {
            QMessageBox::warning(&dialog, tr("Calculation"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        QDesktopServices::openUrl(QUrl::fromLocalFile(file));
    });
    QString made, madeDrawing;
    QStringList madeNotes;
    connect(model, &QPushButton::clicked, &dialog, [&] {
        std::string error;
        const auto joint = jointOf(&error);
        if (!joint) {
            QMessageBox::warning(&dialog, tr("Create 3D Model"), tr("The joint cannot be modelled: %1").arg(QString::fromStdString(core::jointNote(error, inWindow))));
            return;
        }
        QSettings settings;
        const QString start = settings.value(QStringLiteral("joint/modelFolder"),
                                             QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
        const QString folder = QFileDialog::getExistingDirectory(&dialog, tr("Where the joint's own folder goes"), start);
        if (folder.isEmpty()) return;
        settings.setValue(QStringLiteral("joint/modelFolder"), folder);
        const std::string path = ctrl3d::io::writeJointModel(*joint, folder.toStdString(), error);
        if (path.empty()) {
            QMessageBox::warning(&dialog, tr("Create 3D Model"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            return;
        }
        made = QString::fromStdString(path);
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto drawing = drawingOf(*joint, path);
        QApplication::restoreOverrideCursor();
        madeDrawing = made.left(made.size() - static_cast<int>(qstrlen("ctrl3dasm"))) + QStringLiteral("ctrl3ddrw");
        if (!ctrl3d::io::save(drawing, madeDrawing.toStdString(), error)) {
            QMessageBox::warning(&dialog, tr("Create 3D Model"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
            madeDrawing.clear();
        }
        for (const std::string& note : joint->notes) madeNotes << QString::fromStdString(core::jointNote(note, inWindow));
        dialog.accept();
    });
    layout->addWidget(buttons);
    dialog.exec();
    if (made.isEmpty()) return;
    // Into the open assembly as a sub-assembly, else opened on its own.
    if (isAssembly()) {
        insertComponentFiles({made});
    } else {
        if (!madeDrawing.isEmpty()) openFile(madeDrawing);
        openFile(made);
    }
    statusBar()->showMessage(tr("The joint is written to %1").arg(made) +
                                 (madeNotes.isEmpty() ? QString() : QStringLiteral(" - ") + madeNotes.join(QStringLiteral("; "))), 15000);
}
