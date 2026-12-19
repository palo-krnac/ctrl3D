// The gear designer: one gear, a pair or a planetary set worked out (ISO 21771 geometry, the cut
// involute and root, ISO 6336 rating) with the gears drawn in mesh, made into parts and an
// assembly, or the outline written for a cutting machine.

#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTextBrowser>
#include <QVBoxLayout>

#include <cmath>

#include "ctrl3d/core/Gear.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/GearFiles.h"

namespace gr = ctrl3d::core::gear;

namespace {

// The gears as they mesh, seen along their axes: each outline filled, the first one darker.
class GearPreview : public QWidget {
public:
    explicit GearPreview(QWidget* parent) : QWidget(parent) { setMinimumSize(420, 420); }
    void show(std::vector<gr::Placed> gears) {
        m_paths.clear();
        for (const gr::Placed& g : gears) {
            QPainterPath path;
            path.setFillRule(Qt::OddEvenFill);
            if (!gr::problem(g.gear).empty()) continue;
            const ctrl3d::core::Profile p = gr::outline(g.gear, 0.01);
            const auto add = [&](const ctrl3d::core::Loop& loop) {
                const std::vector<ctrl3d::core::Point2> points =
                    loop.isCircle ? ctrl3d::core::outline(loop, 0.02) : loop.points;
                for (std::size_t i = 0; i < points.size(); ++i) {
                    const auto m = g.placement.apply({points[i].x, points[i].y, 0.0});
                    if (i == 0) path.moveTo(m[0], -m[1]);
                    else path.lineTo(m[0], -m[1]);
                }
                path.closeSubpath();
            };
            add(p.outer);
            for (const auto& hole : p.holes) add(hole);
            m_paths.push_back(path);
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), Qt::white);
        if (m_paths.empty()) return;
        QRectF box;
        for (const auto& p : m_paths) box = box.united(p.boundingRect());
        const double scale = 0.92 * std::min(width() / box.width(), height() / box.height());
        painter.translate(width() / 2.0, height() / 2.0);
        painter.scale(scale, scale);
        painter.translate(-box.center());
        QPen pen(QColor(20, 20, 20));
        pen.setCosmetic(true);
        pen.setWidthF(1.2);
        painter.setPen(pen);
        for (std::size_t i = 0; i < m_paths.size(); ++i) {
            painter.setBrush(i == 0 ? QColor(160, 165, 172) : QColor(214, 217, 221));
            painter.drawPath(m_paths[i]);
        }
    }

private:
    std::vector<QPainterPath> m_paths;
};

// The fields of one gear.
struct GearFields {
    QComboBox* kind = nullptr;
    QDoubleSpinBox* module = nullptr;
    QSpinBox* teeth = nullptr;
    QDoubleSpinBox* pressure = nullptr;
    QDoubleSpinBox* helix = nullptr;
    QDoubleSpinBox* shift = nullptr;
    QDoubleSpinBox* width = nullptr;
    QDoubleSpinBox* thinning = nullptr;
    QDoubleSpinBox* bore = nullptr;
    QDoubleSpinBox* rim = nullptr;
    QDoubleSpinBox* addendum = nullptr;
    QDoubleSpinBox* dedendum = nullptr;
    QDoubleSpinBox* rootRadius = nullptr;

    gr::Spec spec() const {
        gr::Spec g;
        g.kind = static_cast<gr::Kind>(kind->currentIndex());
        g.module = module->value();
        g.teeth = teeth->value();
        g.pressureAngle = pressure->value();
        g.helixAngle = helix->value();
        g.shift = shift->value();
        g.width = width->value();
        g.thinning = thinning->value();
        g.bore = bore->value();
        g.rim = rim->value();
        g.addendum = addendum->value();
        g.dedendum = dedendum->value();
        g.rootRadius = rootRadius->value();
        return g;
    }
};

QDoubleSpinBox* spin(QWidget* parent, double low, double high, double value, int decimals, const QString& suffix = {}) {
    auto* s = new QDoubleSpinBox(parent);
    s->setRange(low, high);
    s->setDecimals(decimals);
    s->setValue(value);
    if (!suffix.isEmpty()) s->setSuffix(suffix);
    return s;
}

QString fixed(double v, int digits = 3) { return QString::number(v, 'f', digits); }

}  // namespace

void MainWindow::gearDesigner(const QString& mode) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Gear Designer"));
    dialog.resize(1180, 760);
    auto* top = new QHBoxLayout(&dialog);
    auto* left = new QVBoxLayout;
    top->addLayout(left, 0);
    auto* modes = new QComboBox(&dialog);
    modes->addItems({tr("One gear"), tr("Gear pair"), tr("Planetary set")});
    left->addWidget(modes);

    const auto gearBox = [&](const QString& title, int teeth, int kind, bool kinds) {
        auto* box = new QGroupBox(title, &dialog);
        auto* form = new QFormLayout(box);
        GearFields f;
        f.kind = new QComboBox(box);
        f.kind->addItems({tr("External"), tr("Internal (ring)"), tr("Rack")});
        f.kind->setCurrentIndex(kind);
        f.kind->setEnabled(kinds);
        form->addRow(tr("Kind:"), f.kind);
        f.module = spin(box, 0.05, 100.0, 2.0, 3, tr(" mm"));
        form->addRow(tr("Module mn:"), f.module);
        f.teeth = new QSpinBox(box);
        f.teeth->setRange(1, 2000);
        f.teeth->setValue(teeth);
        form->addRow(tr("Teeth z:"), f.teeth);
        f.pressure = spin(box, 10.0, 35.0, 20.0, 2, QStringLiteral("°"));
        form->addRow(tr("Pressure angle αn:"), f.pressure);
        f.helix = spin(box, -45.0, 45.0, 0.0, 3, QStringLiteral("°"));
        f.helix->setToolTip(tr("Above zero a right-hand helix, below zero a left-hand one"));
        form->addRow(tr("Helix angle β:"), f.helix);
        f.shift = spin(box, -3.0, 3.0, 0.0, 4);
        form->addRow(tr("Profile shift x:"), f.shift);
        f.width = spin(box, 0.1, 5000.0, 20.0, 2, tr(" mm"));
        form->addRow(tr("Face width b:"), f.width);
        f.thinning = spin(box, -1.0, 5.0, 0.0, 3, tr(" mm"));
        f.thinning->setToolTip(tr("How much thinner each tooth is cut than the nominal one, for backlash"));
        form->addRow(tr("Tooth thinning:"), f.thinning);
        f.bore = spin(box, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        form->addRow(tr("Bore:"), f.bore);
        f.rim = spin(box, 0.0, 10000.0, 0.0, 2, tr(" mm"));
        f.rim->setToolTip(tr("A ring: its outer diameter (0: six modules below the root); a rack: its height under the root"));
        form->addRow(tr("Ring outside / rack height:"), f.rim);
        f.addendum = spin(box, 0.3, 2.0, kind == 1 ? 0.8 : 1.0, 3, QStringLiteral(" mn"));
        form->addRow(tr("Addendum haP*:"), f.addendum);
        f.dedendum = spin(box, 0.5, 2.5, 1.25, 3, QStringLiteral(" mn"));
        form->addRow(tr("Dedendum hfP*:"), f.dedendum);
        f.rootRadius = spin(box, 0.0, 0.6, 0.38, 3, QStringLiteral(" mn"));
        form->addRow(tr("Root radius ρfP*:"), f.rootRadius);
        return std::make_pair(box, f);
    };

    auto* stack = new QStackedWidget(&dialog);
    left->addWidget(stack, 1);
    // One gear.
    auto onePair = gearBox(tr("Gear"), 20, mode == QStringLiteral("internal") ? 1 : mode == QStringLiteral("rack") ? 2 : 0, true);
    const GearFields one = onePair.second;
    stack->addWidget(onePair.first);
    // A pair.
    auto* pairPage = new QWidget(&dialog);
    auto* pairLayout = new QHBoxLayout(pairPage);
    pairLayout->setContentsMargins(0, 0, 0, 0);
    const auto pinionPair = gearBox(tr("Pinion"), 19, 0, false);
    const auto wheelPair = gearBox(tr("Wheel"), 43, 0, true);
    const GearFields pinion = pinionPair.second;
    const GearFields wheel = wheelPair.second;
    // The wheel takes the pinion's module, pressure angle and helix.
    for (QWidget* same : {static_cast<QWidget*>(wheel.module), static_cast<QWidget*>(wheel.pressure), static_cast<QWidget*>(wheel.helix)}) {
        same->setEnabled(false);
        same->setToolTip(tr("As the pinion's"));
    }
    pairLayout->addWidget(pinionPair.first);
    auto* wheelSide = new QVBoxLayout;
    wheelSide->addWidget(wheelPair.first);
    auto* loadBox = new QGroupBox(tr("Mounting and load"), pairPage);
    auto* load = new QFormLayout(loadBox);
    auto* centre = spin(loadBox, 0.0, 100000.0, 0.0, 3, tr(" mm"));
    centre->setToolTip(tr("0: the one the shifts give"));
    load->addRow(tr("Centre distance:"), centre);
    auto* fit = new QPushButton(tr("Fit Shifts to It"), loadBox);
    load->addRow(fit);
    auto* torque = spin(loadBox, 0.0, 1e7, 0.0, 2, tr(" N·m"));
    load->addRow(tr("Torque on the pinion:"), torque);
    auto* speed = spin(loadBox, 0.0, 1e6, 1450.0, 0, tr(" rpm"));
    load->addRow(tr("Pinion speed:"), speed);
    auto* material1 = new QComboBox(loadBox);
    auto* material2 = new QComboBox(loadBox);
    for (const gr::Material& m : gr::materials()) {
        material1->addItem(QString::fromStdString(m.name));
        material2->addItem(QString::fromStdString(m.name));
    }
    load->addRow(tr("Pinion material:"), material1);
    load->addRow(tr("Wheel material:"), material2);
    auto* application = spin(loadBox, 1.0, 3.0, 1.0, 2);
    load->addRow(tr("Application factor KA:"), application);
    auto* quality = new QSpinBox(loadBox);
    quality->setRange(6, 12);
    quality->setValue(7);
    load->addRow(tr("Accuracy grade (ISO 1328):"), quality);
    wheelSide->addWidget(loadBox);
    pairLayout->addLayout(wheelSide);
    stack->addWidget(pairPage);
    // A planetary set.
    auto* planetBox = new QGroupBox(tr("Planetary set"), &dialog);
    auto* planetForm = new QFormLayout(planetBox);
    const auto teethSpin = [&](int v) {
        auto* s = new QSpinBox(planetBox);
        s->setRange(4, 1000);
        s->setValue(v);
        return s;
    };
    auto* sun = teethSpin(20);
    auto* planet = teethSpin(16);
    auto* ring = teethSpin(52);
    auto* planets = new QSpinBox(planetBox);
    planets->setRange(1, 12);
    planets->setValue(3);
    planetForm->addRow(tr("Sun teeth:"), sun);
    planetForm->addRow(tr("Planet teeth:"), planet);
    planetForm->addRow(tr("Ring teeth:"), ring);
    planetForm->addRow(tr("Planets:"), planets);
    auto* pModule = spin(planetBox, 0.05, 50.0, 1.0, 3, tr(" mm"));
    planetForm->addRow(tr("Module mn:"), pModule);
    auto* pWidth = spin(planetBox, 0.1, 2000.0, 10.0, 2, tr(" mm"));
    planetForm->addRow(tr("Face width b:"), pWidth);
    auto* pThin = spin(planetBox, 0.0, 2.0, 0.03, 3, tr(" mm"));
    planetForm->addRow(tr("Tooth thinning:"), pThin);
    auto* ringAdd = spin(planetBox, 0.3, 1.0, 0.8, 3, QStringLiteral(" mn"));
    planetForm->addRow(tr("Ring addendum:"), ringAdd);
    stack->addWidget(planetBox);

    auto* right = new QVBoxLayout;
    top->addLayout(right, 1);
    auto* preview = new GearPreview(&dialog);
    right->addWidget(preview, 3);
    auto* report = new QTextBrowser(&dialog);
    right->addWidget(report, 2);
    auto* buttons = new QHBoxLayout;
    auto* makeParts = new QPushButton(tr("Create Part"), &dialog);
    auto* dxf = new QPushButton(tr("Export DXF..."), &dialog);
    auto* close = new QPushButton(tr("Close"), &dialog);
    buttons->addWidget(makeParts);
    buttons->addWidget(dxf);
    buttons->addStretch(1);
    buttons->addWidget(close);
    right->addLayout(buttons);
    connect(close, &QPushButton::clicked, &dialog, &QDialog::reject);

    // The pinion takes the wheel's module, pressure angle and (opposite or same) helix.
    const auto pairOf = [&] {
        gr::Pair pair;
        pair.pinion = pinion.spec();
        pair.wheel = wheel.spec();
        pair.wheel.module = pair.pinion.module;
        pair.wheel.pressureAngle = pair.pinion.pressureAngle;
        pair.wheel.helixAngle = pair.wheel.kind == gr::Kind::External ? -pair.pinion.helixAngle : pair.pinion.helixAngle;
        wheel.module->setValue(pair.wheel.module);
        wheel.pressure->setValue(pair.wheel.pressureAngle);
        wheel.helix->setValue(pair.wheel.helixAngle);
        pair.centreDistance = centre->value();
        pair.torque = torque->value();
        pair.speed = speed->value();
        pair.pinionMaterial = material1->currentText().toStdString();
        pair.wheelMaterial = material2->currentText().toStdString();
        pair.application = application->value();
        pair.quality = quality->value();
        return pair;
    };
    const auto setOf = [&] {
        gr::Planetary set;
        set.sun = sun->value();
        set.planet = planet->value();
        set.ring = ring->value();
        set.planets = planets->value();
        set.module = pModule->value();
        set.width = pWidth->value();
        set.thinning = pThin->value();
        set.ringAddendum = ringAdd->value();
        return set;
    };
    const auto list = [](const std::vector<std::string>& items, const char* colour) {
        QString html;
        for (const std::string& each : items) {
            html += QStringLiteral("<p style=\"color:%1\">%2</p>").arg(QLatin1String(colour), QString::fromStdString(each).toHtmlEscaped());
        }
        return html;
    };
    const auto geometryRows = [&](const gr::Spec& g) {
        QString html = QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
        for (const auto& [label, value] : gr::dataRows(g)) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>")
                        .arg(QString::fromStdString(label).toHtmlEscaped(), QString::fromStdString(value).toHtmlEscaped());
        }
        const gr::Geometry x = gr::geometry(g);
        if (g.kind != gr::Kind::Rack) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Base diameter db"), fixed(x.base));
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Involute from diameter dFf"), fixed(x.form));
        }
        html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Tooth thickness sn"), fixed(x.toothThickness));
        html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Tip thickness san"), fixed(x.tipThickness));
        if (g.kind == gr::Kind::External) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Least shift without undercut"), fixed(x.minShift, 4));
        }
        return html + QStringLiteral("</table>");
    };

    const auto refresh = [&] {
        const int m = modes->currentIndex();
        stack->setCurrentIndex(m);
        makeParts->setText(m == 0 ? tr("Create Part") : tr("Create Assembly"));
        QString html;
        if (m == 0) {
            const gr::Spec g = one.spec();
            const std::string why = gr::problem(g);
            preview->show(why.empty() ? std::vector<gr::Placed>{{g, {}, ""}} : std::vector<gr::Placed>{});
            html = QStringLiteral("<h3>%1</h3>").arg(QString::fromStdString(gr::designation(g)).toHtmlEscaped());
            html += list(why.empty() ? std::vector<std::string>{} : std::vector<std::string>{why}, "#b00020");
            if (why.empty()) {
                const gr::Geometry x = gr::geometry(g);
                std::vector<std::string> notes;
                if (x.undercut) notes.push_back(tr("Undercut: a larger shift avoids it.").toStdString());
                if (x.pointed) notes.push_back(tr("The tip is narrow (under 0.2 mn).").toStdString());
                html += list(notes, "#a05a00") + geometryRows(g);
            }
            makeParts->setEnabled(why.empty());
            dxf->setEnabled(why.empty());
        } else if (m == 1) {
            const gr::Pair pair = pairOf();
            const gr::Rating r = gr::rate(pair);
            preview->show(r.problems.empty() || r.centreDistance > 0.0 ? gr::layout(pair) : std::vector<gr::Placed>{});
            html = QStringLiteral("<h3>%1 + %2</h3>")
                       .arg(QString::fromStdString(gr::designation(pair.pinion)).toHtmlEscaped(),
                            QString::fromStdString(gr::designation(pair.wheel)).toHtmlEscaped());
            html += list(r.problems, "#b00020") + list(r.warnings, "#a05a00");
            html += QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
            const auto row = [&](const QString& label, const QString& value) {
                html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(label, value);
            };
            if (r.ratio > 0.0) row(tr("Ratio"), fixed(r.ratio, 4));
            row(tr("Centre distance aw"), fixed(r.centreDistance));
            row(tr("Shift sum"), fixed(r.shiftSum, 4));
            row(tr("Working pressure angle"), fixed(r.workingPressureAngle) + QStringLiteral("°"));
            row(tr("Contact ratio εα"), fixed(r.contactRatio));
            row(tr("Overlap ratio εβ"), fixed(r.overlapRatio));
            row(tr("Tip clearance"), fixed(r.clearance1) + QStringLiteral(" / ") + fixed(r.clearance2));
            row(tr("Backlash jt / jbn"), fixed(r.backlash) + QStringLiteral(" / ") + fixed(r.normalBacklash));
            if (pair.torque > 0.0) {
                row(tr("Tangential force Ft"), fixed(r.tangentialForce, 0) + QStringLiteral(" N"));
                row(tr("Pitch line speed"), fixed(r.pitchSpeed, 2) + QStringLiteral(" m/s"));
                row(tr("Dynamic factor KV"), fixed(r.dynamic));
                row(tr("Contact stress σH"), fixed(r.contactStress, 0) + QStringLiteral(" N/mm²"));
                row(tr("Contact safety SH"), fixed(r.contactSafety1, 2) + QStringLiteral(" / ") + fixed(r.contactSafety2, 2));
                row(tr("Root stress σF"), fixed(r.bendingStress1, 0) + QStringLiteral(" / ") + fixed(r.bendingStress2, 0) + QStringLiteral(" N/mm²"));
                row(tr("Bending safety SF"), fixed(r.bendingSafety1, 2) + QStringLiteral(" / ") + fixed(r.bendingSafety2, 2));
            }
            html += QStringLiteral("</table><p><b>%1</b></p>").arg(tr("Pinion")) + geometryRows(pair.pinion);
            html += QStringLiteral("<p><b>%1</b></p>").arg(tr("Wheel")) + geometryRows(pair.wheel);
            makeParts->setEnabled(r.centreDistance > 0.0 && gr::problem(pair.pinion).empty() && gr::problem(pair.wheel).empty());
            dxf->setEnabled(gr::problem(pair.pinion).empty());
        } else {
            const gr::Planetary set = setOf();
            const gr::PlanetaryCheck c = gr::checkPlanetary(set);
            preview->show(c.sunPlanet > 0.0 ? gr::layout(set) : std::vector<gr::Placed>{});
            html = QStringLiteral("<h3>%1</h3>").arg(tr("Planetary set %1 / %2 / %3").arg(set.sun).arg(set.planet).arg(set.ring));
            html += list(c.problems, "#b00020");
            html += QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2 : 1</b></td></tr>").arg(tr("Ratio (ring held)"), fixed(c.ratio, 4));
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(tr("Carrier radius"), fixed(c.sunPlanet));
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(tr("Gap between planets"), fixed(c.planetGap));
            html += QStringLiteral("</table>");
            makeParts->setEnabled(c.problems.empty());
            dxf->setEnabled(false);
        }
        report->setHtml(html);
    };
    // Everything recalculates as it is typed.
    for (QWidget* w : dialog.findChildren<QWidget*>()) {
        if (auto* s = qobject_cast<QDoubleSpinBox*>(w)) connect(s, &QDoubleSpinBox::valueChanged, &dialog, refresh);
        if (auto* s = qobject_cast<QSpinBox*>(w)) connect(s, &QSpinBox::valueChanged, &dialog, refresh);
        if (auto* c = qobject_cast<QComboBox*>(w)) connect(c, &QComboBox::currentIndexChanged, &dialog, refresh);
    }
    connect(fit, &QPushButton::clicked, &dialog, [&] {
        const gr::Pair pair = pairOf();
        if (pair.centreDistance <= 0.0) return;
        const double sum = gr::shiftSumFor(pair.pinion, pair.wheel, pair.centreDistance);
        if (pair.wheel.kind == gr::Kind::Rack) {
            pinion.shift->setValue(sum);
            return;
        }
        const double share = static_cast<double>(pair.pinion.teeth) / (pair.pinion.teeth + pair.wheel.teeth);
        const double rest = sum - pair.pinion.shift - pair.wheel.shift;
        pinion.shift->setValue(pair.pinion.shift + rest * (1.0 - share));
        wheel.shift->setValue(pair.wheel.shift + rest * share);
    });
    connect(dxf, &QPushButton::clicked, &dialog, [&] {
        const gr::Spec g = modes->currentIndex() == 0 ? one.spec() : pairOf().pinion;
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export DXF"),
                                                          QString::fromStdString(gr::designation(g)) + QStringLiteral(".dxf"),
                                                          tr("DXF (*.dxf)"));
        if (path.isEmpty()) return;
        std::string error;
        if (!ctrl3d::io::writeGearDxf(g, path.toStdString(), error)) {
            QMessageBox::warning(&dialog, tr("Export DXF"), QString::fromStdString(error));
        } else {
            statusBar()->showMessage(tr("Saved: %1").arg(path), 5000);
        }
    });
    QString made;
    connect(makeParts, &QPushButton::clicked, &dialog, [&] {
        QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
        if (isAssembly() && !m_filePath.isEmpty()) {
            folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
        }
        QDir().mkpath(folder);
        std::string error;
        const int m = modes->currentIndex();
        if (m == 0) {
            const gr::Spec g = one.spec();
            QString file = QString::fromStdString(gr::designation(g));
            file.replace(QStringLiteral("β"), QStringLiteral("b")).remove(QStringLiteral("°")).replace(QLatin1Char(' '), QLatin1Char('_'));
            const QString path = QDir(folder).filePath(file + QStringLiteral(".ctrl3d"));
            if (!ctrl3d::io::save(gr::part(g, nullptr, 0.0, 7), path.toStdString(), error)) {
                QMessageBox::warning(&dialog, tr("Gear Designer"), QString::fromStdString(error));
                return;
            }
            made = path;
        } else {
            const QString name = m == 1 ? tr("Gear pair") : tr("Planetary set");
            const QString assembly = QFileDialog::getSaveFileName(&dialog, tr("Save Assembly"),
                                                                  QDir(folder).filePath(name + QStringLiteral(".ctrl3dasm")),
                                                                  tr("Assembly (*.ctrl3dasm)"));
            if (assembly.isEmpty()) return;
            const auto placed = m == 1 ? gr::layout(pairOf()) : gr::layout(setOf());
            const QString parts = QFileInfo(assembly).dir().filePath(QFileInfo(assembly).completeBaseName());
            if (ctrl3d::io::saveGearSet(placed, parts.toStdString(), assembly.toStdString(), error).empty()) {
                QMessageBox::warning(&dialog, tr("Gear Designer"), QString::fromStdString(error));
                return;
            }
            made = assembly;
        }
        dialog.accept();
    });
    modes->setCurrentIndex(mode == QStringLiteral("pair") ? 1 : mode == QStringLiteral("planetary") ? 2 : 0);
    refresh();
    if (dialog.exec() != QDialog::Accepted || made.isEmpty()) return;
    if (isAssembly() && made.endsWith(QStringLiteral(".ctrl3d"))) {
        insertComponentFiles({made});
    } else if (openFile(made)) {
        statusBar()->showMessage(tr("Opened: %1").arg(made), 5000);
    }
}
