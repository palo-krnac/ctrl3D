// The Motion Profile dialog: a move profile of a drive train kept in the assembly, the drive stepped
// through it and drawn over time - the profile, the motor's speed, torque (against its ratings) and
// power, a winder's diameter and tension - each element's peak and RMS loads checked.
#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSpinBox>
#include <QSplitter>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

#include "Theme.h"
#include "ctrl3d/core/Motion.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace mo = ctrl3d::core::motion;

namespace {

// Stacked plots over one time axis, each with its own scale, grid and limit lines.
class TimeCharts : public QWidget {
public:
    struct Line {
        QString label;
        double value = 0.0;
        QColor color;
    };
    struct Plot {
        QString title, unit;
        std::vector<double> values;
        QColor color;
        std::vector<Line> limits;
    };
    explicit TimeCharts(QWidget* parent) : QWidget(parent) { setMinimumSize(460, 360); }
    void set(std::vector<double> times, std::vector<Plot> plots) {
        m_times = std::move(times);
        m_plots = std::move(plots);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(), Theme::background());
        if (m_times.size() < 2 || m_plots.empty()) return;
        const double t0 = m_times.front(), t1 = std::max(t0 + 1e-9, m_times.back());
        const int left = 64, right = 14, top = 6, bottom = 26;
        const int n = static_cast<int>(m_plots.size());
        const double band = (height() - top - bottom) / double(n);
        QFont small = font();
        small.setPointSizeF(std::max(7.0, small.pointSizeF() - 1.5));
        p.setFont(small);
        const QFontMetrics fm(small);
        const QColor grid = Theme::border(), text = Theme::foreground();
        for (int k = 0; k < n; ++k) {
            const Plot& plot = m_plots[k];
            const QRectF r(left, top + k * band + 16, width() - left - right, band - 24);
            double lo = 0.0, hi = 0.0;
            for (const double v : plot.values) lo = std::min(lo, v), hi = std::max(hi, v);
            for (const Line& l : plot.limits) lo = std::min(lo, l.value), hi = std::max(hi, l.value);
            if (hi - lo < 1e-12) hi = lo + 1.0;
            const double pad = 0.08 * (hi - lo);
            lo -= lo < 0.0 ? pad : 0.0;
            hi += pad;
            const auto x = [&](double t) { return r.left() + (t - t0) / (t1 - t0) * r.width(); };
            const auto y = [&](double v) { return r.bottom() - (v - lo) / (hi - lo) * r.height(); };
            p.setPen(text);
            p.drawText(QPointF(r.left(), r.top() - 4), plot.title + (plot.unit.isEmpty() ? QString() : QStringLiteral(" [%1]").arg(plot.unit)));
            // Its grid: about four steps of a round size.
            const double raw = (hi - lo) / 4.0, mag = std::pow(10.0, std::floor(std::log10(raw)));
            const double stepV = raw / mag < 2 ? 2 * mag : raw / mag < 5 ? 5 * mag : 10 * mag;
            p.setPen(QPen(grid, 1));
            p.drawRect(r);
            for (double v = std::ceil(lo / stepV) * stepV; v <= hi + 1e-9; v += stepV) {
                p.setPen(QPen(grid, 1, std::fabs(v) < 1e-12 ? Qt::SolidLine : Qt::DotLine));
                p.drawLine(QPointF(r.left(), y(v)), QPointF(r.right(), y(v)));
                p.setPen(text);
                const QString label = QString::number(v, 'g', 4);
                p.drawText(QPointF(r.left() - fm.horizontalAdvance(label) - 6, y(v) + fm.ascent() / 2.5), label);
            }
            for (const Line& l : plot.limits) {
                p.setPen(QPen(l.color, 1.2, Qt::DashLine));
                p.drawLine(QPointF(r.left(), y(l.value)), QPointF(r.right(), y(l.value)));
                p.drawText(QPointF(r.right() - fm.horizontalAdvance(l.label) - 4, y(l.value) - 3), l.label);
            }
            QPainterPath path;
            for (std::size_t i = 0; i < plot.values.size() && i < m_times.size(); ++i) {
                const QPointF pt(x(m_times[i]), y(plot.values[i]));
                i == 0 ? path.moveTo(pt) : path.lineTo(pt);
            }
            p.setPen(QPen(plot.color, 1.6));
            p.setBrush(Qt::NoBrush);
            p.drawPath(path);
        }
        // The time axis under the last plot.
        const QRectF last(left, top + (n - 1) * band + 16, width() - left - right, band - 24);
        const double raw = (t1 - t0) / 6.0, mag = std::pow(10.0, std::floor(std::log10(raw)));
        const double stepT = raw / mag < 2 ? 2 * mag : raw / mag < 5 ? 5 * mag : 10 * mag;
        p.setPen(text);
        for (double t = std::ceil(t0 / stepT) * stepT; t <= t1 + 1e-9; t += stepT) {
            const double xt = last.left() + (t - t0) / (t1 - t0) * last.width();
            const QString label = QString::number(t, 'g', 4);
            p.drawText(QPointF(xt - fm.horizontalAdvance(label) / 2.0, last.bottom() + fm.height() + 2), label);
        }
        const QString unit = QStringLiteral("t [s]");
        p.drawText(QPointF(last.right() - fm.horizontalAdvance(unit), last.bottom() + 2 * fm.height() + 2), unit);
    }

private:
    std::vector<double> m_times;
    std::vector<Plot> m_plots;
};

}  // namespace

void MainWindow::driveSizing() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Motion Profile"), tr("A drive train is sized in an assembly."));
        return;
    }
    const auto models = ctrl3d::io::motionModelsOf(m_document);
    if (models.empty()) {
        QMessageBox::information(this, tr("Motion Profile"), tr("Keep a drive train first (Motion > Drive Train), then size it over a move."));
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Motion Profile"));
    dialog.resize(1180, 760);
    auto* layout = new QVBoxLayout(&dialog);
    auto* split = new QSplitter(Qt::Horizontal, &dialog);
    layout->addWidget(split, 1);
    auto* side = new QWidget(split);
    auto* sideLayout = new QVBoxLayout(side);
    sideLayout->setContentsMargins(0, 0, 6, 0);
    auto* form = new QFormLayout;
    sideLayout->addLayout(form);
    auto* model = new QComboBox(side);
    for (const auto& m : models) model->addItem(QString::fromStdString(m.name));
    form->addRow(tr("Drive train:"), model);
    auto* element = new QComboBox(side);
    form->addRow(tr("Moving:"), element);
    const auto number = [&](double low, double high, int decimals, double value) {
        auto* box = new QDoubleSpinBox(side);
        box->setRange(low, high);
        box->setDecimals(decimals);
        box->setValue(value);
        return box;
    };
    auto* distance = number(0, 1e9, 1, 200);
    form->addRow(tr("Distance:"), distance);
    auto* speed = number(0.0001, 1e6, 3, 0.5);
    form->addRow(tr("Speed:"), speed);
    auto* accel = number(0, 1e6, 2, 5);
    accel->setSpecialValueText(tr("from the ramp"));
    form->addRow(tr("Acceleration:"), accel);
    auto* ramp = number(0, 1000, 3, 0.2);
    ramp->setSuffix(QStringLiteral(" s"));
    form->addRow(tr("Ramp time:"), ramp);
    auto* jerk = number(0, 1e7, 1, 0);
    jerk->setSpecialValueText(tr("trapezoid"));
    form->addRow(tr("Jerk (S-curve):"), jerk);
    auto* run = number(0, 1e6, 2, 0);
    run->setSuffix(QStringLiteral(" s"));
    run->setSpecialValueText(tr("by distance"));
    run->setToolTip(tr("Run this long at speed instead of a distance: a winder, a conveyor"));
    form->addRow(tr("Run at speed:"), run);
    auto* dwell = number(0, 1000, 2, 0.5);
    dwell->setSuffix(QStringLiteral(" s"));
    form->addRow(tr("Dwell:"), dwell);
    auto* back = new QCheckBox(tr("There and back"), side);
    back->setChecked(true);
    form->addRow(QString(), back);
    auto* cycles = new QSpinBox(side);
    cycles->setRange(1, 1000);
    form->addRow(tr("Cycles:"), cycles);
    auto* summary = new QLabel(side);
    summary->setWordWrap(true);
    summary->setTextFormat(Qt::RichText);
    summary->setTextInteractionFlags(Qt::TextSelectableByMouse);
    sideLayout->addWidget(summary, 1, Qt::AlignTop);
    auto* right = new QWidget(split);
    auto* rightLayout = new QVBoxLayout(right);
    rightLayout->setContentsMargins(6, 0, 0, 0);
    auto* charts = new TimeCharts(right);
    rightLayout->addWidget(charts, 3);
    auto* table = new QTableWidget(right);
    table->setColumnCount(7);
    table->setHorizontalHeaderLabels({tr("Tag"), tr("Peak in"), tr("RMS in"), tr("Peak out"), tr("RMS out"), tr("Peak speed"), tr("Use")});
    table->verticalHeader()->setVisible(false);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setAlternatingRowColors(true);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    rightLayout->addWidget(table, 1);
    split->setStretchFactor(0, 0);
    split->setStretchFactor(1, 1);
    split->setSizes({340, 840});

    mo::Sizing last;
    bool linear = true;
    // The units follow the moving element: linear in mm and m/s, rotary in revolutions and min-1.
    const auto units = [&] {
        const mo::Model& m = models[std::max(0, model->currentIndex())];
        const auto solved = mo::solve(m);
        linear = true;
        const QString tag = element->currentData().toString();
        for (std::size_t i = 0; i < m.elements.size() && i < solved.elements.size(); ++i) {
            if (QString::fromStdString(m.elements[i].tag) == tag) linear = solved.elements[i].out.linear;
        }
        distance->setSuffix(linear ? QStringLiteral(" mm") : tr(" rev"));
        speed->setSuffix(linear ? QStringLiteral(" m/s") : QStringLiteral(" min⁻¹"));
        accel->setSuffix(linear ? QStringLiteral(" m/s²") : QStringLiteral(" rad/s²"));
        jerk->setSuffix(linear ? QStringLiteral(" m/s³") : QStringLiteral(" rad/s³"));
    };
    const auto fillElements = [&] {
        element->blockSignals(true);
        element->clear();
        const mo::Model& m = models[std::max(0, model->currentIndex())];
        for (const auto& e : m.elements) {
            if (e.type == mo::ElementType::Motor) continue;
            element->addItem(QStringLiteral("%1 %2").arg(QString::fromStdString(e.tag), QCoreApplication::translate("Motion", mo::typeName(e.type).c_str())),
                             QString::fromStdString(e.tag));
        }
        // The working end by default.
        for (int i = element->count() - 1; i >= 0; --i) {
            const std::string tag = element->itemData(i).toString().toStdString();
            for (const auto& e : m.elements) {
                if (e.tag == tag && (e.type == mo::ElementType::LinearLoad || e.type == mo::ElementType::RotaryLoad || e.type == mo::ElementType::Winder ||
                                     e.type == mo::ElementType::Roll))
                    element->setCurrentIndex(i);
            }
        }
        element->blockSignals(false);
        units();
    };
    const auto compute = [&] {
        const mo::Model& m = models[std::max(0, model->currentIndex())];
        mo::MoveProfile p;
        p.element = element->currentData().toString().toStdString();
        p.distance = distance->value();
        p.speed = speed->value();
        p.accel = accel->value();
        p.ramp = ramp->value();
        p.jerk = jerk->value();
        p.run = run->value();
        p.dwell = dwell->value();
        p.back = back->isChecked();
        p.cycles = cycles->value();
        last = mo::size(m, p);
        if (!last.problems.empty()) {
            summary->setText(QStringLiteral("<b>%1</b>").arg(QString::fromStdString(last.problems.front()).toHtmlEscaped()));
            charts->set({}, {});
            table->setRowCount(0);
            return;
        }
        std::vector<double> t, pos, v, n, torque, power, dia, tension;
        for (const auto& s : last.samples) {
            t.push_back(s.t), pos.push_back(s.position), v.push_back(s.speed), n.push_back(s.motorSpeed), torque.push_back(s.motorTorque);
            power.push_back(s.motorPower / 1000.0), dia.push_back(s.diameter), tension.push_back(s.tension);
        }
        const mo::Element* motor = nullptr;
        for (const auto& e : m.elements) {
            if (e.type == mo::ElementType::Motor && motor == nullptr) motor = &e;
        }
        std::vector<TimeCharts::Line> limits;
        if (motor != nullptr) {
            const double mn = 9550.0 * motor->param("P") / std::max(1.0, motor->param("nN"));
            const double mmax = motor->param("Mmax") > 0.0 ? motor->param("Mmax") : 2.5 * mn;
            const QColor warn = Theme::active();
            limits = {{tr("rated"), mn, warn}, {tr("maximum"), mmax, QColor(0xD0, 0x3B, 0x3B)}, {QString(), -mn, warn}, {QString(), -mmax, QColor(0xD0, 0x3B, 0x3B)}};
        }
        std::vector<TimeCharts::Plot> plots;
        const QColor blue(0x2F, 0x6F, 0xB5), green(0x2E, 0x9E, 0x4F), violet(0x7A, 0x4F, 0xB5);
        plots.push_back({tr("Speed of %1").arg(QString::fromStdString(last.element)), linear ? QStringLiteral("m/s") : QStringLiteral("min⁻¹"), v, blue, {}});
        plots.push_back({tr("Position"), linear ? QStringLiteral("mm") : tr("rev"), pos, blue.lighter(130), {}});
        plots.push_back({tr("Motor speed"), QStringLiteral("min⁻¹"), n, green, {}});
        plots.push_back({tr("Motor torque"), QStringLiteral("Nm"), torque, Theme::active().darker(110), limits});
        plots.push_back({tr("Motor power"), QStringLiteral("kW"), power, violet, {}});
        if (!dia.empty() && dia.front() > 0.0) {
            plots.push_back({tr("Roll diameter"), QStringLiteral("mm"), dia, QColor(0x8A, 0x6A, 0x3A), {}});
            plots.push_back({tr("Web tension"), QStringLiteral("N"), tension, QColor(0x3A, 0x8A, 0x8A), {}});
        }
        charts->set(t, plots);
        QString text = tr("Cycle %1 s.").arg(last.cycleTime, 0, 'f', 3);
        text += QStringLiteral("<br>") + tr("Motor: peak torque %1 Nm, RMS %2 Nm; speed up to %3 min⁻¹ (mean %4).")
                                              .arg(last.peakTorque, 0, 'f', 2)
                                              .arg(last.rmsTorque, 0, 'f', 2)
                                              .arg(qRound(last.peakSpeed))
                                              .arg(qRound(last.meanSpeed));
        text += QStringLiteral("<br>") + tr("Power: peak %1 kW, mean %2 kW.").arg(last.peakPower / 1000.0, 0, 'f', 3).arg(last.meanPower / 1000.0, 0, 'f', 3);
        text += QStringLiteral("<br>") + tr("Inertia at the motor: its own %1 kgm², the load's %2 kgm² (ratio %3).")
                                              .arg(last.motorInertia, 0, 'g', 3)
                                              .arg(last.loadInertia, 0, 'g', 3)
                                              .arg(last.inertiaRatio, 0, 'f', 2);
        if (last.regenEnergy > 0.0) {
            text += QStringLiteral("<br>") + tr("Braking: %1 J per cycle, up to %2 W (a braking resistor).")
                                                  .arg(last.regenEnergy, 0, 'f', 1)
                                                  .arg(qRound(last.regenPeak));
        }
        for (const auto& w : last.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
        if (last.warnings.empty()) text += QStringLiteral("<br>") + tr("Every element within its ratings.");
        summary->setText(text);
        table->setRowCount(static_cast<int>(last.elements.size()));
        int row = 0;
        for (const auto& e : last.elements) {
            const QString inUnit = e.linearIn ? QStringLiteral(" N") : QStringLiteral(" Nm"), outUnit = e.linearOut ? QStringLiteral(" N") : QStringLiteral(" Nm");
            const QStringList cells{QString::fromStdString(e.tag),
                                    QString::number(e.peakIn, 'g', 4) + inUnit,
                                    QString::number(e.rmsIn, 'g', 4) + inUnit,
                                    QString::number(e.peakOut, 'g', 4) + outUnit,
                                    QString::number(e.rmsOut, 'g', 4) + outUnit,
                                    QString::number(e.peakSpeedIn, 'g', 4) + (e.linearIn ? QStringLiteral(" m/s") : QStringLiteral(" min⁻¹")),
                                    e.use > 0.0 ? QStringLiteral("%1 %").arg(qRound(e.use * 100.0)) : QString()};
            for (int c = 0; c < cells.size(); ++c) {
                auto* item = new QTableWidgetItem(cells[c]);
                if (!e.warnings.empty()) item->setForeground(QColor(0xD0, 0x3B, 0x3B));
                if (!e.warnings.empty()) item->setToolTip(QString::fromStdString(e.warnings.front()));
                table->setItem(row, c, item);
            }
            ++row;
        }
    };
    // Computed again a moment after a change.
    QTimer later;
    later.setSingleShot(true);
    later.setInterval(150);
    connect(&later, &QTimer::timeout, &dialog, compute);
    const auto again = [&] { later.start(); };
    connect(model, &QComboBox::currentIndexChanged, &dialog, [&] {
        fillElements();
        again();
    });
    connect(element, &QComboBox::currentIndexChanged, &dialog, [&] {
        units();
        again();
    });
    for (QDoubleSpinBox* box : {distance, speed, accel, ramp, jerk, run, dwell}) connect(box, &QDoubleSpinBox::valueChanged, &dialog, again);
    connect(cycles, &QSpinBox::valueChanged, &dialog, again);
    connect(back, &QCheckBox::toggled, &dialog, again);
    fillElements();
    if (!linear) {
        distance->setValue(10);
        speed->setValue(1000);
        accel->setValue(200);
    }
    compute();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QPushButton* csv = buttons->addButton(tr("Export CSV..."), QDialogButtonBox::ActionRole);
    connect(csv, &QPushButton::clicked, &dialog, [&] {
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Motion Profile"), QStringLiteral("sizing.csv"), tr("CSV (*.csv)"));
        if (path.isEmpty()) return;
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) return;
        QTextStream out(&file);
        out << "t [s];position;speed;accel;motor speed [min-1];motor torque [Nm];motor power [W];diameter [mm];tension [N]\n";
        for (const auto& s : last.samples) {
            out << s.t << ';' << s.position << ';' << s.speed << ';' << s.accel << ';' << s.motorSpeed << ';' << s.motorTorque << ';' << s.motorPower << ';'
                << s.diameter << ';' << s.tension << '\n';
        }
    });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}
