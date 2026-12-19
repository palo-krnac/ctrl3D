// The G-code window: a CNC program run on the assembly's machine - its axes bound to joints, the
// program read and planned as a controller would, played and stepped line by line in the view with
// the toolpath, the line in the text, the axes' speeds, accelerations and forces, travel beyond the
// axes.

#include "MainWindow.h"

#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSlider>
#include <QSplitter>
#include <QStatusBar>
#include <QTableWidget>
#include <QTextBlock>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>
#include <memory>

#include "ctrl3d/core/GCodeJob.h"
#include "ctrl3d/core/History.h"

namespace gc = ctrl3d::core::gcode;
namespace st = ctrl3d::core::study;

void MainWindow::gcodeRun() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || m_document.joints().empty()) {
        QMessageBox::information(this, tr("G-code"), tr("A G-code program moves a machine's joints: open an assembly with joints first."));
        return;
    }
    // The job kept in the assembly, if there is one.
    gc::Job job;
    for (const auto& [key, value] : m_document.properties()) {
        if (key.rfind(gc::kJobProperty, 0) == 0) {
            if (auto j = gc::jobFromText(value)) {
                job = *j;
                break;
            }
        }
    }
    if (job.axes.empty()) {
        // A first guess: joints named X, Y, Z... are those axes.
        for (const auto& j : m_document.joints()) {
            if (j.name.size() == 1 && gc::axisIndex(j.name[0]) >= 0) job.axes.push_back({gc::axisIndex(j.name[0]), j.id, 1.0, 0.0});
        }
    }

    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("G-code"));
    dialog->setModal(false);
    dialog->resize(1120, 720);
    auto* layout = new QVBoxLayout(dialog);
    auto* top = new QHBoxLayout;
    auto* name = new QLineEdit(QString::fromStdString(job.name), dialog);
    auto* dialect = new QComboBox(dialog);
    dialect->addItem(QStringLiteral("LinuxCNC (ISO / RS-274)"), static_cast<int>(gc::Dialect::LinuxCNC));
    dialect->addItem(QStringLiteral("Fanuc"), static_cast<int>(gc::Dialect::Fanuc));
    dialect->addItem(QStringLiteral("Marlin (3D printer)"), static_cast<int>(gc::Dialect::Marlin));
    dialect->setCurrentIndex(static_cast<int>(job.dialect));
    auto* open = new QPushButton(tr("Open File..."), dialog);
    auto* planButton = new QPushButton(tr("Plan"), dialog);
    top->addWidget(new QLabel(tr("Name:"), dialog));
    top->addWidget(name);
    top->addWidget(new QLabel(tr("Dialect:"), dialog));
    top->addWidget(dialect);
    top->addWidget(open);
    top->addStretch();
    top->addWidget(planButton);
    layout->addLayout(top);

    auto* split = new QSplitter(Qt::Horizontal, dialog);
    auto* text = new QPlainTextEdit(dialog);
    text->setPlainText(QString::fromStdString(job.text));
    QFont mono(QStringLiteral("monospace"));
    mono.setStyleHint(QFont::Monospace);
    text->setFont(mono);
    text->setLineWrapMode(QPlainTextEdit::NoWrap);
    split->addWidget(text);
    auto* right = new QWidget(dialog);
    auto* rightLayout = new QVBoxLayout(right);
    rightLayout->setContentsMargins(0, 0, 0, 0);
    auto* axesTable = new QTableWidget(gc::kAxes, 8, right);
    axesTable->setHorizontalHeaderLabels({tr("Joint"), tr("Scale"), tr("Offset"), tr("Speed mm/s"), tr("Accel. mm/s²"), tr("Jerk mm/s³"), tr("Mass kg"),
                                          tr("Friction N")});
    QStringList axisNames;
    for (int a = 0; a < gc::kAxes; ++a) axisNames << QString::fromLatin1(gc::axisName(a));
    axesTable->setVerticalHeaderLabels(axisNames);
    axesTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    std::vector<QComboBox*> axisJoint(gc::kAxes);
    std::vector<std::array<QDoubleSpinBox*, 7>> axisValues(gc::kAxes);
    for (int a = 0; a < gc::kAxes; ++a) {
        auto* combo = new QComboBox(axesTable);
        combo->addItem(tr("(none)"), 0ull);
        for (const auto& j : m_document.joints()) combo->addItem(QString::fromStdString(j.name), static_cast<qulonglong>(j.id));
        const gc::AxisJoint* bound = nullptr;
        for (const auto& b : job.axes) {
            if (b.axis == a) bound = &b;
        }
        if (bound) combo->setCurrentIndex(std::max(0, combo->findData(static_cast<qulonglong>(bound->joint))));
        axesTable->setCellWidget(a, 0, combo);
        axisJoint[static_cast<std::size_t>(a)] = combo;
        const gc::Axis& x = job.machine.axes[static_cast<std::size_t>(a)];
        const double values[7] = {bound ? bound->scale : 1.0, bound ? bound->offset : 0.0, x.speed, x.accel, x.jerk, x.mass, x.friction};
        for (int c = 0; c < 7; ++c) {
            auto* spin = new QDoubleSpinBox(axesTable);
            spin->setRange(c <= 1 ? -1e6 : 0.0, 1e7);
            spin->setDecimals(c <= 1 ? 4 : 1);
            spin->setValue(values[c]);
            spin->setFrame(false);
            axesTable->setCellWidget(a, c + 1, spin);
            axisValues[static_cast<std::size_t>(a)][static_cast<std::size_t>(c)] = spin;
        }
    }
    axesTable->setMinimumHeight(250);
    rightLayout->addWidget(axesTable);
    auto* toolBox = new QGroupBox(tr("Tool"), right);
    auto* toolForm = new QFormLayout(toolBox);
    auto* tool = new QComboBox(toolBox);
    tool->addItem(tr("(none)"), 0ull);
    for (const auto& c : m_document.components()) tool->addItem(QString::fromStdString(c.name), static_cast<qulonglong>(c.id));
    tool->setCurrentIndex(std::max(0, tool->findData(static_cast<qulonglong>(job.tool))));
    toolForm->addRow(tr("Component:"), tool);
    auto* tipRow = new QHBoxLayout;
    std::array<QDoubleSpinBox*, 3> tip{};
    for (int i = 0; i < 3; ++i) {
        tip[static_cast<std::size_t>(i)] = new QDoubleSpinBox(toolBox);
        tip[static_cast<std::size_t>(i)]->setRange(-1e6, 1e6);
        tip[static_cast<std::size_t>(i)]->setDecimals(2);
        tip[static_cast<std::size_t>(i)]->setValue(job.tip[static_cast<std::size_t>(i)]);
        tipRow->addWidget(tip[static_cast<std::size_t>(i)]);
    }
    toolForm->addRow(tr("Tip (its own x y z):"), tipRow);
    auto* rapid = new QDoubleSpinBox(toolBox);
    rapid->setRange(0, 1e5);
    rapid->setSuffix(tr(" mm/s"));
    rapid->setValue(job.machine.rapid);
    rapid->setSpecialValueText(tr("each axis at its top"));
    toolForm->addRow(tr("Rapid:"), rapid);
    auto* corner = new QDoubleSpinBox(toolBox);
    corner->setRange(0, 10);
    corner->setDecimals(3);
    corner->setSuffix(QStringLiteral(" mm"));
    corner->setValue(job.machine.cornerTolerance);
    toolForm->addRow(tr("Corner tolerance:"), corner);
    rightLayout->addWidget(toolBox);
    auto* report = new QLabel(right);
    report->setWordWrap(true);
    report->setTextFormat(Qt::RichText);
    report->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    report->setTextInteractionFlags(Qt::TextSelectableByMouse);
    rightLayout->addWidget(report, 1);
    split->addWidget(right);
    split->setStretchFactor(0, 1);
    split->setStretchFactor(1, 1);
    layout->addWidget(split, 1);

    auto* transport = new QHBoxLayout;
    auto* play = new QPushButton(tr("Play"), dialog);
    auto* back = new QPushButton(tr("◀ Line"), dialog);
    auto* forward = new QPushButton(tr("Line ▶"), dialog);
    auto* slider = new QSlider(Qt::Horizontal, dialog);
    auto* timeLabel = new QLabel(dialog);
    timeLabel->setMinimumWidth(260);
    transport->addWidget(play);
    transport->addWidget(back);
    transport->addWidget(forward);
    transport->addWidget(slider, 1);
    transport->addWidget(timeLabel);
    layout->addLayout(transport);
    auto* bottom = new QHBoxLayout;
    auto* keep = new QPushButton(tr("Keep in Assembly"), dialog);
    auto* hold = new QPushButton(tr("Keep Where It Stands"), dialog);
    auto* close = new QPushButton(tr("Close"), dialog);
    bottom->addWidget(keep);
    bottom->addWidget(hold);
    bottom->addStretch();
    bottom->addWidget(close);
    layout->addLayout(bottom);

    struct Live {
        gc::Job job;
        gc::JobRun run;
        std::vector<std::array<double, 3>> trail;  // the tool's tip, frame by frame
        QTimer timer;
        bool planned = false;
    };
    auto live = std::make_shared<Live>();
    const auto readJob = [=] {
        gc::Job j;
        j.name = name->text().trimmed().isEmpty() ? std::string("G-code") : name->text().trimmed().toStdString();
        j.dialect = static_cast<gc::Dialect>(dialect->currentData().toInt());
        j.text = text->toPlainText().toStdString();
        j.machine.rapid = rapid->value();
        j.machine.cornerTolerance = corner->value();
        for (int a = 0; a < gc::kAxes; ++a) {
            const auto& v = axisValues[static_cast<std::size_t>(a)];
            gc::Axis& x = j.machine.axes[static_cast<std::size_t>(a)];
            x.speed = std::max(0.001, v[2]->value());
            x.accel = std::max(0.001, v[3]->value());
            x.jerk = v[4]->value();
            x.mass = v[5]->value();
            x.friction = v[6]->value();
            const auto joint = axisJoint[static_cast<std::size_t>(a)]->currentData().toULongLong();
            if (joint != 0) j.axes.push_back({a, joint, v[0]->value(), v[1]->value()});
        }
        j.tool = tool->currentData().toULongLong();
        j.tip = {tip[0]->value(), tip[1]->value(), tip[2]->value()};
        return j;
    };
    const auto showAt = [=, this](int k) {
        if (!live->planned || live->run.timeline.frames.empty()) return;
        k = std::clamp(k, 0, static_cast<int>(live->run.timeline.frames.size()) - 1);
        const st::Frame& f = live->run.timeline.frames[static_cast<std::size_t>(k)];
        previewJoints(st::jointsAt(m_document.joints(), f));
        // The line in the text.
        QTextEdit::ExtraSelection sel;
        sel.format.setBackground(QColor(0xFF, 0xD8, 0x9A));
        sel.format.setProperty(QTextFormat::FullWidthSelection, true);
        const QTextBlock block = text->document()->findBlockByNumber(std::max(0, f.line - 1));
        sel.cursor = QTextCursor(block);
        text->setExtraSelections({sel});
        QTextCursor c(block);
        text->setTextCursor(c);
        text->centerCursor();
        // The toolpath: what is done, what is to come.
        if (!live->trail.empty()) {
            std::vector<QVector3D> done, rest;
            const std::size_t at = std::min(static_cast<std::size_t>(k), live->trail.size() - 1);
            for (std::size_t i = 0; i < live->trail.size(); ++i) {
                const QVector3D p(static_cast<float>(live->trail[i][0]), static_cast<float>(live->trail[i][1]), static_cast<float>(live->trail[i][2]));
                if (i <= at) done.push_back(p);
                if (i >= at) rest.push_back(p);
            }
            std::vector<std::vector<QVector3D>> lines;
            if (done.size() > 1) lines.push_back(done);
            // The tip: a small cross.
            const QVector3D t = done.empty() ? rest.front() : done.back();
            lines.push_back({t - QVector3D(6, 0, 0), t + QVector3D(6, 0, 0)});
            lines.push_back({t - QVector3D(0, 0, 6), t + QVector3D(0, 0, 6)});
            lines.push_back({t - QVector3D(0, 6, 0), t + QVector3D(0, 6, 0)});
            const QString code = block.text().trimmed();
            m_viewport->setDeformedShape(std::move(lines), tr("N%1  %2").arg(f.line).arg(code));
        }
        timeLabel->setText(tr("%1 / %2 s   line %3   F %4 mm/min")
                               .arg(f.t, 0, 'f', 2)
                               .arg(live->run.timeline.duration, 0, 'f', 2)
                               .arg(f.line)
                               .arg(f.speed * 60.0, 0, 'f', 0));
    };
    const auto planNow = [=, this] {
        live->timer.stop();
        play->setText(tr("Play"));
        live->job = readJob();
        live->run = gc::jobRun(live->job, m_document.joints(), 30.0);
        live->planned = true;
        live->trail.clear();
        if (live->job.tool != 0) {
            for (const auto& f : live->run.timeline.frames) {
                const auto now = st::componentsAt(m_document.components(), m_document.joints(), f);
                for (const auto& c : now) {
                    if (c.id == live->job.tool) live->trail.push_back(c.placement.apply(live->job.tip));
                }
            }
        }
        const auto& r = live->run.run;
        const auto& p = live->run.program;
        QString html;
        if (!p.problems.empty()) {
            html += QStringLiteral("<b style='color:#c0392b'>%1</b><br>").arg(tr("Cannot run:"));
            for (std::size_t i = 0; i < p.problems.size() && i < 12; ++i) html += QString::fromStdString(p.problems[i]).toHtmlEscaped() + QStringLiteral("<br>");
        }
        html += tr("<b>%1 s</b> - feed %2 s, rapid %3 s, dwell %4 s; %5 moves, path %6 mm")
                    .arg(r.duration, 0, 'f', 2)
                    .arg(r.feedTime, 0, 'f', 2)
                    .arg(r.rapidTime, 0, 'f', 2)
                    .arg(r.dwellTime, 0, 'f', 2)
                    .arg(p.moves.size())
                    .arg(r.distance, 0, 'f', 0);
        html += QStringLiteral("<table cellspacing='6'><tr><th></th><th>%1</th><th>%2</th><th>%3</th><th>%4</th></tr>")
                    .arg(tr("speed"), tr("accel."), tr("force"), tr("from - to"));
        for (int a = 0; a < gc::kAxes; ++a) {
            if (!r.used[static_cast<std::size_t>(a)]) continue;
            const auto& l = r.loads[static_cast<std::size_t>(a)];
            html += QStringLiteral("<tr><td><b>%1</b></td><td>%2 mm/s</td><td>%3 mm/s²</td><td>%4 N</td><td>%5 .. %6</td></tr>")
                        .arg(QString::fromLatin1(gc::axisName(a)))
                        .arg(l.speed, 0, 'f', 1)
                        .arg(l.accel, 0, 'f', 0)
                        .arg(l.force, 0, 'f', 1)
                        .arg(std::fabs(l.low) < 0.005 ? 0.0 : l.low, 0, 'f', 2)
                        .arg(std::fabs(l.high) < 0.005 ? 0.0 : l.high, 0, 'f', 2);
        }
        html += QStringLiteral("</table>");
        if (!r.overtravel.empty()) {
            html += QStringLiteral("<b style='color:#c0392b'>%1</b><br>").arg(tr("Beyond the travel:"));
            for (const auto& o : r.overtravel) html += QString::fromStdString(o).toHtmlEscaped() + QStringLiteral("<br>");
        }
        for (std::size_t i = 0; i < p.warnings.size() && i < 8; ++i) html += QStringLiteral("<span style='color:#7f6000'>%1</span><br>").arg(QString::fromStdString(p.warnings[i]).toHtmlEscaped());
        report->setText(html);
        slider->setRange(0, std::max(0, static_cast<int>(live->run.timeline.frames.size()) - 1));
        slider->setValue(0);
        showAt(0);
    };
    connect(planButton, &QPushButton::clicked, dialog, planNow);
    connect(open, &QPushButton::clicked, dialog, [=] {
        const QString path = QFileDialog::getOpenFileName(dialog, tr("Open G-code"), QString(), tr("G-code (*.ngc *.nc *.gcode *.tap *.cnc *.txt);;All files (*)"));
        if (path.isEmpty()) return;
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly)) return;
        text->setPlainText(QString::fromUtf8(f.readAll()));
        planNow();
    });
    connect(slider, &QSlider::valueChanged, dialog, showAt);
    connect(&live->timer, &QTimer::timeout, dialog, [=] {
        if (slider->value() >= slider->maximum()) {
            live->timer.stop();
            play->setText(tr("Play"));
            return;
        }
        slider->setValue(slider->value() + 1);
    });
    connect(play, &QPushButton::clicked, dialog, [=] {
        if (!live->planned) planNow();
        if (live->timer.isActive()) {
            live->timer.stop();
            play->setText(tr("Play"));
        } else {
            if (slider->value() >= slider->maximum()) slider->setValue(0);
            live->timer.start(33);
            play->setText(tr("Pause"));
        }
    });
    // A line at a time: to the end of the next (or the previous) line that moves.
    const auto stepLine = [=](int direction) {
        if (!live->planned) planNow();
        const auto& frames = live->run.timeline.frames;
        if (frames.empty()) return;
        int k = slider->value();
        const int here = frames[static_cast<std::size_t>(k)].line;
        if (direction > 0) {
            while (k + 1 < static_cast<int>(frames.size()) && frames[static_cast<std::size_t>(k + 1)].line == here) ++k;
            if (k + 1 < static_cast<int>(frames.size())) {
                const int next = frames[static_cast<std::size_t>(k + 1)].line;
                ++k;
                while (k + 1 < static_cast<int>(frames.size()) && frames[static_cast<std::size_t>(k + 1)].line == next) ++k;
            }
        } else {
            while (k > 0 && frames[static_cast<std::size_t>(k - 1)].line == here) --k;
            if (k > 0) --k;
        }
        slider->setValue(k);
    };
    connect(forward, &QPushButton::clicked, dialog, [=] { stepLine(1); });
    connect(back, &QPushButton::clicked, dialog, [=] { stepLine(-1); });
    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        const gc::Job j = readJob();
        auto properties = m_document.properties();
        properties[std::string(gc::kJobProperty) + j.name] = gc::jobText(j);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "G-code " + j.name));
        statusBar()->showMessage(tr("G-code job kept: %1").arg(QString::fromStdString(j.name)), 6000);
    });
    connect(hold, &QPushButton::clicked, dialog, [=, this] {
        if (!live->planned || live->run.timeline.frames.empty()) return;
        const auto& f = live->run.timeline.frames[static_cast<std::size_t>(slider->value())];
        execute(std::make_unique<ctrl3d::core::SetJointsCommand>(st::jointsAt(m_document.joints(), f), "G-code line " + std::to_string(f.line)));
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this, live] {
        live->timer.stop();
        m_viewport->setDeformedShape({}, QString());
        previewJoints(m_document.joints());
    });
    dialog->show();
    if (!job.text.empty()) planNow();
}
