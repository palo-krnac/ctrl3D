// The Motion Study window: the assembly moving over time in the view - its joints driven by a drive
// train's move, or through its poses - played, stepped and scrubbed, checked for collisions frame
// by frame, filmed as a video.
#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPainter>
#include <QPointer>
#include <QProgressDialog>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QStatusBar>
#include <QTableWidget>
#include <QTimer>
#include <QToolButton>
#include <QRegularExpression>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>

#include "Icons.h"
#include "Theme.h"
#include "VideoWriter.h"
#include "ctrl3d/io/RobotFiles.h"
#include "Viewport.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/view/Video.h"

namespace st = ctrl3d::core::study;
namespace mo = ctrl3d::core::motion;

void MainWindow::motionStudy() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Motion Study"), tr("A motion study is made in an assembly."));
        return;
    }
    if (m_document.joints().empty()) {
        QMessageBox::information(this, tr("Motion Study"),
                                 tr("The assembly has no joints to move: add joints (Motion > Revolute, Prismatic), or lay out a linear axis, "
                                    "which gets its joints."));
        return;
    }
    stopJointPlay();
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Motion Study"));
    dialog->setModal(false);
    dialog->resize(560, 680);
    auto* layout = new QVBoxLayout(dialog);

    // ---- What moves it ----
    struct State {
        st::Study study;
        st::Timeline line;
        std::vector<mo::Model> drives;
        double time = 0.0;
        double speedFactor = 1.0;
        QTimer timer;
        // The sensors and what they see through the motion, frame by frame.
        std::vector<ctrl3d::core::sensor::PlacedSensor> sensors;
        std::vector<ctrl3d::geom::SensorTrack> tracks;
    };
    auto state = std::make_shared<State>();
    state->drives = ctrl3d::io::motionModelsOf(m_document);
    for (const auto& [key, value] : m_document.properties()) {
        if (key.rfind(st::kStudyProperty, 0) == 0) {
            if (auto kept = st::studyFromText(value)) {
                state->study = *kept;
                break;
            }
        }
    }
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* name = new QComboBox(dialog);
    name->setEditable(true);
    for (const auto& [key, value] : m_document.properties()) {
        if (key.rfind(st::kStudyProperty, 0) == 0) name->addItem(QString::fromStdString(key.substr(std::string(st::kStudyProperty).size())));
    }
    name->setCurrentText(QString::fromStdString(state->study.name));
    form->addRow(tr("Study:"), name);
    auto* source = new QComboBox(dialog);
    source->addItem(tr("Through the poses"), QString());
    for (const auto& d : state->drives) source->addItem(tr("Drive train %1").arg(QString::fromStdString(d.name)), QString::fromStdString(d.name));
    for (const auto& p : ctrl3d::io::programsOf(m_document))
        source->addItem(tr("Robot program %1").arg(QString::fromStdString(p.name)), QStringLiteral("program:") + QString::fromStdString(p.name));
    // The frames of a study: by its drive, its robot program or through the poses.
    const auto lineOf = [this](const st::Study& study, const mo::Model* m) {
        if (!study.program.empty()) {
            for (const auto& p : ctrl3d::io::programsOf(m_document)) {
                if (p.name != study.program) continue;
                std::string error;
                if (auto line = ctrl3d::io::programTimeline(m_document, p, study.fps, nullptr, &error, gravity())) return *line;
                st::Timeline bad;
                bad.problems.push_back(error);
                return bad;
            }
        }
        return m != nullptr ? st::timeline(study, *m) : st::posesTimeline(m_document.joints(), m_document.poses(), study.fps, &m_document.components());
    };
    form->addRow(tr("Moved by:"), source);
    const auto number = [&](double low, double high, int decimals, double value, const QString& suffix = QString()) {
        auto* box = new QDoubleSpinBox(dialog);
        box->setRange(low, high);
        box->setDecimals(decimals);
        box->setValue(value);
        box->setSuffix(suffix);
        box->setKeyboardTracking(false);
        return box;
    };
    auto* profileBox = new QGroupBox(tr("The move"), dialog);
    auto* profileForm = new QFormLayout(profileBox);
    auto* element = new QComboBox(profileBox);
    profileForm->addRow(tr("Moving:"), element);
    const mo::MoveProfile& p0 = state->study.profile;
    auto* distance = number(0, 1e9, 1, p0.distance);
    profileForm->addRow(tr("Distance:"), distance);
    auto* speed = number(0.0001, 1e6, 3, p0.speed);
    profileForm->addRow(tr("Speed:"), speed);
    auto* accel = number(0, 1e6, 2, p0.accel);
    profileForm->addRow(tr("Acceleration:"), accel);
    auto* jerk = number(0, 1e7, 1, p0.jerk);
    jerk->setSpecialValueText(tr("trapezoid"));
    profileForm->addRow(tr("Jerk (S-curve):"), jerk);
    auto* run = number(0, 1e6, 2, p0.run, QStringLiteral(" s"));
    run->setSpecialValueText(tr("by distance"));
    profileForm->addRow(tr("Run at speed:"), run);
    auto* dwell = number(0, 1000, 2, p0.dwell, QStringLiteral(" s"));
    profileForm->addRow(tr("Dwell:"), dwell);
    auto* back = new QCheckBox(tr("There and back"), profileBox);
    back->setChecked(p0.back);
    profileForm->addRow(QString(), back);
    auto* cycles = new QSpinBox(profileBox);
    cycles->setRange(1, 1000);
    cycles->setValue(p0.cycles);
    profileForm->addRow(tr("Cycles:"), cycles);
    layout->addWidget(profileBox);

    // ---- Which joints it drives ----
    auto* bindBox = new QGroupBox(tr("Joints it drives"), dialog);
    auto* bindLayout = new QVBoxLayout(bindBox);
    auto* bindings = new QTableWidget(0, 5, bindBox);
    bindings->setHorizontalHeaderLabels({tr("Joint"), tr("Element"), tr("Follows"), tr("Scale"), tr("Offset")});
    bindings->verticalHeader()->setVisible(false);
    bindings->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    bindings->setMinimumHeight(110);
    bindLayout->addWidget(bindings);
    auto* bindButtons = new QHBoxLayout;
    auto* addBind = new QPushButton(Icons::get("plus"), tr("Add"), bindBox);
    auto* removeBind = new QPushButton(Icons::get("trash"), tr("Remove"), bindBox);
    bindButtons->addWidget(addBind);
    bindButtons->addWidget(removeBind);
    auto* rollsBelts = new QPushButton(tr("Rolls && Belts..."), bindBox);
    rollsBelts->setToolTip(tr("A winder's roll growing with its diameter, a belt's marks (cleats, a seam) carried round its pulleys"));
    bindButtons->addWidget(rollsBelts);
    bindButtons->addStretch(1);
    bindLayout->addLayout(bindButtons);
    layout->addWidget(bindBox);

    // ---- The timeline ----
    auto* timeBox = new QGroupBox(tr("Timeline"), dialog);
    auto* timeLayout = new QVBoxLayout(timeBox);
    auto* slider = new QSlider(Qt::Horizontal, timeBox);
    timeLayout->addWidget(slider);
    auto* controls = new QHBoxLayout;
    const auto tool = [&](const char* icon, const QString& tip) {
        auto* b = new QToolButton(timeBox);
        b->setIcon(Icons::get(QString::fromLatin1(icon)));
        b->setToolTip(tip);
        b->setAutoRaise(true);
        controls->addWidget(b);
        return b;
    };
    QToolButton* start = tool("player-skip-back", tr("To the start"));
    QToolButton* stepBack = tool("player-track-prev", tr("A frame back"));
    QToolButton* play = tool("player-play", tr("Play"));
    play->setCheckable(true);
    QToolButton* stepOn = tool("player-track-next", tr("A frame on"));
    QToolButton* loop = tool("repeat", tr("Over and over"));
    loop->setCheckable(true);
    loop->setChecked(true);
    auto* speedFactor = new QComboBox(timeBox);
    for (const double f : {0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 10.0}) speedFactor->addItem(QStringLiteral("%1×").arg(f), f);
    speedFactor->setCurrentIndex(3);
    speedFactor->setToolTip(tr("Playing speed"));
    controls->addWidget(speedFactor);
    auto* clock = new QLabel(timeBox);
    controls->addWidget(clock, 1);
    timeLayout->addLayout(controls);
    auto* values = new QLabel(timeBox);
    values->setWordWrap(true);
    timeLayout->addWidget(values);
    auto* sensorStates = new QLabel(timeBox);
    sensorStates->setWordWrap(true);
    sensorStates->setToolTip(tr("The sensors at this moment, from the geometry: green on, grey off"));
    timeLayout->addWidget(sensorStates);
    layout->addWidget(timeBox);

    // ---- Collisions ----
    auto* collisions = new QListWidget(dialog);
    collisions->setMaximumHeight(90);
    collisions->setToolTip(tr("Double-click to go to that moment"));
    layout->addWidget(collisions);
    collisions->hide();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, dialog);
    QPushButton* check = buttons->addButton(tr("Check Collisions"), QDialogButtonBox::ActionRole);
    QPushButton* film = buttons->addButton(tr("Export Video..."), QDialogButtonBox::ActionRole);
    QPushButton* keep = buttons->addButton(tr("Keep"), QDialogButtonBox::ActionRole);
    keep->setToolTip(tr("Keep the study in the assembly"));
    layout->addWidget(buttons);

    // ---- Behaviour ----
    const auto drive = [state, source]() -> const mo::Model* {
        const QString wanted = source->currentData().toString();
        for (const auto& d : state->drives) {
            if (QString::fromStdString(d.name) == wanted) return &d;
        }
        return nullptr;
    };
    const auto jointName = [this](const ctrl3d::core::Joint& j) {
        return QString::fromStdString(j.name.empty() ? "J" + std::to_string(j.id) : j.name);
    };
    // A row: its joint (the free ones), its element, its quantity, scale and offset.
    const auto addRow = [this, bindings, drive, jointName](const st::Binding& b) {
        const int row = bindings->rowCount();
        bindings->insertRow(row);
        auto* joint = new QComboBox(bindings);
        for (const auto& j : m_document.joints()) {
            if (j.driver != 0 || (j.low == 0.0 && j.high == 0.0)) continue;  // driven by another, or carried
            joint->addItem(jointName(j), QVariant::fromValue<qulonglong>(j.id));
        }
        joint->setCurrentIndex(std::max(0, joint->findData(QVariant::fromValue<qulonglong>(b.joint))));
        bindings->setCellWidget(row, 0, joint);
        auto* element = new QComboBox(bindings);
        if (const mo::Model* m = drive()) {
            for (const auto& e : m->elements) {
                element->addItem(QStringLiteral("%1 %2").arg(QString::fromStdString(e.tag), QCoreApplication::translate("Motion", mo::typeName(e.type).c_str())),
                                 QString::fromStdString(e.tag));
            }
        }
        element->setCurrentIndex(std::max(0, element->findData(QString::fromStdString(b.element))));
        bindings->setCellWidget(row, 1, element);
        auto* quantity = new QComboBox(bindings);
        quantity->addItem(tr("travel"), QStringLiteral("position"));
        quantity->addItem(tr("shaft angle"), QStringLiteral("angle"));
        quantity->setCurrentIndex(b.quantity == "angle" ? 1 : 0);
        bindings->setCellWidget(row, 2, quantity);
        auto* scale = new QDoubleSpinBox(bindings);
        scale->setRange(-1e6, 1e6);
        scale->setDecimals(5);
        scale->setValue(b.scale);
        bindings->setCellWidget(row, 3, scale);
        auto* offset = new QDoubleSpinBox(bindings);
        offset->setRange(-1e9, 1e9);
        offset->setDecimals(3);
        offset->setValue(b.offset);
        bindings->setCellWidget(row, 4, offset);
    };
    const auto readStudy = [=, this]() {
        st::Study s = state->study;
        s.name = name->currentText().trimmed().toStdString();
        if (s.name.empty()) s.name = "Study";
        const QString from = source->currentData().toString();
        s.program = from.startsWith(QStringLiteral("program:")) ? from.mid(8).toStdString() : std::string();
        s.drive = s.program.empty() ? from.toStdString() : std::string();
        mo::MoveProfile& p = s.profile;
        p.element = element->currentData().toString().toStdString();
        p.distance = distance->value(), p.speed = speed->value(), p.accel = accel->value(), p.jerk = jerk->value();
        p.run = run->value(), p.dwell = dwell->value(), p.back = back->isChecked(), p.cycles = cycles->value();
        s.bindings.clear();
        for (int r = 0; r < bindings->rowCount(); ++r) {
            st::Binding b;
            b.joint = static_cast<QComboBox*>(bindings->cellWidget(r, 0))->currentData().toULongLong();
            b.element = static_cast<QComboBox*>(bindings->cellWidget(r, 1))->currentData().toString().toStdString();
            b.quantity = static_cast<QComboBox*>(bindings->cellWidget(r, 2))->currentData().toString().toStdString();
            b.scale = static_cast<QDoubleSpinBox*>(bindings->cellWidget(r, 3))->value();
            b.offset = static_cast<QDoubleSpinBox*>(bindings->cellWidget(r, 4))->value();
            if (b.joint != 0) s.bindings.push_back(b);
        }
        return s;
    };
    // Shows the frame at the state's time in the view.
    const auto show = [=, this]() {
        if (state->line.frames.empty()) return;
        const std::size_t k = st::frameAt(state->line, state->time);
        const st::Frame& f = state->line.frames[k];
        previewFrame(f);
        {
            const QSignalBlocker quiet(slider);
            slider->setValue(static_cast<int>(k));
        }
        clock->setText(tr("%1 of %2 s").arg(f.t, 0, 'f', 2).arg(state->line.duration, 0, 'f', 2));
        if (!state->tracks.empty()) {
            QStringList parts;
            for (std::size_t i = 0; i < state->sensors.size() && i < state->tracks.size(); ++i) {
                const bool on = k < state->tracks[i].on.size() && state->tracks[i].on[k];
                parts << QStringLiteral("<span style='color:%1'>&#9679;</span> %2").arg(on ? QStringLiteral("#2ca02c") : QStringLiteral("#9aa0a6"),
                                                                                         QString::fromStdString(state->sensors[i].sensor.tag).toHtmlEscaped());
            }
            sensorStates->setText(tr("Sensors: %1").arg(parts.join(QStringLiteral("&nbsp;&nbsp; "))));
        } else {
            sensorStates->clear();
        }
        if (!state->study.drive.empty()) {
            const bool lin = state->line.linear;
            QString text = tr("%1: %2 %3, %4 %5; motor %6 min⁻¹, %7 Nm, %8 kW")
                               .arg(QString::fromStdString(state->line.element))
                               .arg(f.position, 0, 'f', 1)
                               .arg(lin ? QStringLiteral("mm") : tr("rev"))
                               .arg(f.speed, 0, 'f', lin ? 3 : 0)
                               .arg(lin ? QStringLiteral("m/s") : QStringLiteral("min⁻¹"))
                               .arg(qRound(f.motorSpeed))
                               .arg(f.motorTorque, 0, 'f', 2)
                               .arg(f.motorPower / 1000.0, 0, 'f', 3);
            if (f.diameter > 0.0) text += tr("; roll D %1 mm, tension %2 N").arg(f.diameter, 0, 'f', 1).arg(qRound(f.tension));
            values->setText(text);
        } else {
            values->clear();
        }
    };
    const auto rebuild = [=, this]() {
        state->study = readStudy();
        const mo::Model* m = drive();
        profileBox->setEnabled(m != nullptr);
        bindBox->setEnabled(m != nullptr);
        state->line = lineOf(state->study, m);
        if (!state->line.problems.empty()) {
            values->setText(QStringLiteral("<b>%1</b>").arg(QString::fromStdString(state->line.problems.front()).toHtmlEscaped()));
            slider->setRange(0, 0);
            return;
        }
        // The sensors through it, from the geometry.
        state->sensors = ctrl3d::io::sensorsOf(m_document);
        state->tracks.clear();
        if (!state->sensors.empty() && !state->line.frames.empty()) {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
            std::vector<std::vector<ctrl3d::core::Component>> frames;
            for (const auto& fr : state->line.frames) {
                auto now = st::componentsAt(m_document.components(), m_document.joints(), fr);
                st::putAwayHidden(now, m_document.components());
                frames.push_back(std::move(now));
            }
            std::map<ctrl3d::core::ComponentId, std::string> materials;
            for (const auto& c : m_document.components()) materials[c.id] = ctrl3d::io::materialOf(m_document, c.id);
            state->tracks = ctrl3d::geom::sensorTimeline(built, m_document.components(), frames, state->sensors, materials);
            QApplication::restoreOverrideCursor();
        }
        slider->setRange(0, std::max(0, static_cast<int>(state->line.frames.size()) - 1));
        state->time = std::min(state->time, state->line.duration);
        collisions->clear();
        collisions->hide();
        show();
    };
    // Rolls and belts in the picture: one row each, vectors as "x y z".
    connect(rollsBelts, &QPushButton::clicked, dialog, [=, this] {
        QDialog d(dialog);
        d.setWindowTitle(tr("Rolls and Belts"));
        d.resize(820, 460);
        auto* l = new QVBoxLayout(&d);
        const auto vec = [](const std::array<double, 3>& v) { return QStringLiteral("%1 %2 %3").arg(v[0]).arg(v[1]).arg(v[2]); };
        const auto readVec = [](const QString& text, std::array<double, 3> fallback) {
            const auto parts = text.split(QRegularExpression(QStringLiteral("[\\s,;]+")), Qt::SkipEmptyParts);
            if (parts.size() != 3) return fallback;
            return std::array<double, 3>{parts[0].toDouble(), parts[1].toDouble(), parts[2].toDouble()};
        };
        const auto nameOf = [this](ctrl3d::core::ComponentId id) {
            const auto* c = m_document.findComponent(id);
            return c ? QString::fromStdString(c->name) : QString();
        };
        const auto idOf = [this](const QString& name) -> ctrl3d::core::ComponentId {
            for (const auto& c : m_document.components()) {
                if (QString::fromStdString(c.name) == name.trimmed()) return c.id;
            }
            return 0;
        };
        l->addWidget(new QLabel(tr("Rolls: the component as drawn, its axis (a point and a direction, in the assembly) and the diameter it is drawn with; "
                                   "it grows with the drive's winder."),
                                &d));
        auto* rolls = new QTableWidget(0, 4, &d);
        rolls->setHorizontalHeaderLabels({tr("Component"), tr("Axis point"), tr("Axis direction"), tr("Diameter drawn")});
        rolls->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        for (const auto& r : state->study.rolls) {
            const int row = rolls->rowCount();
            rolls->insertRow(row);
            rolls->setItem(row, 0, new QTableWidgetItem(nameOf(r.component)));
            rolls->setItem(row, 1, new QTableWidgetItem(vec(r.point)));
            rolls->setItem(row, 2, new QTableWidgetItem(vec(r.direction)));
            rolls->setItem(row, 3, new QTableWidgetItem(QString::number(r.diameter)));
        }
        l->addWidget(rolls);
        l->addWidget(new QLabel(tr("Belts: the element whose travel runs it, its pulleys' centres, the loop's axis, the pulleys' radius and the "
                                   "marks on it (components, by name, comma between)."),
                                &d));
        auto* belts = new QTableWidget(0, 6, &d);
        belts->setHorizontalHeaderLabels({tr("Element"), tr("Pulley A"), tr("Pulley B"), tr("Axis"), tr("Radius"), tr("Marks")});
        belts->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        for (const auto& b : state->study.belts) {
            const int row = belts->rowCount();
            belts->insertRow(row);
            QStringList marks;
            for (const auto& [id, s0] : b.marks) marks << nameOf(id);
            belts->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(b.element)));
            belts->setItem(row, 1, new QTableWidgetItem(vec(b.a)));
            belts->setItem(row, 2, new QTableWidgetItem(vec(b.b)));
            belts->setItem(row, 3, new QTableWidgetItem(vec(b.normal)));
            belts->setItem(row, 4, new QTableWidgetItem(QString::number(b.radius)));
            belts->setItem(row, 5, new QTableWidgetItem(marks.join(QStringLiteral(", "))));
        }
        l->addWidget(belts);
        auto* rowButtons = new QHBoxLayout;
        auto* addRoll = new QPushButton(tr("Add Roll"), &d);
        auto* addBelt = new QPushButton(tr("Add Belt"), &d);
        auto* removeRow = new QPushButton(tr("Remove"), &d);
        rowButtons->addWidget(addRoll);
        rowButtons->addWidget(addBelt);
        rowButtons->addWidget(removeRow);
        rowButtons->addStretch();
        l->addLayout(rowButtons);
        connect(addRoll, &QPushButton::clicked, &d, [=] {
            const int row = rolls->rowCount();
            rolls->insertRow(row);
            for (const auto& [c, t] : {std::pair{1, QStringLiteral("0 0 0")}, {2, QStringLiteral("0 0 1")}, {3, QStringLiteral("100")}}) rolls->setItem(row, c, new QTableWidgetItem(t));
        });
        connect(addBelt, &QPushButton::clicked, &d, [=] {
            const int row = belts->rowCount();
            belts->insertRow(row);
            for (const auto& [c, t] : {std::pair{1, QStringLiteral("0 0 0")}, {2, QStringLiteral("1000 0 0")}, {3, QStringLiteral("0 0 1")}, {4, QStringLiteral("50")}})
                belts->setItem(row, c, new QTableWidgetItem(t));
        });
        connect(removeRow, &QPushButton::clicked, &d, [=] {
            if (rolls->hasFocus() && rolls->currentRow() >= 0) rolls->removeRow(rolls->currentRow());
            else if (belts->currentRow() >= 0) belts->removeRow(belts->currentRow());
        });
        auto* ok = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(ok, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(ok, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(ok);
        if (d.exec() != QDialog::Accepted) return;
        const auto text = [](QTableWidget* t, int r, int c) { return t->item(r, c) ? t->item(r, c)->text() : QString(); };
        state->study.rolls.clear();
        for (int r = 0; r < rolls->rowCount(); ++r) {
            st::Roll roll;
            roll.component = idOf(text(rolls, r, 0));
            if (roll.component == 0) continue;
            roll.point = readVec(text(rolls, r, 1), {0, 0, 0});
            roll.direction = readVec(text(rolls, r, 2), {0, 0, 1});
            roll.diameter = std::max(1.0, text(rolls, r, 3).toDouble());
            state->study.rolls.push_back(roll);
        }
        state->study.belts.clear();
        for (int r = 0; r < belts->rowCount(); ++r) {
            st::Belt belt;
            belt.element = text(belts, r, 0).trimmed().toStdString();
            belt.a = readVec(text(belts, r, 1), {0, 0, 0});
            belt.b = readVec(text(belts, r, 2), {1000, 0, 0});
            belt.normal = readVec(text(belts, r, 3), {0, 0, 1});
            belt.radius = std::max(1.0, text(belts, r, 4).toDouble());
            for (const QString& name : text(belts, r, 5).split(QLatin1Char(','), Qt::SkipEmptyParts)) {
                const auto id = idOf(name);
                if (const auto* c = m_document.findComponent(id)) belt.marks.push_back({id, st::beltPlace(belt, {c->placement.m[3], c->placement.m[7], c->placement.m[11]})});
            }
            state->study.belts.push_back(belt);
        }
        rebuild();
    });
    const auto fillElements = [=, this]() {
        const QSignalBlocker quiet(element);
        element->clear();
        if (const mo::Model* m = drive()) {
            for (const auto& e : m->elements) {
                if (e.type != mo::ElementType::Motor) {
                    element->addItem(QStringLiteral("%1 %2").arg(QString::fromStdString(e.tag), QCoreApplication::translate("Motion", mo::typeName(e.type).c_str())),
                                     QString::fromStdString(e.tag));
                }
            }
            const int kept = element->findData(QString::fromStdString(state->study.profile.element));
            element->setCurrentIndex(kept >= 0 ? kept : element->count() - 1);
        }
        // The units follow the moving element.
        bool lin = true;
        if (const mo::Model* m = drive()) {
            const auto solved = mo::solve(*m);
            for (std::size_t i = 0; i < m->elements.size() && i < solved.elements.size(); ++i) {
                if (QString::fromStdString(m->elements[i].tag) == element->currentData().toString()) lin = solved.elements[i].out.linear;
            }
        }
        distance->setSuffix(lin ? QStringLiteral(" mm") : tr(" rev"));
        speed->setSuffix(lin ? QStringLiteral(" m/s") : QStringLiteral(" min⁻¹"));
        accel->setSuffix(lin ? QStringLiteral(" m/s²") : QStringLiteral(" rad/s²"));
        jerk->setSuffix(lin ? QStringLiteral(" m/s³") : QStringLiteral(" rad/s³"));
    };
    const auto fillBindings = [=, this]() {
        bindings->setRowCount(0);
        if (drive() == nullptr) return;
        if (!state->study.bindings.empty() && state->study.drive == source->currentData().toString().toStdString()) {
            for (const auto& b : state->study.bindings) addRow(b);
            return;
        }
        // At first: the first free prismatic joint follows the moving element's travel.
        st::Binding b;
        b.element = element->currentData().toString().toStdString();
        for (const auto& j : m_document.joints()) {
            if (j.driver == 0 && j.type == ctrl3d::core::Joint::Type::Prismatic && !(j.low == 0.0 && j.high == 0.0)) {
                b.joint = j.id;
                break;
            }
        }
        addRow(b);
    };
    source->setCurrentIndex(std::max(0, source->findData(state->study.program.empty() ? QString::fromStdString(state->study.drive)
                                                                                     : QStringLiteral("program:") + QString::fromStdString(state->study.program))));
    fillElements();
    fillBindings();
    rebuild();

    // Changes rebuild the timeline a moment later.
    auto* later = new QTimer(dialog);
    later->setSingleShot(true);
    later->setInterval(200);
    connect(later, &QTimer::timeout, dialog, rebuild);
    const auto again = [later] { later->start(); };
    connect(source, &QComboBox::currentIndexChanged, dialog, [=, this] {
        fillElements();
        fillBindings();
        again();
    });
    connect(element, &QComboBox::currentIndexChanged, dialog, again);
    for (QDoubleSpinBox* box : {distance, speed, accel, jerk, run, dwell}) connect(box, &QDoubleSpinBox::valueChanged, dialog, again);
    connect(cycles, &QSpinBox::valueChanged, dialog, again);
    connect(back, &QCheckBox::toggled, dialog, again);
    connect(addBind, &QPushButton::clicked, dialog, [=, this] {
        st::Binding b;
        b.element = element->currentData().toString().toStdString();
        addRow(b);
        again();
    });
    connect(removeBind, &QPushButton::clicked, dialog, [=, this] {
        if (bindings->currentRow() >= 0) bindings->removeRow(bindings->currentRow());
        again();
    });
    connect(bindings, &QTableWidget::cellChanged, dialog, again);
    // Any widget in the table changing.
    auto* watch = new QTimer(dialog);
    watch->setInterval(500);
    connect(watch, &QTimer::timeout, dialog, [=, this] {
        const st::Study now = readStudy();
        if (st::studyText(now) != st::studyText(state->study) && !later->isActive()) again();
    });
    watch->start();

    state->timer.setInterval(30);
    connect(&state->timer, &QTimer::timeout, dialog, [=, this] {
        state->time += 0.03 * speedFactor->currentData().toDouble();
        if (state->time > state->line.duration) {
            if (loop->isChecked()) {
                state->time = 0.0;
            } else {
                state->time = state->line.duration;
                state->timer.stop();
                play->setChecked(false);
            }
        }
        show();
    });
    connect(play, &QToolButton::toggled, dialog, [=, this](bool on) {
        play->setIcon(Icons::get(on ? QStringLiteral("player-pause") : QStringLiteral("player-play")));
        if (on) {
            if (state->time >= state->line.duration) state->time = 0.0;
            state->timer.start();
        } else {
            state->timer.stop();
        }
    });
    const auto stepBy = [=, this](int by) {
        if (state->line.frames.empty()) return;
        play->setChecked(false);
        const int k = std::clamp(static_cast<int>(st::frameAt(state->line, state->time)) + by, 0, static_cast<int>(state->line.frames.size()) - 1);
        state->time = state->line.frames[static_cast<std::size_t>(k)].t;
        show();
    };
    connect(stepBack, &QToolButton::clicked, dialog, [=, this] { stepBy(-1); });
    connect(stepOn, &QToolButton::clicked, dialog, [=, this] { stepBy(1); });
    connect(start, &QToolButton::clicked, dialog, [=, this] {
        play->setChecked(false);
        state->time = 0.0;
        show();
    });
    connect(slider, &QSlider::valueChanged, dialog, [=, this](int k) {
        if (k < 0 || k >= static_cast<int>(state->line.frames.size())) return;
        state->time = state->line.frames[static_cast<std::size_t>(k)].t;
        show();
    });

    // Collisions: every frame checked, each pair with when it touches.
    connect(check, &QPushButton::clicked, dialog, [=, this] {
        if (state->line.frames.empty() || !m_assemblyBuilder) return;
        play->setChecked(false);
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        ctrl3d::geom::CollisionChecker checker;
        std::vector<std::vector<ctrl3d::core::Component>> placed;
        for (const auto& f : state->line.frames) {
            std::vector<ctrl3d::core::Component> now = st::componentsAt(m_document.components(), m_document.joints(), f);
            st::putAwayHidden(now, m_document.components());
            placed.push_back(std::move(now));
        }
        std::vector<ctrl3d::core::ComponentId> movers;
        for (std::size_t i = 0; i < m_document.components().size(); ++i) {
            for (const auto& now : placed) {
                if (!(now[i].placement == placed.front()[i].placement)) {
                    movers.push_back(now[i].id);
                    break;
                }
            }
        }
        std::map<std::pair<ctrl3d::core::ComponentId, ctrl3d::core::ComponentId>, std::pair<double, double>> when;
        // What already touches as assembled (a carriage round its rail) is how it is meant to be.
        auto rest = movers.empty() ? std::vector<ctrl3d::geom::CollisionPair>{}
                                   : checker.check(built.mesh, built.parts, m_document.components(), m_document.components(), movers, {});
        for (const auto& [a, b] : ctrl3d::io::skippedPairs(m_document)) rest.push_back({a, b});  // the collision map
        for (std::size_t k = 0; k < placed.size() && !movers.empty(); ++k) {
            for (const auto& p : checker.check(built.mesh, built.parts, m_document.components(), placed[k], movers, rest)) {
                const auto key = std::minmax(p.a, p.b);
                // Two links joined by a joint turn into each other at the joint as they are modelled: not a collision.
                bool joined = false;
                for (const auto& j : m_document.joints()) joined = joined || std::minmax(j.base, j.moving) == key;
                if (joined) continue;
                auto found = when.find(key);
                if (found == when.end()) when[key] = {state->line.frames[k].t, state->line.frames[k].t};
                else found->second.second = state->line.frames[k].t;
            }
        }
        QApplication::restoreOverrideCursor();
        collisions->clear();
        for (const auto& [pair, span] : when) {
            const auto* a = m_document.findComponent(pair.first);
            const auto* b = m_document.findComponent(pair.second);
            auto* item = new QListWidgetItem(tr("%1 s to %2 s: %3 and %4")
                                                 .arg(span.first, 0, 'f', 2)
                                                 .arg(span.second, 0, 'f', 2)
                                                 .arg(a ? QString::fromStdString(a->name) : QString(), b ? QString::fromStdString(b->name) : QString()));
            item->setData(Qt::UserRole, span.first);
            item->setForeground(QColor(0xD0, 0x3B, 0x3B));
            collisions->addItem(item);
        }
        if (when.empty()) collisions->addItem(tr("Nothing runs into anything during the motion."));
        collisions->show();
    });
    connect(collisions, &QListWidget::itemDoubleClicked, dialog, [=, this](QListWidgetItem* item) {
        if (!item->data(Qt::UserRole).isValid()) return;
        play->setChecked(false);
        state->time = item->data(Qt::UserRole).toDouble();
        show();
    });

    connect(keep, &QPushButton::clicked, dialog, [=, this] {
        state->study = readStudy();
        auto properties = m_document.properties();
        properties[std::string(st::kStudyProperty) + state->study.name] = st::studyText(state->study);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Keep study"));
        if (name->findText(QString::fromStdString(state->study.name)) < 0) name->addItem(QString::fromStdString(state->study.name));
        statusBar()->showMessage(tr("Study %1 kept in the assembly.").arg(QString::fromStdString(state->study.name)), 4000);
    });

    // Filming: each frame drawn at the chosen size, from the view's direction, written as a video.
    connect(film, &QPushButton::clicked, dialog, [=, this] {
        if (state->line.frames.empty() || !m_assemblyBuilder) return;
        play->setChecked(false);
        QDialog ask(dialog);
        ask.setWindowTitle(tr("Export Video"));
        auto* f = new QFormLayout(&ask);
        auto* size = new QComboBox(&ask);
        for (const QSize s : {QSize(1280, 720), QSize(1920, 1080), QSize(3840, 2160), QSize(960, 540), QSize(1080, 1080)}) {
            size->addItem(QStringLiteral("%1 × %2").arg(s.width()).arg(s.height()), s);
        }
        f->addRow(tr("Size:"), size);
        auto* fps = new QSpinBox(&ask);
        fps->setRange(5, 120);
        fps->setValue(30);
        fps->setSuffix(tr(" frames/s"));
        f->addRow(tr("Frame rate:"), fps);
        auto* camera = new QComboBox(&ask);
        camera->addItem(tr("Fixed, as the view looks"), 0.0);
        camera->addItem(tr("Going round by 90°"), 90.0);
        camera->addItem(tr("Going all round"), 360.0);
        f->addRow(tr("Camera:"), camera);
        auto* overlay = new QCheckBox(tr("Time and values in the picture"), &ask);
        overlay->setChecked(true);
        f->addRow(QString(), overlay);
        auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &ask);
        f->addRow(box);
        connect(box, &QDialogButtonBox::accepted, &ask, &QDialog::accept);
        connect(box, &QDialogButtonBox::rejected, &ask, &QDialog::reject);
        if (ask.exec() != QDialog::Accepted) return;
        const QString mp4 = tr("MP4 video (*.mp4)"), avi = tr("AVI video, JPEG frames (*.avi)"), png = tr("PNG pictures in a folder (*)");
        QString filter = VideoWriter::canWriteMp4() ? mp4 : avi;
        const QString path = QFileDialog::getSaveFileName(dialog, tr("Export Video"), QString::fromStdString(state->study.name) + QStringLiteral(".mp4"),
                                                          mp4 + QStringLiteral(";;") + avi + QStringLiteral(";;") + png, &filter);
        if (path.isEmpty()) return;
        const QSize s = size->currentData().toSize();
        const int every = 1;
        // The study again at the chosen frame rate.
        st::Study study = state->study;
        study.fps = fps->value();
        const mo::Model* m = drive();
        const st::Timeline line = lineOf(study, m);
        QString error;
        auto writer = VideoWriter::open(path, s.width(), s.height(), study.fps / every, &error);
        if (!writer) {
            QMessageBox::warning(dialog, tr("Export Video"), error);
            return;
        }
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        ctrl3d::view::Style style;
        style.background = Theme::background().rgb();
        const bool dark = Theme::mode() == Theme::Mode::Dark;
        style.solidDark = dark ? 0xFF4A4A4A : 0xFF7A7A7A;
        style.solidLight = dark ? 0xFFC8C8C8 : 0xFFEDEDED;
        style.edge = dark ? 0xFF000000 : 0xFF151515;
        const auto rotation = m_viewport->viewRotation();
        ctrl3d::geom::Mesh span;
        for (const std::size_t k : {std::size_t(0), line.frames.size() / 2, line.frames.size() - 1}) {
            std::vector<ctrl3d::core::Component> now = st::componentsAt(m_document.components(), m_document.joints(), line.frames[k]);
            const auto mesh = ctrl3d::view::posedMesh(built, m_document.components(), now);
            span.positions.insert(span.positions.end(), mesh.positions.begin(), mesh.positions.end());
        }
        QProgressDialog progress(tr("Filming..."), tr("Cancel"), 0, static_cast<int>(line.frames.size()), dialog);
        progress.setWindowModality(Qt::WindowModal);
        progress.setMinimumDuration(300);
        const double sweep = camera->currentData().toDouble();
        bool ok = true;
        for (std::size_t k = 0; k < line.frames.size() && ok; k += every) {
            progress.setValue(static_cast<int>(k));
            if (progress.wasCanceled()) {
                ok = false;
                break;
            }
            const st::Frame& fr = line.frames[k];
            std::vector<ctrl3d::core::Component> now = st::componentsAt(m_document.components(), m_document.joints(), fr);
            auto mesh = ctrl3d::view::posedMesh(built, m_document.components(), now);
            // Sensors that are on, green.
            std::vector<ctrl3d::core::ComponentId> lit;
            for (std::size_t i = 0; i < state->sensors.size() && i < state->tracks.size() && line.frames.size() == state->line.frames.size(); ++i) {
                if (k < state->tracks[i].on.size() && state->tracks[i].on[k]) lit.push_back(state->sensors[i].component);
            }
            ctrl3d::view::tintParts(mesh, built, lit, 0xFF2CA02C);
            const double turn = line.duration > 0.0 ? sweep * fr.t / line.duration : 0.0;
            const auto cam = ctrl3d::view::fitCamera(span, s.width(), s.height(), rotation, turn, 0.1);
            const auto pixels = ctrl3d::view::renderPicture(mesh, cam, s.width(), s.height(), style);
            QImage picture(reinterpret_cast<const uchar*>(pixels.data()), s.width(), s.height(), s.width() * 4, QImage::Format_RGB32);
            QImage frame = picture.copy();
            if (overlay->isChecked()) {
                QPainter painter(&frame);
                painter.setRenderHint(QPainter::Antialiasing);
                QFont font = painter.font();
                font.setPixelSize(std::max(12, s.height() / 40));
                painter.setFont(font);
                QStringList lines{QStringLiteral("%1   %2 s").arg(QString::fromStdString(study.name)).arg(fr.t, 0, 'f', 2)};
                if (!study.drive.empty()) {
                    lines << QStringLiteral("%1: %2 %3   %4 %5")
                                 .arg(QString::fromStdString(line.element))
                                 .arg(fr.position, 0, 'f', 1)
                                 .arg(line.linear ? QStringLiteral("mm") : tr("rev"))
                                 .arg(fr.speed, 0, 'f', line.linear ? 3 : 0)
                                 .arg(line.linear ? QStringLiteral("m/s") : QStringLiteral("min⁻¹"));
                    lines << tr("Motor %1 min⁻¹   %2 Nm   %3 kW").arg(qRound(fr.motorSpeed)).arg(fr.motorTorque, 0, 'f', 2).arg(fr.motorPower / 1000.0, 0, 'f', 3);
                    if (fr.diameter > 0.0) lines << tr("Roll D %1 mm   tension %2 N").arg(fr.diameter, 0, 'f', 1).arg(qRound(fr.tension));
                }
                if (!state->tracks.empty() && line.frames.size() == state->line.frames.size()) {
                    QStringList on;
                    for (std::size_t i = 0; i < state->sensors.size() && i < state->tracks.size(); ++i) {
                        const bool lit = k < state->tracks[i].on.size() && state->tracks[i].on[k];
                        on << QStringLiteral("%1 %2").arg(QString::fromStdString(state->sensors[i].sensor.tag), lit ? QStringLiteral("\u25CF") : QStringLiteral("\u25CB"));
                    }
                    lines << tr("Sensors: %1").arg(on.join(QStringLiteral("   ")));
                }
                const QFontMetrics fm(font);
                int w = 0;
                for (const QString& l : lines) w = std::max(w, fm.horizontalAdvance(l));
                const QRect r(s.width() / 60, s.height() / 40, w + fm.height(), static_cast<int>(lines.size()) * fm.height() + fm.height() / 2);
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor(255, 255, 255, 200));
                painter.drawRoundedRect(r, 6, 6);
                painter.setPen(QColor(0x20, 0x23, 0x26));
                for (int i = 0; i < lines.size(); ++i) painter.drawText(r.left() + fm.height() / 2, r.top() + fm.height() / 4 + (i + 1) * fm.height() - fm.descent(), lines[i]);
            }
            ok = writer->add(frame);
        }
        ok = writer->finish() && ok;
        progress.setValue(progress.maximum());
        if (!ok && !progress.wasCanceled()) QMessageBox::warning(dialog, tr("Export Video"), writer->error());
        else if (ok) statusBar()->showMessage(tr("Video written: %1").arg(QDir::toNativeSeparators(path)), 8000);
    });

    connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this, state] {
        state->timer.stop();
        previewJoints(m_document.joints());
    });
    dialog->show();
}
