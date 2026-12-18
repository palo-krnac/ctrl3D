// A robot's program in the app: points taught where the robot stands, the steps that move between
// them (PTP, LIN, CIRC, waits, gripping and releasing a part, outputs), run in the view with what
// goes wrong, its reach, and the program written for KUKA, ABB or FANUC.
#include "MainWindow.h"

#include <QApplication>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QCheckBox>
#include <QFile>
#include <QFileDialog>
#include <QImage>
#include <QListWidget>
#include <QPixmap>
#include <QProgressBar>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <tuple>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSplitter>
#include <QStatusBar>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <memory>

#include "Theme.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/view/PathTracer.h"
#include "ctrl3d/view/SimCamera.h"
#include "ctrl3d/view/Video.h"
#include "ctrl3d/geom/CellCollisions.h"
#include "ctrl3d/geom/CurveFollow.h"
#include "Viewport.h"
#include "ctrl3d/io/RobotFiles.h"

namespace rb = ctrl3d::core::robot;

namespace {

// The robot's reach drawn from the side: its outer and inner edges, the tool where it is.
class ReachView : public QWidget {
public:
    ReachView(rb::ReachEnvelope envelope, std::array<double, 2> tool, QString caption, QWidget* parent)
        : QWidget(parent), m_env(std::move(envelope)), m_tool(tool), m_caption(std::move(caption)) {
        setMinimumSize(420, 360);
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(), palette().base());
        if (m_env.outer.empty()) return;
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (const auto& q : m_env.outer) {
            for (int k = 0; k < 2; ++k) lo[k] = std::min(lo[k], q[k]), hi[k] = std::max(hi[k], q[k]);
        }
        for (int k = 0; k < 2; ++k) lo[k] = std::min(lo[k], 0.0), hi[k] = std::max(hi[k], 0.0);
        const double scale = std::min((width() - 40) / (hi[0] - lo[0]), (height() - 40) / (hi[1] - lo[1]));
        const auto at = [&](double x, double z) { return QPointF(20 + (x - lo[0]) * scale, height() - 20 - (z - lo[1]) * scale); };
        const QColor ink = palette().text().color();
        // The floor and the first axis.
        p.setPen(QPen(ink, 1, Qt::DashLine));
        p.drawLine(at(lo[0], 0), at(hi[0], 0));
        p.drawLine(at(0, lo[1]), at(0, hi[1]));
        QPainterPath area;
        area.moveTo(at(m_env.outer[0][0], m_env.outer[0][1]));
        for (const auto& q : m_env.outer) area.lineTo(at(q[0], q[1]));
        QPainterPath hole;
        hole.moveTo(at(m_env.inner[0][0], m_env.inner[0][1]));
        for (const auto& q : m_env.inner) hole.lineTo(at(q[0], q[1]));
        QColor fill = Theme::active();
        fill.setAlpha(50);
        p.setPen(QPen(Theme::active(), 2));
        p.setBrush(fill);
        p.drawPath(area.subtracted(hole));
        p.setBrush(Qt::NoBrush);
        p.drawPath(hole);
        p.setPen(QPen(ink, 2));
        p.setBrush(ink);
        p.drawEllipse(at(m_tool[0], m_tool[1]), 4, 4);
        p.setPen(ink);
        p.drawText(rect().adjusted(8, 6, -8, -6), Qt::AlignTop | Qt::AlignLeft, m_caption);
    }

private:
    rb::ReachEnvelope m_env;
    std::array<double, 2> m_tool;
    QString m_caption;
};

QString axesText(const std::vector<double>& a) {
    QStringList parts;
    for (double v : a) parts << QString::number(v, 'f', 1);
    return parts.join(QStringLiteral("  "));
}

}  // namespace

void MainWindow::robotProgram() {
    if (m_document.type() != ctrl3d::core::DocumentType::Assembly || ctrl3d::io::robotsOf(m_document).empty()) {
        QMessageBox::information(this, tr("Robot Program"), tr("Place a robot from the Library (Robots) or import one (URDF) first."));
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Robot Program"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    auto* top = new QHBoxLayout;
    auto* programName = new QComboBox(dialog);
    programName->setEditable(true);
    for (const auto& p : ctrl3d::io::programsOf(m_document)) programName->addItem(QString::fromStdString(p.name));
    if (programName->count() == 0) programName->addItem(QStringLiteral("Main"));
    auto* robot = new QComboBox(dialog);
    for (const auto& r : ctrl3d::io::robotsOf(m_document)) robot->addItem(QString::fromStdString(r.name));
    top->addWidget(new QLabel(tr("Program:"), dialog));
    top->addWidget(programName, 1);
    top->addWidget(new QLabel(tr("Robot:"), dialog));
    top->addWidget(robot);
    layout->addLayout(top);

    auto* split = new QSplitter(Qt::Vertical, dialog);
    layout->addWidget(split, 1);
    // ---- Points ----
    auto* pointsBox = new QGroupBox(tr("Points (taught where the robot stands)"), split);
    auto* pointsLayout = new QVBoxLayout(pointsBox);
    auto* points = new QTableWidget(0, 4, pointsBox);
    points->setHorizontalHeaderLabels({tr("Name"), tr("Axes"), tr("Tool X Y Z"), tr("Kept as")});
    points->horizontalHeaderItem(3)->setToolTip(tr("Axes: the point stays where the axes put it. A work frame: the tool's pose in "
                                                   "it is kept, and the point moves with the frame (measured again, moved)"));
    points->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    points->setSelectionBehavior(QAbstractItemView::SelectRows);
    points->verticalHeader()->hide();
    pointsLayout->addWidget(points);
    auto* pointButtons = new QHBoxLayout;
    auto* teach = new QPushButton(tr("Teach"), pointsBox);
    teach->setToolTip(tr("Keeps where the robot stands now as a new point, or as the selected one (move it with Motion > Robot)"));
    auto* goTo = new QPushButton(tr("Go To"), pointsBox);
    auto* removePoint = new QPushButton(tr("Delete"), pointsBox);
    auto* onSurface = new QPushButton(tr("On Surface..."), pointsBox);
    onSurface->setToolTip(tr("A point where you click on the model: the tool square to the surface there, and one above it to come in from"));
    auto* followPath = new QPushButton(tr("Path..."), pointsBox);
    followPath->setToolTip(tr("A path on the model for the tool to follow (a weld, glue, deburring): click its points; between two "
                              "points on one edge it follows the edge. The tool stays square to the surface (in a corner, between "
                              "its faces), the wrist kept away from singularities"));
    auto* pointWork = new QPushButton(tr("Holes..."), pointsBox);
    pointWork->setToolTip(tr("Point work - drilling, riveting, screwing, spot welding: at points clicked on the model, at its round "
                             "holes of a size, or at points from a CSV file - over each, in, a dwell with an output on, out"));
    auto* gcodeButton = new QPushButton(tr("G-code..."), pointsBox);
    gcodeButton->setToolTip(tr("Robot machining or 3D printing from a G-code file (a CAM's or a slicer's), in a work frame: the tool "
                               "down its Z, an output on while cutting or extruding"));
    auto* jog = new QPushButton(tr("Robot..."), pointsBox);
    auto* conveyorsButton = new QPushButton(tr("Conveyors..."), pointsBox);
    conveyorsButton->setToolTip(tr("Conveyors of the cell for the simulation: the parts they carry, which output runs them, which "
                                   "input their end sensor is"));
    auto* camerasButton = new QPushButton(tr("Cameras..."), pointsBox);
    camerasButton->setToolTip(tr("Cameras of the cell: what a vision system sees through them, its depth and where the parts it sees lie"));
    auto* externalsButton = new QPushButton(tr("External Axes..."), pointsBox);
    externalsButton->setToolTip(tr("Joints of the assembly moving with the robot: a rail it rides on, a turntable or positioner its work "
                                   "turns on. Their values go with each point; LIN and CIRC then go straight relative to the work"));
    for (auto* b : {teach, goTo, removePoint, onSurface, followPath, pointWork, gcodeButton}) pointButtons->addWidget(b);
    pointButtons->addStretch();
    pointButtons->addWidget(camerasButton);
    pointButtons->addWidget(conveyorsButton);
    pointButtons->addWidget(externalsButton);
    pointButtons->addWidget(jog);
    pointsLayout->addLayout(pointButtons);
    // ---- Steps ----
    auto* stepsBox = new QGroupBox(tr("Steps"), split);
    auto* stepsLayout = new QVBoxLayout(stepsBox);
    auto* steps = new QTableWidget(0, 8, stepsBox);
    steps->setHorizontalHeaderLabels({tr("Move"), tr("To"), tr("Via"), tr("Speed"), tr("Blend mm"), tr("Part / s / I/O / text"), tr("Tool / frame"), tr("Comment")});
    steps->horizontalHeader()->setSectionResizeMode(7, QHeaderView::Stretch);
    steps->setSelectionBehavior(QAbstractItemView::SelectRows);
    steps->verticalHeader()->setDefaultSectionSize(28);
    stepsLayout->addWidget(steps);
    auto* stepButtons = new QHBoxLayout;
    QList<QPair<rb::StepType, QPushButton*>> adders;
    for (auto type : {rb::StepType::PTP, rb::StepType::LIN, rb::StepType::CIRC, rb::StepType::Wait, rb::StepType::Grip, rb::StepType::Release, rb::StepType::Output}) {
        auto* b = new QPushButton(QString::fromLatin1(rb::toString(type)), stepsBox);
        b->setToolTip(type == rb::StepType::PTP    ? tr("Every axis at once to the point: the fastest way, not a straight line")
                      : type == rb::StepType::LIN  ? tr("The tool on a straight line to the point, at a speed in mm/s")
                      : type == rb::StepType::CIRC ? tr("The tool on the arc through a via point to the point")
                      : type == rb::StepType::Wait ? tr("Waits a while")
                      : type == rb::StepType::Grip ? tr("The tool takes a part (a component by its name): it goes with the robot")
                      : type == rb::StepType::Release ? tr("The tool lets the part go where it is")
                                                      : tr("Sets an output"));
        stepButtons->addWidget(b);
        adders.append({type, b});
    }
    auto* moreSteps = new QPushButton(tr("More"), stepsBox);
    auto* moreMenu = new QMenu(moreSteps);
    QList<QPair<rb::StepType, QAction*>> moreAdders;
    for (auto [type, label, tip] : {std::tuple{rb::StepType::Message, tr("Message"), tr("Shows a line to the operator")},
                                    std::tuple{rb::StepType::Pause, tr("Pause"), tr("The robot stops until the operator goes on")},
                                    std::tuple{rb::StepType::WaitInput, tr("Wait for Input"), tr("Waits until an input is on (or off)")},
                                    std::tuple{rb::StepType::Call, tr("Call Program"), tr("Runs another program of this robot and comes back")},
                                    std::tuple{rb::StepType::Show, tr("Show Part"), tr("A part appears in the simulation (fed in); one first shown starts hidden")},
                                    std::tuple{rb::StepType::Hide, tr("Hide Part"), tr("A part goes from the simulation (taken away)")},
                                    std::tuple{rb::StepType::Place, tr("Place Part"), tr("A part put somewhere in the simulation, or moved by so much (a reject into its bin)")},
                                    std::tuple{rb::StepType::Home, tr("Home"), tr("PTP to the point HOME (all axes 0 without one)")}}) {
        QAction* a = moreMenu->addAction(label);
        a->setToolTip(tip);
        moreAdders.append({type, a});
    }
    moreMenu->setToolTipsVisible(true);
    moreSteps->setMenu(moreMenu);
    stepButtons->addWidget(moreSteps);
    stepButtons->addStretch();
    auto* up = new QPushButton(QStringLiteral("↑"), stepsBox);
    auto* down = new QPushButton(QStringLiteral("↓"), stepsBox);
    auto* removeStep = new QPushButton(tr("Delete"), stepsBox);
    auto* clearPath = new QPushButton(tr("Clear Path"), stepsBox);
    clearPath->setToolTip(tr("Makes the chosen move clear of the cell: plans a way around everything in the assembly and puts "
                             "its points before the step as PTP moves"));
    stepButtons->insertWidget(stepButtons->count() - 1, clearPath);
    auto* clearance = new QDoubleSpinBox(stepsBox);
    clearance->setRange(0, 200);
    clearance->setDecimals(0);
    clearance->setValue(10);
    clearance->setSuffix(QStringLiteral(" mm"));
    clearance->setToolTip(tr("The gap Clear Path keeps from the cell (the robot's own links only must not cross)"));
    stepButtons->insertWidget(stepButtons->count() - 1, clearance);
    for (auto* b : {up, down, removeStep}) stepButtons->addWidget(b);
    stepsLayout->addLayout(stepButtons);
    split->setStretchFactor(0, 1);
    split->setStretchFactor(1, 2);
    // ---- Tool, run, export ----
    auto* toolRow = new QHBoxLayout;
    toolRow->addWidget(new QLabel(tr("Tool (TCP) on the flange:"), dialog));
    std::vector<QDoubleSpinBox*> tool;
    for (const QString& n : {QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z"), QStringLiteral("A"), QStringLiteral("B"), QStringLiteral("C")}) {
        auto* box = new QDoubleSpinBox(dialog);
        box->setRange(-5000, 5000);
        box->setDecimals(1);
        box->setPrefix(n + QStringLiteral(" "));
        box->setKeyboardTracking(false);
        toolRow->addWidget(box);
        tool.push_back(box);
    }
    auto* calibrate = new QPushButton(tr("Calibrate..."), dialog);
    calibrate->setToolTip(tr("The tool's TCP from 4 or more points where its tip touched one fixed point, or the work frame "
                             "from 3 points (origin, +X, +Y side)"));
    toolRow->addWidget(calibrate);
    auto* framesButton = new QPushButton(tr("Tools && Frames..."), dialog);
    framesButton->setToolTip(tr("More tools and work frames by name; each move chooses its own (TOOL_DATA and BASE_DATA, tooldata and "
                                "wobjdata, UTOOL)"));
    toolRow->addWidget(framesButton);
    auto* mechanismsButton = new QPushButton(tr("Mechanisms..."), dialog);
    mechanismsButton->setToolTip(tr("The tool's own moving parts - a gripper's fingers, a slide or cylinder: joints that close when an "
                                    "output comes on (GRIP, OUT) and open when it goes off"));
    toolRow->addWidget(mechanismsButton);
    layout->addLayout(toolRow);
    auto* frameLabel = new QLabel(dialog);
    layout->addWidget(frameLabel);
    auto* playRow = new QHBoxLayout;
    auto* run = new QPushButton(tr("Run"), dialog);
    run->setToolTip(tr("Runs the program in the view, from where the robot stands"));
    auto* scrub = new QSlider(Qt::Horizontal, dialog);
    scrub->setRange(0, 1000);
    auto* clock = new QLabel(dialog);
    auto* reach = new QPushButton(tr("Reach..."), dialog);
    playRow->addWidget(run);
    playRow->addWidget(scrub, 1);
    playRow->addWidget(clock);
    auto* cycleButton = new QPushButton(tr("Cycle Time..."), dialog);
    cycleButton->setToolTip(tr("Where the cycle's time goes, step by step: moving, waiting, switching; the slowest steps"));
    auto* mapButton = new QPushButton(tr("Collision Map..."), dialog);
    mapButton->setToolTip(tr("Which pairs of the cell are checked for collisions: leave out a gripper's fingers in its part, "
                             "a dress pack on its robot"));
    playRow->addWidget(reach);
    playRow->addWidget(cycleButton);
    playRow->addWidget(mapButton);
    auto* paintButton = new QPushButton(tr("Paint..."), dialog);
    paintButton->setToolTip(tr("Spray painting simulated: the film the program's gun lays on the parts, its thickness and where it is too thin"));
    playRow->addWidget(paintButton);
    layout->addLayout(playRow);
    auto* report = new QLabel(dialog);
    report->setWordWrap(true);
    report->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(report);
    auto* bottom = new QHBoxLayout;
    auto* format = new QComboBox(dialog);
    format->addItem(tr("KUKA KRL (.src, .dat)"), QStringLiteral("krl"));
    format->addItem(tr("ABB RAPID (.mod)"), QStringLiteral("rapid"));
    format->addItem(tr("FANUC TP (.LS)"), QStringLiteral("tp"));
    format->addItem(tr("Universal Robots URScript (.script)"), QStringLiteral("urscript"));
    format->addItem(tr("Yaskawa INFORM (.JBI)"), QStringLiteral("inform"));
    format->addItem(tr("Staubli VAL3 (application)"), QStringLiteral("val3"));
    format->addItem(tr("Kawasaki AS (.as)"), QStringLiteral("as"));
    format->addItem(tr("Denso PacScript (.pcs)"), QStringLiteral("pacscript"));
    format->addItem(tr("Epson SPEL+ (.prg)"), QStringLiteral("spel"));
    format->addItem(tr("Comau PDL2 (.pdl)"), QStringLiteral("pdl2"));
    format->addItem(tr("Nachi FD"), QStringLiteral("nachi"));
    format->addItem(tr("Mitsubishi MELFA BASIC (.prg)"), QStringLiteral("melfa"));
    format->addItem(tr("Doosan DRL (.py)"), QStringLiteral("drl"));
    format->addItem(tr("G-code of the tool's pose (.ngc)"), QStringLiteral("gcode"));
    auto* exportButton = new QPushButton(tr("Write Program..."), dialog);
    auto* close = new QPushButton(tr("Close"), dialog);
    bottom->addWidget(new QLabel(tr("For the controller:"), dialog));
    bottom->addWidget(format);
    auto* arcs = new QDoubleSpinBox(dialog);
    arcs->setRange(0, 5);
    arcs->setDecimals(2);
    arcs->setSingleStep(0.05);
    arcs->setSuffix(QStringLiteral(" mm"));
    arcs->setSpecialValueText(tr("Arcs kept"));
    arcs->setToolTip(tr("Arcs (CIRC) written as straight pieces, none more than this off the circle - for a controller or a process "
                        "without arcs"));
    auto* maxSteps = new QSpinBox(dialog);
    maxSteps->setRange(0, 100000);
    maxSteps->setSingleStep(100);
    maxSteps->setSpecialValueText(tr("One program"));
    maxSteps->setPrefix(tr("Parts of "));
    maxSteps->setSuffix(tr(" steps"));
    maxSteps->setToolTip(tr("A long program cut into parts of at most this many steps, the program calling them in turn - for a "
                            "controller's limit on lines or a slow upload"));
    bottom->addWidget(arcs);
    bottom->addWidget(maxSteps);
    bottom->addWidget(exportButton);
    bottom->addStretch();
    bottom->addWidget(close);
    layout->addLayout(bottom);
    dialog->resize(820, 720);

    struct State {
        rb::Program program;
        ctrl3d::io::PlacedRobot placed;
        std::optional<rb::RobotModel> model;
        std::optional<ctrl3d::core::study::Timeline> line;
        rb::ProgramRun result;
        QTimer timer;
        double time = 0.0;
        bool quiet = false;
    };
    auto state = std::make_shared<State>();
    const auto placedNow = [=, this] {
        for (const auto& r : ctrl3d::io::robotsOf(m_document)) {
            if (QString::fromStdString(r.name) == robot->currentText()) return r;
        }
        return ctrl3d::io::PlacedRobot{};
    };
    const auto currentAxes = [=, this] {
        return state->model ? ctrl3d::io::programAxes(m_document, state->program, state->placed, *state->model) : std::vector<double>{};
    };
    const auto pointNames = [=] {
        QStringList names;
        for (const auto& p : state->program.points) names << QString::fromStdString(p.name);
        return names;
    };
    std::shared_ptr<std::function<void()>> fillSteps = std::make_shared<std::function<void()>>();
    const auto showFrame = [=] {
        const auto& b = state->program.base;
        if (b == ctrl3d::core::Transform{}) {
            frameLabel->setText(tr("Work frame: the robot's base (LIN and CIRC targets written in it)"));
            return;
        }
        const auto r = rb::toRpy(b);
        frameLabel->setText(tr("Work frame: X %1  Y %2  Z %3  A %4  B %5  C %6 (in the robot's base)")
                                .arg(b.m[3], 0, 'f', 1).arg(b.m[7], 0, 'f', 1).arg(b.m[11], 0, 'f', 1)
                                .arg(r[2], 0, 'f', 2).arg(r[1], 0, 'f', 2).arg(r[0], 0, 'f', 2));
    };
    // The program into the assembly (a step that can be undone) and run again.
    const auto keep = [=, this] {
        if (state->quiet) return;
        // Cartesian points follow their work frames.
        if (state->model) rb::solveFramedPoints(*state->model, state->program);
        auto properties = m_document.properties();
        properties[std::string(rb::kProgramProperty) + state->program.name] = rb::programText(state->program);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Robot program"));
        state->line.reset();
        if (!state->model) return;
        std::string error;
        state->line = ctrl3d::io::programTimeline(m_document, state->program, 30.0, &state->result, &error, gravity());
        QStringList lines;
        lines << tr("<b>%1 s</b> for %2 steps.").arg(state->result.duration, 0, 'f', 2).arg(state->program.steps.size());
        for (const auto& p : state->result.problems) lines << QStringLiteral("<span style='color:#d33'>") + QString::fromStdString(p).toHtmlEscaped() + QStringLiteral("</span>");
        for (const auto& w : state->result.warnings) lines << QStringLiteral("<span style='color:#b70'>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</span>");
        if (state->line) {
            for (const auto& w : state->line->warnings) {
                if (std::find(state->result.warnings.begin(), state->result.warnings.end(), w) == state->result.warnings.end())
                    lines << QStringLiteral("<span style='color:#b70'>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</span>");
            }
        }
        report->setText(lines.join(QStringLiteral("<br>")));
    };
    const auto fillPoints = [=, this] {
        state->quiet = true;
        points->setRowCount(static_cast<int>(state->program.points.size()));
        for (int i = 0; i < points->rowCount(); ++i) {
            const auto& p = state->program.points[static_cast<std::size_t>(i)];
            points->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(p.name)));
            auto* axes = new QTableWidgetItem(axesText(p.axes));
            axes->setFlags(axes->flags() & ~Qt::ItemIsEditable);
            points->setItem(i, 1, axes);
            QString where;
            if (state->model) {
                const auto t = rb::flangePose(*state->model, p.axes) * state->program.tool;
                where = QStringLiteral("%1  %2  %3").arg(t.m[3], 0, 'f', 1).arg(t.m[7], 0, 'f', 1).arg(t.m[11], 0, 'f', 1);
            }
            auto* xyz = new QTableWidgetItem(where);
            xyz->setFlags(xyz->flags() & ~Qt::ItemIsEditable);
            points->setItem(i, 2, xyz);
            // Axes, or a Cartesian target in the program's base or one of its work frames.
            auto* kept = new QComboBox(points);
            kept->addItem(tr("Axes"), QString());
            kept->addItem(tr("Pose in the base"), QStringLiteral(" "));
            for (const auto& b : state->program.bases) kept->addItem(tr("Pose in %1").arg(QString::fromStdString(b.name)), QString::fromStdString(b.name));
            int at = 0;
            if (p.cartesian) at = std::max(1, kept->findData(QString::fromStdString(p.frame)));
            kept->setCurrentIndex(at);
            points->setCellWidget(i, 3, kept);
            connect(kept, &QComboBox::activated, points, [=, this](int index) {
                if (state->quiet || i >= static_cast<int>(state->program.points.size()) || !state->model) return;
                auto& q = state->program.points[static_cast<std::size_t>(i)];
                q.cartesian = index > 0;
                q.frame = index > 1 ? kept->currentData().toString().toStdString() : std::string();
                if (q.cartesian) q.pose = rb::frameOf(state->program, q.frame).inverse() * rb::flangePose(*state->model, q.axes) * state->program.pointTool(q.name);
                keep();
            });
        }
        state->quiet = false;
    };
    *fillSteps = [=, this] {
        state->quiet = true;
        steps->setRowCount(0);
        steps->setRowCount(static_cast<int>(state->program.steps.size()));
        const QStringList names = pointNames();
        for (int i = 0; i < steps->rowCount(); ++i) {
            rb::ProgramStep& s = state->program.steps[static_cast<std::size_t>(i)];
            const bool move = s.type == rb::StepType::PTP || s.type == rb::StepType::LIN || s.type == rb::StepType::CIRC;
            auto* type = new QComboBox(steps);
            for (auto t : {rb::StepType::PTP, rb::StepType::LIN, rb::StepType::CIRC, rb::StepType::Wait, rb::StepType::Grip, rb::StepType::Release, rb::StepType::Output,
                           rb::StepType::Message, rb::StepType::Pause, rb::StepType::WaitInput, rb::StepType::Call, rb::StepType::Show, rb::StepType::Hide,
                           rb::StepType::Place, rb::StepType::Home})
                type->addItem(QString::fromLatin1(rb::toString(t)), static_cast<int>(t));
            type->setCurrentIndex(type->findData(static_cast<int>(s.type)));
            steps->setCellWidget(i, 0, type);
            connect(type, &QComboBox::currentIndexChanged, steps, [=](int) {
                auto& st = state->program.steps[static_cast<std::size_t>(i)];
                const auto was = st.type;
                st.type = static_cast<rb::StepType>(type->currentData().toInt());
                if ((was == rb::StepType::PTP) != (st.type == rb::StepType::PTP) && (st.type == rb::StepType::LIN || st.type == rb::StepType::CIRC || st.type == rb::StepType::PTP))
                    st.speed = st.type == rb::StepType::PTP ? 100.0 : 250.0;
                QTimer::singleShot(0, steps, [=] {
                    (*fillSteps)();
                    keep();
                });
            });
            const auto pointCombo = [&](int column, std::string& field) {
                auto* c = new QComboBox(steps);
                c->addItems(names);
                c->setCurrentText(QString::fromStdString(field));
                steps->setCellWidget(i, column, c);
                connect(c, &QComboBox::currentTextChanged, steps, [=, &field](const QString& t) {
                    field = t.toStdString();
                    keep();
                });
            };
            if (move) pointCombo(1, s.point);
            if (s.type == rb::StepType::CIRC) pointCombo(2, s.via);
            const auto number = [&](int column, double& field, double low, double high, const QString& suffix) {
                auto* b = new QDoubleSpinBox(steps);
                b->setRange(low, high);
                b->setDecimals(1);
                b->setSuffix(suffix);
                b->setValue(field);
                b->setKeyboardTracking(false);
                steps->setCellWidget(i, column, b);
                connect(b, &QDoubleSpinBox::valueChanged, steps, [=, &field](double v) {
                    field = v;
                    keep();
                });
            };
            if (s.type == rb::StepType::PTP) number(3, s.speed, 1, 100, QStringLiteral(" %"));
            if (s.type == rb::StepType::LIN || s.type == rb::StepType::CIRC) number(3, s.speed, 1, 5000, QStringLiteral(" mm/s"));
            if (move) number(4, s.blend, 0, 1000, QString());
            if (s.type == rb::StepType::Wait) number(5, s.seconds, 0, 3600, QStringLiteral(" s"));
            if (s.type == rb::StepType::Grip || s.type == rb::StepType::Show || s.type == rb::StepType::Hide) {
                auto* c = new QComboBox(steps);
                c->setEditable(true);
                const auto robotLinks = state->placed.links;
                for (const auto& comp : m_document.components()) {
                    if (std::find(robotLinks.begin(), robotLinks.end(), comp.id) == robotLinks.end()) c->addItem(QString::fromStdString(comp.name));
                }
                c->setCurrentText(QString::fromStdString(s.part));
                steps->setCellWidget(i, 5, c);
                connect(c, &QComboBox::currentTextChanged, steps, [=](const QString& t) {
                    state->program.steps[static_cast<std::size_t>(i)].part = t.toStdString();
                    keep();
                });
            }
            if (s.type == rb::StepType::Output) {
                auto* c = new QLineEdit(QStringLiteral("%1=%2").arg(s.output).arg(s.value ? 1 : 0), steps);
                c->setToolTip(tr("output=value, e.g. 3=1"));
                steps->setCellWidget(i, 5, c);
                connect(c, &QLineEdit::editingFinished, steps, [=] {
                    const QStringList kv = c->text().split(QLatin1Char('='));
                    auto& st = state->program.steps[static_cast<std::size_t>(i)];
                    st.output = std::max(1, kv.value(0).toInt());
                    st.value = kv.value(1, QStringLiteral("1")).trimmed() != QStringLiteral("0");
                    keep();
                });
            }
            if (s.type == rb::StepType::WaitInput) {
                auto* c = new QLineEdit(QStringLiteral("%1=%2").arg(s.output).arg(s.value ? 1 : 0), steps);
                c->setToolTip(tr("input=value it waits for, e.g. 3=1"));
                steps->setCellWidget(i, 5, c);
                connect(c, &QLineEdit::editingFinished, steps, [=] {
                    const QStringList kv = c->text().split(QLatin1Char('='));
                    auto& st = state->program.steps[static_cast<std::size_t>(i)];
                    st.output = std::max(1, kv.value(0).toInt());
                    st.value = kv.value(1, QStringLiteral("1")).trimmed() != QStringLiteral("0");
                    keep();
                });
            }
            if (s.type == rb::StepType::Message || s.type == rb::StepType::Pause) {
                auto* c = new QLineEdit(QString::fromStdString(s.text), steps);
                c->setPlaceholderText(tr("Text for the operator"));
                c->setMinimumWidth(180);
                steps->setCellWidget(i, 5, c);
                connect(c, &QLineEdit::editingFinished, steps, [=] {
                    state->program.steps[static_cast<std::size_t>(i)].text = c->text().toStdString();
                    keep();
                });
            }
            if (s.type == rb::StepType::Place) {
                // The part, its pose (x y z a b c) and whether that moves it from where it is.
                auto* cell = new QWidget(steps);
                auto* row = new QHBoxLayout(cell);
                row->setContentsMargins(0, 0, 0, 0);
                row->setSpacing(2);
                auto* part = new QComboBox(cell);
                part->setEditable(true);
                const auto robotLinks = state->placed.links;
                for (const auto& comp : m_document.components()) {
                    if (std::find(robotLinks.begin(), robotLinks.end(), comp.id) == robotLinks.end()) part->addItem(QString::fromStdString(comp.name));
                }
                part->setCurrentText(QString::fromStdString(s.part));
                auto* pose = new QLineEdit(QString::fromStdString(s.text), cell);
                pose->setPlaceholderText(QStringLiteral("x y z a b c"));
                pose->setToolTip(tr("Where (mm, the assembly's: Y up) and turned how (degrees about X Y Z)"));
                auto* relative = new QCheckBox(tr("by"), cell);
                relative->setToolTip(tr("Moved by so much from where it is"));
                relative->setChecked(s.value);
                row->addWidget(part, 1);
                row->addWidget(pose, 1);
                row->addWidget(relative);
                cell->setMinimumWidth(320);
                steps->setCellWidget(i, 5, cell);
                connect(part, &QComboBox::currentTextChanged, steps, [=](const QString& t) {
                    state->program.steps[static_cast<std::size_t>(i)].part = t.toStdString();
                    keep();
                });
                connect(pose, &QLineEdit::editingFinished, steps, [=] {
                    state->program.steps[static_cast<std::size_t>(i)].text = pose->text().simplified().toStdString();
                    keep();
                });
                connect(relative, &QCheckBox::toggled, steps, [=](bool on) {
                    state->program.steps[static_cast<std::size_t>(i)].value = on;
                    keep();
                });
            }
            if (s.type == rb::StepType::Call) {
                auto* c = new QComboBox(steps);
                c->setEditable(true);
                for (const auto& other : ctrl3d::io::programsOf(m_document)) {
                    if (other.robot == state->program.robot && other.name != state->program.name) c->addItem(QString::fromStdString(other.name));
                }
                c->setCurrentText(QString::fromStdString(s.text));
                c->setMinimumWidth(140);
                steps->setCellWidget(i, 5, c);
                connect(c, &QComboBox::currentTextChanged, steps, [=](const QString& t) {
                    state->program.steps[static_cast<std::size_t>(i)].text = t.toStdString();
                    keep();
                });
            }
            if (move && (!state->program.tools.empty() || !state->program.bases.empty())) {
                auto* cell = new QWidget(steps);
                auto* row = new QHBoxLayout(cell);
                row->setContentsMargins(0, 0, 0, 0);
                row->setSpacing(2);
                const auto frameCombo = [&](const std::vector<rb::NamedFrame>& list, std::string rb::ProgramStep::* field, const QString& own) {
                    auto* c = new QComboBox(cell);
                    c->addItem(own, QString());
                    for (const auto& f : list) c->addItem(QString::fromStdString(f.name), QString::fromStdString(f.name));
                    const int at = c->findData(QString::fromStdString(s.*field));
                    c->setCurrentIndex(at >= 0 ? at : 0);
                    row->addWidget(c);
                    connect(c, &QComboBox::currentIndexChanged, steps, [=](int) {
                        state->program.steps[static_cast<std::size_t>(i)].*field = c->currentData().toString().toStdString();
                        keep();
                    });
                };
                frameCombo(state->program.tools, &rb::ProgramStep::tool, tr("Tool 1"));
                frameCombo(state->program.bases, &rb::ProgramStep::base, tr("Base 1"));
                steps->setCellWidget(i, 6, cell);
            }
            steps->setItem(i, 7, new QTableWidgetItem(QString::fromStdString(s.comment)));
        }
        steps->resizeColumnsToContents();
        state->quiet = false;
    };
    const auto load = [=, this] {
        state->quiet = true;
        state->timer.stop();
        state->placed = placedNow();
        std::string error;
        state->model = ctrl3d::io::loadRobot(state->placed.folder, &error);
        rb::Program program;
        program.name = programName->currentText().toStdString();
        program.robot = state->placed.name;
        program.tool = state->placed.tool;
        bool found = false;
        for (const auto& p : ctrl3d::io::programsOf(m_document)) {
            if (p.name == program.name) {
                program = p;
                found = true;
            }
        }
        if (found && QString::fromStdString(program.robot) != robot->currentText() && robot->findText(QString::fromStdString(program.robot)) >= 0) {
            robot->setCurrentText(QString::fromStdString(program.robot));
            state->placed = placedNow();
            state->model = ctrl3d::io::loadRobot(state->placed.folder, &error);
        }
        state->program = program;
        if (state->model) format->setCurrentIndex(std::max(0, format->findData(QString::fromStdString(rb::controllerFormat(state->model->maker)))));
        const auto abc = rb::toRpy(program.tool);
        const double t[6] = {program.tool.m[3], program.tool.m[7], program.tool.m[11], abc[2], abc[1], abc[0]};
        for (int k = 0; k < 6; ++k) tool[static_cast<std::size_t>(k)]->setValue(t[k]);
        showFrame();
        state->quiet = false;
        fillPoints();
        (*fillSteps)();
        if (!state->model) report->setText(QString::fromStdString(error));
        else if (found) {
            state->quiet = false;
            std::string e;
            state->line = ctrl3d::io::programTimeline(m_document, state->program, 30.0, &state->result, &e, gravity());
            report->setText(tr("<b>%1 s</b> for %2 steps.").arg(state->result.duration, 0, 'f', 2).arg(state->program.steps.size()));
        } else {
            report->setText(tr("A new program: teach points where the robot stands, then add the steps between them."));
        }
    };
    connect(programName, &QComboBox::currentTextChanged, dialog, [=](const QString&) { load(); });
    connect(robot, &QComboBox::currentIndexChanged, dialog, [=](int) {
        state->program.robot = robot->currentText().toStdString();
        state->placed = placedNow();
        std::string error;
        state->model = ctrl3d::io::loadRobot(state->placed.folder, &error);
        if (state->model) format->setCurrentIndex(std::max(0, format->findData(QString::fromStdString(rb::controllerFormat(state->model->maker)))));
        keep();
    });
    for (auto* box : tool) {
        connect(box, &QDoubleSpinBox::valueChanged, dialog, [=](double) {
            if (state->quiet) return;
            state->program.tool = rb::fromRpy(tool[0]->value(), tool[1]->value(), tool[2]->value(), tool[5]->value(), tool[4]->value(), tool[3]->value());
            fillPoints();
            keep();
        });
    }
    connect(teach, &QPushButton::clicked, dialog, [=] {
        const auto axes = currentAxes();
        if (axes.empty()) return;
        const int row = points->currentRow();
        if (row >= 0 && row < static_cast<int>(state->program.points.size()) && !points->selectedItems().isEmpty()) {
            auto& q = state->program.points[static_cast<std::size_t>(row)];
            q.axes = axes;
            if (q.cartesian && state->model) q.pose = rb::frameOf(state->program, q.frame).inverse() * rb::flangePose(*state->model, axes) * state->program.pointTool(q.name);
        } else {
            int n = static_cast<int>(state->program.points.size()) + 1;
            while (state->program.find("P" + std::to_string(n))) ++n;
            state->program.points.push_back({"P" + std::to_string(n), axes});
        }
        fillPoints();
        (*fillSteps)();
        keep();
    });
    connect(points, &QTableWidget::itemChanged, dialog, [=](QTableWidgetItem* item) {
        if (state->quiet || item->column() != 0) return;
        auto& p = state->program.points[static_cast<std::size_t>(item->row())];
        const std::string old = p.name, now = item->text().trimmed().toStdString();
        if (now.empty() || state->program.find(now)) {
            QTimer::singleShot(0, points, fillPoints);
            return;
        }
        p.name = now;
        for (auto& s : state->program.steps) {
            if (s.point == old) s.point = now;
            if (s.via == old) s.via = now;
        }
        (*fillSteps)();
        keep();
    });
    connect(goTo, &QPushButton::clicked, dialog, [=, this] {
        const int row = points->currentRow();
        if (row < 0 || row >= static_cast<int>(state->program.points.size()) || !state->model) return;
        auto joints = m_document.joints();
        const auto main = state->model->axes();
        const auto& a = state->program.points[static_cast<std::size_t>(row)].axes;
        for (std::size_t k = 0; k < main.size() && k < a.size(); ++k) {
            const auto index = static_cast<std::size_t>(main[k]);
            if (index < state->placed.joints.size()) ctrl3d::core::driveJoint(joints, state->placed.joints[index], a[k]);
        }
        for (std::size_t k = 0; k < state->program.externals.size() && main.size() + k < a.size(); ++k) {
            for (const auto& j : m_document.joints()) {
                if (j.name == state->program.externals[k].joint) ctrl3d::core::driveJoint(joints, j.id, a[main.size() + k]);
            }
        }
        const std::vector<double> arm(a.begin(), a.begin() + static_cast<std::ptrdiff_t>(std::min(a.size(), main.size())));
        execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Go to point", ctrl3d::io::robotFreeLinks(state->placed, *state->model, arm)));
    });
    connect(removePoint, &QPushButton::clicked, dialog, [=] {
        const int row = points->currentRow();
        if (row < 0 || row >= static_cast<int>(state->program.points.size())) return;
        state->program.points.erase(state->program.points.begin() + row);
        fillPoints();
        (*fillSteps)();
        keep();
    });
    connect(jog, &QPushButton::clicked, dialog, [=, this] { robotJog(robot->currentText()); });
    connect(camerasButton, &QPushButton::clicked, dialog, [=, this] {
        QDialog d(dialog);
        d.setWindowTitle(tr("Cameras"));
        auto* l = new QVBoxLayout(&d);
        auto* note = new QLabel(tr("A camera stands at Position looking at Target (mm, Y up), its picture's top towards Up, its lens Field of view "
                                   "degrees top to bottom. Mounted on a component (a robot's flange) it moves with it. A 3D camera also gives "
                                   "depth and a point cloud."),
                                &d);
        note->setWordWrap(true);
        l->addWidget(note);
        auto* table = new QTableWidget(0, 8, &d);
        table->setHorizontalHeaderLabels({tr("Name"), tr("Position X Y Z"), tr("Target X Y Z"), tr("Up X Y Z"), tr("Field of view"), tr("Picture W x H"),
                                          tr("Mounted on"), tr("3D")});
        table->verticalHeader()->hide();
        table->horizontalHeader()->setSectionResizeMode(6, QHeaderView::Stretch);
        const auto xyz = [](const std::array<double, 3>& v) { return QStringLiteral("%1 %2 %3").arg(v[0]).arg(v[1]).arg(v[2]); };
        const auto addRow = [=, this](const rb::CellCamera& c) {
            const int r = table->rowCount();
            table->insertRow(r);
            table->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(c.name)));
            table->setItem(r, 1, new QTableWidgetItem(xyz(c.position)));
            table->setItem(r, 2, new QTableWidgetItem(xyz(c.target)));
            table->setItem(r, 3, new QTableWidgetItem(xyz(c.up)));
            auto* fov = new QDoubleSpinBox(table);
            fov->setRange(1, 170);
            fov->setSuffix(QStringLiteral(" °"));
            fov->setValue(c.fieldOfView);
            table->setCellWidget(r, 4, fov);
            table->setItem(r, 5, new QTableWidgetItem(QStringLiteral("%1 x %2").arg(c.width).arg(c.height)));
            auto* mount = new QComboBox(table);
            mount->addItem(tr("(stays)"), QString());
            for (const auto& comp : m_document.components()) mount->addItem(QString::fromStdString(comp.name), QString::fromStdString(comp.name));
            const int at = mount->findData(QString::fromStdString(c.mount));
            mount->setCurrentIndex(at >= 0 ? at : 0);
            table->setCellWidget(r, 6, mount);
            auto* depth = new QCheckBox(table);
            depth->setChecked(c.depth);
            table->setCellWidget(r, 7, depth);
        };
        for (const auto& c : ctrl3d::io::camerasOf(m_document)) addRow(c);
        table->resizeColumnsToContents();
        l->addWidget(table, 1);
        const auto cameraAt = [=](int r) {
            rb::CellCamera c;
            c.name = table->item(r, 0) ? table->item(r, 0)->text().trimmed().toStdString() : std::string();
            const auto read = [&](int col, std::array<double, 3>& into) {
                const QStringList v = (table->item(r, col) ? table->item(r, col)->text() : QString()).split(QLatin1Char(' '), Qt::SkipEmptyParts);
                if (v.size() >= 3) into = {v[0].toDouble(), v[1].toDouble(), v[2].toDouble()};
            };
            read(1, c.position);
            read(2, c.target);
            read(3, c.up);
            c.fieldOfView = static_cast<QDoubleSpinBox*>(table->cellWidget(r, 4))->value();
            const QStringList size = (table->item(r, 5) ? table->item(r, 5)->text() : QString()).split(QLatin1Char('x'), Qt::SkipEmptyParts);
            if (size.size() == 2) c.width = size[0].trimmed().toInt(), c.height = size[1].trimmed().toInt();
            c.mount = static_cast<QComboBox*>(table->cellWidget(r, 6))->currentData().toString().toStdString();
            c.depth = static_cast<QCheckBox*>(table->cellWidget(r, 7))->isChecked();
            return *rb::cameraFromText(rb::cameraText(c));
        };
        auto* rowButtons = new QHBoxLayout;
        auto* add = new QPushButton(tr("Add Camera"), &d);
        auto* picture = new QPushButton(tr("Take Picture"), &d);
        picture->setToolTip(tr("The chosen camera's picture as the cell stands now (or at the time the program's run shows)"));
        auto* remove = new QPushButton(tr("Delete"), &d);
        rowButtons->addWidget(add);
        rowButtons->addWidget(picture);
        rowButtons->addStretch();
        rowButtons->addWidget(remove);
        l->addLayout(rowButtons);
        connect(add, &QPushButton::clicked, &d, [=] {
            rb::CellCamera c;
            c.name = "Camera" + std::to_string(table->rowCount() + 1);
            addRow(c);
        });
        connect(remove, &QPushButton::clicked, &d, [=] {
            if (table->currentRow() >= 0) table->removeRow(table->currentRow());
        });
        connect(picture, &QPushButton::clicked, &d, [=, this, &d] {
            const int r = std::max(0, table->currentRow());
            if (r >= table->rowCount()) return;
            const rb::CellCamera camera = cameraAt(r);
            QApplication::setOverrideCursor(Qt::WaitCursor);
            const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
            std::vector<ctrl3d::core::Component> now = m_document.components();
            if (state->line && !state->line->frames.empty()) {
                now = ctrl3d::core::study::componentsAt(m_document.components(), m_document.joints(),
                                                        state->line->frames[ctrl3d::core::study::frameAt(*state->line, state->time)]);
            }
            ctrl3d::core::study::putAwayHidden(now, m_document.components());
            const auto mesh = ctrl3d::view::posedMesh(built, m_document.components(), now);
            const auto c = ctrl3d::io::cameraNow(camera, m_document.components(), now);
            std::vector<std::uint32_t> colors;
            for (const auto& part : built.parts) {
                const auto* comp = m_document.findComponent(part.component);
                colors.push_back(comp && comp->color != 0 ? (0xFF000000u | (comp->color & 0xFFFFFFu)) : 0u);
            }
            const auto image = ctrl3d::view::renderCamera(mesh, built.parts, {c.position, c.target, c.up, c.fieldOfView, c.width, c.height, c.nearest, c.farthest}, colors);
            const auto seen = ctrl3d::view::seenParts(image, built.parts.size());
            QApplication::restoreOverrideCursor();
            QDialog shot(&d);
            shot.setWindowTitle(tr("Camera %1").arg(QString::fromStdString(c.name)));
            auto* sl = new QVBoxLayout(&shot);
            auto* row = new QHBoxLayout;
            QImage img(reinterpret_cast<const uchar*>(image.color.data()), image.width, image.height, image.width * 4, QImage::Format_RGB32);
            auto* label = new QLabel(&shot);
            label->setPixmap(QPixmap::fromImage(img.copy()).scaled(640, 480, Qt::KeepAspectRatio, Qt::SmoothTransformation));
            row->addWidget(label);
            if (camera.depth) {
                // Depth as grey: near light, far dark.
                float lo = 1e30f, hi = 0.0f;
                for (float v : image.depth) {
                    if (v > 0) lo = std::min(lo, v), hi = std::max(hi, v);
                }
                QImage grey(image.width, image.height, QImage::Format_Grayscale8);
                for (int y = 0; y < image.height; ++y) {
                    auto* line = grey.scanLine(y);
                    for (int x = 0; x < image.width; ++x) {
                        const float v = image.depth[static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) + static_cast<std::size_t>(x)];
                        line[x] = v <= 0 ? 0 : static_cast<uchar>(255.0 - 215.0 * (hi > lo ? (v - lo) / (hi - lo) : 0.0));
                    }
                }
                auto* dl = new QLabel(&shot);
                dl->setPixmap(QPixmap::fromImage(grey).scaled(640, 480, Qt::KeepAspectRatio, Qt::SmoothTransformation));
                row->addWidget(dl);
            }
            sl->addLayout(row);
            auto* list = new QTableWidget(0, 3, &shot);
            list->setHorizontalHeaderLabels({tr("Seen"), tr("Pixels"), tr("Where (X Y Z mm)")});
            list->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
            list->verticalHeader()->hide();
            for (const auto& s : seen) {
                const int rr = list->rowCount();
                list->insertRow(rr);
                const auto* comp = m_document.findComponent(built.parts[s.part].component);
                list->setItem(rr, 0, new QTableWidgetItem(comp ? QString::fromStdString(comp->name) : QString()));
                list->setItem(rr, 1, new QTableWidgetItem(QString::number(s.pixels)));
                list->setItem(rr, 2, new QTableWidgetItem(QStringLiteral("%1  %2  %3").arg(s.centre[0], 0, 'f', 1).arg(s.centre[1], 0, 'f', 1).arg(s.centre[2], 0, 'f', 1)));
            }
            list->resizeColumnsToContents();
            sl->addWidget(list);
            auto* bb = new QDialogButtonBox(QDialogButtonBox::Close, &shot);
            auto* save = bb->addButton(tr("Save Picture..."), QDialogButtonBox::ActionRole);
            connect(bb, &QDialogButtonBox::rejected, &shot, &QDialog::reject);
            connect(save, &QPushButton::clicked, &shot, [&] {
                const QString path = QFileDialog::getSaveFileName(&shot, tr("Save Picture"), QString::fromStdString(c.name) + QStringLiteral(".png"), tr("PNG (*.png)"));
                if (path.isEmpty()) return;
                ctrl3d::view::writePng(image.color, image.width, image.height, path.toStdString());
                if (camera.depth) {
                    ctrl3d::view::writePng16(ctrl3d::view::depthImage16(image), image.width, image.height, (QFileInfo(path).path() + QStringLiteral("/") + QFileInfo(path).completeBaseName() + QStringLiteral("_depth.png")).toStdString());
                    std::ofstream ply((QFileInfo(path).path() + QStringLiteral("/") + QFileInfo(path).completeBaseName() + QStringLiteral(".ply")).toStdString());
                    ply << ctrl3d::view::pointCloudPly(image, 2);
                }
            });
            sl->addWidget(bb);
            shot.resize(camera.depth ? 1320 : 680, 760);
            shot.exec();
        });
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        d.resize(1100, 380);
        if (d.exec() != QDialog::Accepted) return;
        auto properties = m_document.properties();
        for (auto it = properties.begin(); it != properties.end();) {
            if (it->first.rfind(rb::kCameraProperty, 0) == 0) it = properties.erase(it);
            else ++it;
        }
        for (int r = 0; r < table->rowCount(); ++r) {
            const auto c = cameraAt(r);
            if (!c.name.empty()) properties[std::string(rb::kCameraProperty) + c.name] = rb::cameraText(c);
        }
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Cameras"));
    });
    connect(conveyorsButton, &QPushButton::clicked, dialog, [=, this] {
        QDialog d(dialog);
        d.setWindowTitle(tr("Conveyors"));
        auto* l = new QVBoxLayout(&d);
        auto* note = new QLabel(tr("Each conveyor carries its parts (names, comma between them) along its direction while its output is on (0: "
                                   "always). The part farthest on goes Travel mm to the end stop, the others queue behind it Pitch apart. "
                                   "Its sensor input is on while a part stands at the end: WAITIN on it waits for the part.") +
                                    QStringLiteral(" ") +
                                    tr("Feed every s: a feeder putting its parts on one by one. Start: where parts go on a belt that starts empty "
                                       "(an outfeed); a part the robot lets go over a belt goes on with it."),
                                &d);
        note->setWordWrap(true);
        l->addWidget(note);
        auto* table = new QTableWidget(0, 10, &d);
        table->setHorizontalHeaderLabels({tr("Name"), tr("Parts"), tr("Direction X Y Z"), tr("Speed mm/s"), tr("Travel mm"), tr("Pitch mm"), tr("Output"), tr("Sensor input"),
                                          tr("Feed every s"), tr("Start X Y Z")});
        table->verticalHeader()->hide();
        table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        const auto addRow = [=](const rb::Conveyor& c) {
            const int r = table->rowCount();
            table->insertRow(r);
            QStringList parts;
            for (const auto& p : c.parts) parts << QString::fromStdString(p);
            table->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(c.name)));
            table->setItem(r, 1, new QTableWidgetItem(parts.join(QStringLiteral(", "))));
            table->setItem(r, 2, new QTableWidgetItem(QStringLiteral("%1 %2 %3").arg(c.direction[0]).arg(c.direction[1]).arg(c.direction[2])));
            const double values[6] = {c.speed, c.travel, c.pitch, static_cast<double>(c.output), static_cast<double>(c.sensor), c.feed};
            for (int k = 0; k < 6; ++k) {
                auto* b = new QDoubleSpinBox(table);
                b->setRange(0, k < 3 ? 100000 : 999);
                b->setDecimals(k < 3 || k == 5 ? 1 : 0);
                b->setValue(values[k]);
                table->setCellWidget(r, 3 + k, b);
            }
            table->setItem(r, 9, new QTableWidgetItem(c.hasStart ? QStringLiteral("%1 %2 %3").arg(c.start[0]).arg(c.start[1]).arg(c.start[2]) : QString()));
        };
        for (const auto& c : ctrl3d::io::conveyorsOf(m_document)) addRow(c);
        l->addWidget(table, 1);
        auto* rowButtons = new QHBoxLayout;
        auto* add = new QPushButton(tr("Add Conveyor"), &d);
        auto* remove = new QPushButton(tr("Delete"), &d);
        rowButtons->addWidget(add);
        rowButtons->addStretch();
        rowButtons->addWidget(remove);
        l->addLayout(rowButtons);
        connect(add, &QPushButton::clicked, &d, [=] {
            rb::Conveyor c;
            c.name = "Conveyor" + std::to_string(table->rowCount() + 1);
            addRow(c);
        });
        connect(remove, &QPushButton::clicked, &d, [=] {
            if (table->currentRow() >= 0) table->removeRow(table->currentRow());
        });
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        d.resize(980, 360);
        if (d.exec() != QDialog::Accepted) return;
        auto properties = m_document.properties();
        for (auto it = properties.begin(); it != properties.end();) {
            if (it->first.rfind(rb::kConveyorProperty, 0) == 0) it = properties.erase(it);
            else ++it;
        }
        QStringList problems;
        for (int r = 0; r < table->rowCount(); ++r) {
            rb::Conveyor c;
            c.name = table->item(r, 0) ? table->item(r, 0)->text().trimmed().toStdString() : std::string();
            if (c.name.empty()) continue;
            for (const QString& part : (table->item(r, 1) ? table->item(r, 1)->text() : QString()).split(QLatin1Char(','), Qt::SkipEmptyParts)) {
                if (!part.trimmed().isEmpty()) c.parts.push_back(part.trimmed().toStdString());
            }
            const QStringList d3 = (table->item(r, 2) ? table->item(r, 2)->text() : QString()).split(QLatin1Char(' '), Qt::SkipEmptyParts);
            for (int k = 0; k < 3; ++k) c.direction[static_cast<std::size_t>(k)] = d3.value(k).toDouble();
            const auto value = [&](int k) { return static_cast<QDoubleSpinBox*>(table->cellWidget(r, 3 + k))->value(); };
            c.speed = value(0);
            c.travel = value(1);
            c.pitch = value(2);
            c.output = static_cast<int>(value(3));
            c.sensor = static_cast<int>(value(4));
            c.feed = value(5);
            const QStringList st = (table->item(r, 9) ? table->item(r, 9)->text() : QString()).split(QLatin1Char(' '), Qt::SkipEmptyParts);
            if (st.size() >= 3) {
                c.hasStart = true;
                c.start = {st[0].toDouble(), st[1].toDouble(), st[2].toDouble()};
            }
            const auto checked = rb::conveyorFromText(rb::conveyorText(c));
            if (!checked) {
                problems << tr("%1: the direction is 0").arg(QString::fromStdString(c.name));
                continue;
            }
            properties[std::string(rb::kConveyorProperty) + c.name] = rb::conveyorText(*checked);
        }
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Conveyors"));
        if (!problems.isEmpty()) QMessageBox::warning(dialog, tr("Conveyors"), problems.join(QStringLiteral("\n")));
        keep();
    });
    connect(externalsButton, &QPushButton::clicked, dialog, [=, this] {
        QDialog d(dialog);
        d.setWindowTitle(tr("External Axes"));
        auto* l = new QVBoxLayout(&d);
        auto* note = new QLabel(tr("A rail: the robot (its first link) rides on it. A positioner: the work turns or slides on it. "
                                   "Points taught from now on keep their values; points taught before get them as they stand now."),
                                &d);
        note->setWordWrap(true);
        l->addWidget(note);
        auto* table = new QTableWidget(0, 2, &d);
        table->setHorizontalHeaderLabels({tr("Joint"), tr("Role")});
        table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        table->verticalHeader()->hide();
        const auto own = state->placed.joints;
        for (const auto& j : m_document.joints()) {
            if (std::find(own.begin(), own.end(), j.id) != own.end() || j.driver != 0 || j.low == j.high) continue;
            const int row = table->rowCount();
            table->insertRow(row);
            auto* item = new QTableWidgetItem(QString::fromStdString(j.name));
            item->setFlags(item->flags() & ~Qt::ItemIsEditable);
            table->setItem(row, 0, item);
            auto* role = new QComboBox(table);
            role->addItem(tr("Not used"), QString());
            role->addItem(tr("Rail (the robot rides on it)"), QStringLiteral("rail"));
            role->addItem(tr("Positioner (the work moves on it)"), QStringLiteral("positioner"));
            for (const auto& e : state->program.externals) {
                if (e.joint == j.name) role->setCurrentIndex(e.rail ? 1 : 2);
            }
            table->setCellWidget(row, 1, role);
        }
        l->addWidget(table);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        d.resize(520, 360);
        if (d.exec() != QDialog::Accepted) return;
        const auto old = state->program.externals;
        std::vector<rb::ExternalRef> chosen;
        for (int row = 0; row < table->rowCount(); ++row) {
            const QString role = static_cast<QComboBox*>(table->cellWidget(row, 1))->currentData().toString();
            if (!role.isEmpty()) chosen.push_back({table->item(row, 0)->text().toStdString(), role == QStringLiteral("rail")});
        }
        // Each point's external values follow the new list: kept where the joint stays, as it stands now where it is new.
        const std::size_t n = state->model ? state->model->axes().size() : 0;
        for (auto& p : state->program.points) {
            std::vector<double> values(p.axes.begin(), p.axes.begin() + static_cast<std::ptrdiff_t>(std::min(n, p.axes.size())));
            values.resize(n, 0.0);
            for (const auto& c : chosen) {
                double v = 0.0;
                bool found = false;
                for (std::size_t k = 0; k < old.size(); ++k) {
                    if (old[k].joint == c.joint && n + k < p.axes.size()) v = p.axes[n + k], found = true;
                }
                if (!found) {
                    for (const auto& j : m_document.joints()) {
                        if (j.name == c.joint) v = j.value;
                    }
                }
                values.push_back(v);
            }
            p.axes = values;
        }
        state->program.externals = chosen;
        fillPoints();
        keep();
    });
    // Points clicked on the model, until Enter or Esc.
    const auto pick = [this](const QString& message) {
        std::vector<std::array<double, 3>> picked;
        QEventLoop loop;
        const auto got = connect(m_viewport, &Viewport::pointPicked, &loop, [&](const QVector3D& p) {
            picked.push_back({p.x(), p.y(), p.z()});
            statusBar()->showMessage(tr("%1 points. Enter when done.").arg(picked.size()));
        });
        const auto done = connect(m_viewport, &Viewport::pointPickingFinished, &loop, &QEventLoop::quit);
        m_viewport->setFocus();
        m_viewport->setPointPicking(true);
        statusBar()->showMessage(message);
        loop.exec();
        m_viewport->setPointPicking(false);
        disconnect(got);
        disconnect(done);
        return picked;
    };
    const auto toBase = [=, this](const std::array<double, 3>& p, bool direction) {
        const auto t = ctrl3d::io::robotBaseNow(m_document, state->placed).inverse();
        const auto a = t.apply(p);
        if (!direction) return a;
        const auto o = t.apply({0, 0, 0});
        return std::array<double, 3>{a[0] - o[0], a[1] - o[1], a[2] - o[2]};
    };
    const auto seedAxes = [=] {
        for (auto it = state->program.steps.rbegin(); it != state->program.steps.rend(); ++it) {
            if (const auto* p = state->program.find(it->point)) return p->axes;
        }
        return currentAxes();
    };
    connect(onSurface, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        const auto picked = pick(tr("Click where the tool goes on the model, then Enter."));
        if (picked.empty()) return;
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        const auto normal = ctrl3d::geom::surfaceNormal(built.mesh, picked.back(), 1.0).value_or(std::array<double, 3>{0, 1, 0});
        const auto pose = rb::surfacePose(toBase(picked.back(), false), toBase(normal, true), {0, 0, 0});
        int n = static_cast<int>(state->program.points.size()) + 1;
        while (state->program.find("P" + std::to_string(n))) ++n;
        const std::string name = "P" + std::to_string(n);
        auto seed = seedAxes();
        ctrl3d::core::Transform up = pose;
        for (int k = 0; k < 3; ++k) up.m[static_cast<std::size_t>(k * 4 + 3)] -= pose.m[static_cast<std::size_t>(k * 4 + 2)] * 50.0;
        const auto ikUp = rb::inverse(*state->model, up, seed, state->program.tool);
        const auto ik = rb::inverse(*state->model, pose, ikUp.reached ? ikUp.axes : seed, state->program.tool);
        if (!ik.reached) {
            report->setText(tr("<b>Out of the robot's reach</b> there (%1 mm off).").arg(ik.positionError, 0, 'f', 1));
            return;
        }
        const auto now = currentAxes();
        const std::vector<double> ext(now.begin() + static_cast<std::ptrdiff_t>(std::min(now.size(), state->model->axes().size())), now.end());
        const auto withExternals = [&](std::vector<double> a) {
            a.insert(a.end(), ext.begin(), ext.end());
            return a;
        };
        if (ikUp.reached) state->program.points.push_back({name + "_UP", withExternals(ikUp.axes)});
        state->program.points.push_back({name, withExternals(ik.axes)});
        fillPoints();
        (*fillSteps)();
        keep();
    });
    connect(followPath, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        QDialog settings(dialog);
        settings.setWindowTitle(tr("Path"));
        auto* form = new QFormLayout(&settings);
        const auto box = [&](double low, double high, double value, const QString& suffix) {
            auto* b = new QDoubleSpinBox(&settings);
            b->setRange(low, high);
            b->setDecimals(1);
            b->setValue(value);
            b->setSuffix(suffix);
            return b;
        };
        auto* spacing = box(0.5, 500, 10, QStringLiteral(" mm"));
        auto* speed = box(1, 2000, 100, QStringLiteral(" mm/s"));
        auto* blend = box(0, 100, 1, QStringLiteral(" mm"));
        auto* approach = box(0, 1000, 50, QStringLiteral(" mm"));
        auto* standoff = box(0, 100, 0, QStringLiteral(" mm"));
        auto* lead = box(-80, 80, 0, QStringLiteral("°"));
        auto* work = box(-80, 80, 0, QStringLiteral("°"));
        auto* source = new QComboBox(&settings);
        source->addItem(tr("Points clicked on the model"));
        source->addItem(tr("A whole edge, one click (smooth edges joined)"));
        source->addItem(tr("Points from a CSV file"));
        source->setToolTip(tr("A CSV file: x, y, z per line (or x, y, z, i, j, k with the surface's normal), a header line skipped"));
        auto* csvFrame = new QComboBox(&settings);
        csvFrame->addItem(tr("The assembly"), QStringLiteral("assembly"));
        csvFrame->addItem(tr("The program's work frame"), QStringLiteral("base"));
        for (const auto& b : state->program.bases) csvFrame->addItem(QString::fromStdString(b.name), QString::fromStdString(b.name));
        csvFrame->setEnabled(false);
        connect(source, &QComboBox::currentIndexChanged, &settings, [csvFrame](int i) { csvFrame->setEnabled(i == 2); });
        form->addRow(tr("Path from:"), source);
        form->addRow(tr("CSV coordinates in:"), csvFrame);
        auto* edges = new QCheckBox(tr("Follow the model's edges between points on one edge"), &settings);
        edges->setChecked(true);
        auto* optimise = new QCheckBox(tr("Turn the tool about its axis to keep the wrist from singularities"), &settings);
        optimise->setChecked(true);
        form->addRow(tr("Points every:"), spacing);
        form->addRow(tr("Speed:"), speed);
        form->addRow(tr("Blend:"), blend);
        form->addRow(tr("Approach and retract:"), approach);
        form->addRow(tr("Stand-off from the surface:"), standoff);
        form->addRow(tr("Lead angle (push / drag):"), lead);
        form->addRow(tr("Work angle (side tilt):"), work);
        auto* weave = new QComboBox(&settings);
        weave->addItem(tr("No weave"), QString());
        weave->addItem(tr("Zigzag"), QStringLiteral("zigzag"));
        weave->addItem(tr("Sine"), QStringLiteral("sine"));
        weave->addItem(tr("Circles"), QStringLiteral("circle"));
        weave->addItem(tr("Triangle"), QStringLiteral("triangle"));
        weave->setToolTip(tr("A weld's weave: the torch swung across the seam as it goes"));
        auto* amplitude = box(0.1, 50, 2, QStringLiteral(" mm"));
        auto* wavelength = box(0.5, 100, 5, QStringLiteral(" mm"));
        amplitude->setEnabled(false);
        wavelength->setEnabled(false);
        connect(weave, &QComboBox::currentIndexChanged, &settings, [=](int i) {
            amplitude->setEnabled(i > 0);
            wavelength->setEnabled(i > 0);
        });
        form->addRow(tr("Weave:"), weave);
        form->addRow(tr("Weave width each side:"), amplitude);
        form->addRow(tr("Weave length:"), wavelength);
        form->addRow(edges);
        form->addRow(optimise);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, &settings);
        auto* pickButton = buttons->addButton(tr("Pick on Model"), QDialogButtonBox::AcceptRole);
        connect(pickButton, &QPushButton::clicked, &settings, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &settings, &QDialog::reject);
        form->addRow(buttons);
        if (settings.exec() != QDialog::Accepted) return;
        ctrl3d::geom::CurveOptions options;
        options.spacing = spacing->value();
        options.alongEdges = edges->isChecked();
        std::vector<ctrl3d::geom::PathPoint> path;
        if (source->currentIndex() == 2) {
            const QString file = QFileDialog::getOpenFileName(dialog, tr("Path Points"), QString(), tr("CSV (*.csv *.txt);;All files (*)"));
            if (file.isEmpty()) return;
            QFile in(file);
            if (!in.open(QIODevice::ReadOnly)) return;
            std::string error;
            const auto csv = rb::curveFromCsv(in.readAll().toStdString(), &error);
            if (!csv) {
                report->setText(QStringLiteral("<span style='color:#d33'>") + QString::fromStdString(error).toHtmlEscaped() + QStringLiteral("</span>"));
                return;
            }
            const std::string frame = csvFrame->currentData().toString().toStdString();
            ctrl3d::core::Transform toAssembly;
            if (frame != "assembly") toAssembly = ctrl3d::io::robotBaseNow(m_document, state->placed) * rb::frameOf(state->program, frame == "base" ? std::string() : frame);
            const auto o = toAssembly.apply({0, 0, 0});
            std::vector<std::array<double, 3>> picked;
            for (const auto& p : csv->positions) picked.push_back(toAssembly.apply(p));
            QApplication::setOverrideCursor(Qt::WaitCursor);
            if (!csv->normals.empty()) {
                for (std::size_t i = 0; i < picked.size(); ++i) {
                    const auto n = toAssembly.apply(csv->normals[i]);
                    path.push_back({picked[i], {n[0] - o[0], n[1] - o[1], n[2] - o[2]}});
                }
            } else {
                options.alongEdges = false;
                if (frame != "assembly") {
                    const auto n = toAssembly.apply({0, 0, 1});
                    options.normal = std::array<double, 3>{n[0] - o[0], n[1] - o[1], n[2] - o[2]};
                }
                path = ctrl3d::geom::followCurve(m_assemblyBuilder->build(m_document, m_settings.meshQuality()), picked, options);
            }
        } else {
            const bool wholeEdge = source->currentIndex() == 1;
            auto picked = pick(wholeEdge ? tr("Click on the edge to follow, then Enter.")
                                         : tr("Click the path's points on the model (two on one edge: along the edge), then Enter."));
            if (picked.empty()) return;
            QApplication::setOverrideCursor(Qt::WaitCursor);
            const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
            if (wholeEdge) {
                picked = ctrl3d::geom::edgeAt(built, picked.front(), 5.0, true);
                if (picked.empty()) {
                    QApplication::restoreOverrideCursor();
                    report->setText(QStringLiteral("<span style='color:#d33'>") + tr("No edge of the model near where you clicked.") + QStringLiteral("</span>"));
                    return;
                }
                options.alongEdges = true;
            }
            path = ctrl3d::geom::followCurve(built, picked, options);
        }
        std::vector<std::array<double, 3>> positions, normals;
        for (const auto& p : path) {
            positions.push_back(toBase(p.position, false));
            normals.push_back(toBase(p.normal, true));
        }
        rb::CurveSettings cs;
        cs.speed = speed->value();
        cs.blend = blend->value();
        cs.approach = approach->value();
        cs.standoff = standoff->value();
        cs.lead = lead->value();
        cs.work = work->value();
        cs.optimiseSpin = optimise->isChecked();
        cs.prefix = rb::nextCurvePrefix(state->program);
        if (weave->currentIndex() > 0) {
            rb::Weave w;
            w.pattern = weave->currentData().toString().toStdString();
            w.amplitude = amplitude->value();
            w.wavelength = wavelength->value();
            rb::weavePath(positions, normals, w, &cs.along);
        }
        {
            const auto now = currentAxes();
            cs.externals.assign(now.begin() + static_cast<std::ptrdiff_t>(std::min(now.size(), state->model->axes().size())), now.end());
        }
        const auto added = rb::addCurve(*state->model, state->program, positions, normals, seedAxes(), cs);
        QApplication::restoreOverrideCursor();
        if (!added.problems.empty()) {
            report->setText(QStringLiteral("<span style='color:#d33'>") + QString::fromStdString(added.problems.front()).toHtmlEscaped() + QStringLiteral("</span>"));
            return;
        }
        fillPoints();
        (*fillSteps)();
        keep();
        statusBar()->showMessage(tr("Path %1: %2 points, the tool turned %3° about its axis.")
                                     .arg(QString::fromStdString(cs.prefix.substr(0, cs.prefix.size() - 1)))
                                     .arg(path.size())
                                     .arg(added.spin, 0, 'f', 0),
                                 8000);
    });
    connect(pointWork, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        QDialog settings(dialog);
        settings.setWindowTitle(tr("Point Work"));
        auto* form = new QFormLayout(&settings);
        const auto box = [&](double low, double high, double value, const QString& suffix, int decimals = 1) {
            auto* b = new QDoubleSpinBox(&settings);
            b->setRange(low, high);
            b->setDecimals(decimals);
            b->setValue(value);
            b->setSuffix(suffix);
            return b;
        };
        auto* source = new QComboBox(&settings);
        source->addItem(tr("Round holes of the model, facing up"));
        source->addItem(tr("Points clicked on the model"));
        source->addItem(tr("Points from a CSV file"));
        auto* smallest = box(0.1, 1000, 3, QStringLiteral(" mm"));
        auto* largest = box(0.1, 1000, 20, QStringLiteral(" mm"));
        auto* approach = box(0, 1000, 30, QStringLiteral(" mm"));
        auto* depth = box(0, 500, 0, QStringLiteral(" mm"));
        auto* speed = box(1, 2000, 20, QStringLiteral(" mm/s"));
        auto* travel = box(1, 5000, 300, QStringLiteral(" mm/s"));
        auto* dwell = box(0, 60, 0, QStringLiteral(" s"), 2);
        auto* output = new QSpinBox(&settings);
        output->setRange(0, 4096);
        output->setSpecialValueText(tr("none"));
        auto* nearest = new QCheckBox(tr("Shortest way: each next point the nearest"), &settings);
        nearest->setChecked(true);
        form->addRow(tr("Points from:"), source);
        form->addRow(tr("Hole diameter from:"), smallest);
        form->addRow(tr("to:"), largest);
        form->addRow(tr("Approach and retract:"), approach);
        form->addRow(tr("Depth into the surface:"), depth);
        form->addRow(tr("Speed in and out:"), speed);
        form->addRow(tr("Speed between points:"), travel);
        form->addRow(tr("Dwell at the bottom:"), dwell);
        form->addRow(tr("Output on at the bottom:"), output);
        form->addRow(nearest);
        connect(source, &QComboBox::currentIndexChanged, &settings, [=](int i) {
            smallest->setEnabled(i == 0);
            largest->setEnabled(i == 0);
        });
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &settings);
        connect(buttons, &QDialogButtonBox::accepted, &settings, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &settings, &QDialog::reject);
        form->addRow(buttons);
        if (settings.exec() != QDialog::Accepted) return;
        std::vector<std::array<double, 3>> at, normals;  // in the assembly
        const auto fail = [&](const QString& why) {
            QApplication::restoreOverrideCursor();
            report->setText(QStringLiteral("<span style='color:#d33'>") + why.toHtmlEscaped() + QStringLiteral("</span>"));
        };
        if (source->currentIndex() == 0) {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            // The work's holes, not the robots'.
            ctrl3d::core::Document work = m_document;
            for (const auto& r : ctrl3d::io::robotsOf(m_document)) {
                for (const auto id : r.links) {
                    if (const auto* comp = work.findComponent(id)) {
                        auto hidden = *comp;
                        hidden.hidden = true;
                        work.setComponent(id, hidden);
                    }
                }
            }
            const auto built = m_assemblyBuilder->build(work, m_settings.meshQuality());
            for (const auto& h : ctrl3d::geom::holesOf(built, smallest->value(), largest->value(), std::array<double, 3>{0, 1, 0})) {
                at.push_back(h.centre);
                normals.push_back(h.normal);
            }
            if (at.empty()) return fail(tr("No round holes of that size on faces facing up."));
        } else if (source->currentIndex() == 1) {
            at = pick(tr("Click the points on the model, then Enter."));
            if (at.empty()) return;
            QApplication::setOverrideCursor(Qt::WaitCursor);
            const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
            for (const auto& p : at) normals.push_back(ctrl3d::geom::surfaceNormal(built.mesh, p, 1.0).value_or(std::array<double, 3>{0, 1, 0}));
        } else {
            const QString file = QFileDialog::getOpenFileName(dialog, tr("Path Points"), QString(), tr("CSV (*.csv *.txt);;All files (*)"));
            if (file.isEmpty()) return;
            QFile in(file);
            if (!in.open(QIODevice::ReadOnly)) return;
            std::string error;
            const auto csv = rb::curveFromCsv(in.readAll().toStdString(), &error);
            if (!csv) return fail(QString::fromStdString(error));
            QApplication::setOverrideCursor(Qt::WaitCursor);
            // In the program's work frame, its Z out of the work.
            const auto toAssembly = ctrl3d::io::robotBaseNow(m_document, state->placed) * state->program.base;
            const auto o = toAssembly.apply({0, 0, 0});
            for (std::size_t i = 0; i < csv->positions.size(); ++i) {
                at.push_back(toAssembly.apply(csv->positions[i]));
                const auto n = toAssembly.apply(csv->normals.empty() ? std::array<double, 3>{0, 0, 1} : csv->normals[i]);
                normals.push_back({n[0] - o[0], n[1] - o[1], n[2] - o[2]});
            }
        }
        std::vector<std::array<double, 3>> positions, dirs;
        for (std::size_t i = 0; i < at.size(); ++i) {
            positions.push_back(toBase(at[i], false));
            dirs.push_back(toBase(normals[i], true));
        }
        rb::PointWorkSettings ws;
        ws.approach = approach->value();
        ws.depth = depth->value();
        ws.speed = speed->value();
        ws.travelSpeed = travel->value();
        ws.dwell = dwell->value();
        ws.output = output->value();
        ws.nearest = nearest->isChecked();
        ws.prefix = rb::nextPointWorkPrefix(state->program);
        {
            const auto now = currentAxes();
            ws.externals.assign(now.begin() + static_cast<std::ptrdiff_t>(std::min(now.size(), state->model->axes().size())), now.end());
        }
        const auto added = rb::addPointWork(*state->model, state->program, positions, dirs, seedAxes(), ws);
        QApplication::restoreOverrideCursor();
        if (!added.problems.empty()) return fail(QString::fromStdString(added.problems.front()));
        fillPoints();
        (*fillSteps)();
        keep();
        statusBar()->showMessage(tr("%1 points of work added.").arg(at.size()), 8000);
    });
    connect(gcodeButton, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        const QString file = QFileDialog::getOpenFileName(dialog, tr("G-code"), QString(), tr("G-code (*.nc *.ngc *.gcode *.tap *.cnc *.txt);;All files (*)"));
        if (file.isEmpty()) return;
        QFile in(file);
        if (!in.open(QIODevice::ReadOnly)) return;
        const std::string text = in.readAll().toStdString();
        QDialog settings(dialog);
        settings.setWindowTitle(tr("G-code"));
        auto* form = new QFormLayout(&settings);
        auto* frame = new QComboBox(&settings);
        frame->addItem(tr("The program's work frame"), QString());
        for (const auto& b : state->program.bases) frame->addItem(QString::fromStdString(b.name), QString::fromStdString(b.name));
        auto* rapid = new QDoubleSpinBox(&settings);
        rapid->setRange(1, 5000);
        rapid->setValue(500);
        rapid->setSuffix(QStringLiteral(" mm/s"));
        auto* blend = new QDoubleSpinBox(&settings);
        blend->setRange(0, 20);
        blend->setValue(0.5);
        blend->setSuffix(QStringLiteral(" mm"));
        auto* spin = new QDoubleSpinBox(&settings);
        spin->setRange(-360, 360);
        spin->setSuffix(QStringLiteral("°"));
        auto* output = new QSpinBox(&settings);
        output->setRange(0, 4096);
        output->setSpecialValueText(tr("none"));
        form->addRow(tr("Coordinates in:"), frame);
        form->addRow(tr("Rapid moves (G0):"), rapid);
        form->addRow(tr("Blend:"), blend);
        form->addRow(tr("Tool turned about its axis:"), spin);
        form->addRow(tr("Output on while cutting or extruding:"), output);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &settings);
        connect(buttons, &QDialogButtonBox::accepted, &settings, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &settings, &QDialog::reject);
        form->addRow(buttons);
        if (settings.exec() != QDialog::Accepted) return;
        std::string error;
        const auto moves = rb::parseGcode(text, &error);
        const auto fail = [&](const std::string& why) {
            QApplication::restoreOverrideCursor();
            report->setText(QStringLiteral("<span style='color:#d33'>") + QString::fromStdString(why).toHtmlEscaped() + QStringLiteral("</span>"));
        };
        if (moves.empty()) return fail(error.empty() ? "No moves in the G-code" : error);
        rb::GcodeSettings gs;
        gs.frame = frame->currentData().toString().toStdString();
        gs.rapidSpeed = rapid->value();
        gs.blend = blend->value();
        gs.spin = spin->value();
        gs.output = output->value();
        gs.prefix = rb::nextGcodePrefix(state->program);
        {
            const auto now = currentAxes();
            gs.externals.assign(now.begin() + static_cast<std::ptrdiff_t>(std::min(now.size(), state->model->axes().size())), now.end());
        }
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto added = rb::addGcode(*state->model, state->program, moves, seedAxes(), gs);
        if (!added.problems.empty()) return fail(added.problems.front());
        QApplication::restoreOverrideCursor();
        fillPoints();
        (*fillSteps)();
        keep();
        statusBar()->showMessage(tr("G-code: %1 moves, %2 points.").arg(moves.size()).arg(added.points), 8000);
    });
    const auto addOther = [=, this](rb::StepType type) {
        rb::ProgramStep s;
        s.type = type;
        if (type == rb::StepType::Place) {
            s.text = "0 0 0 0 0 0";
            s.value = true;
        }
        if (type == rb::StepType::Call) {
            for (const auto& other : ctrl3d::io::programsOf(m_document)) {
                if (other.robot == state->program.robot && other.name != state->program.name) s.text = other.name;
            }
        }
        const int at = steps->currentRow() >= 0 ? steps->currentRow() + 1 : static_cast<int>(state->program.steps.size());
        state->program.steps.insert(state->program.steps.begin() + std::min<std::size_t>(static_cast<std::size_t>(at), state->program.steps.size()), s);
        (*fillSteps)();
        steps->selectRow(at);
        keep();
    };
    for (const auto& [type, action] : moreAdders) connect(action, &QAction::triggered, dialog, [=, type = type] { addOther(type); });
    for (const auto& [type, button] : adders) {
        connect(button, &QPushButton::clicked, dialog, [=, type = type] {
            rb::ProgramStep s;
            s.type = type;
            if (type == rb::StepType::LIN || type == rb::StepType::CIRC) s.speed = 250.0;
            if (type == rb::StepType::Wait) s.seconds = 1.0;
            const QStringList names = pointNames();
            const int row = points->currentRow();
            if (!names.isEmpty()) s.point = (row >= 0 && row < names.size() ? names[row] : names.back()).toStdString();
            if (type == rb::StepType::CIRC && names.size() > 1) s.via = names[std::max<qsizetype>(0, names.indexOf(QString::fromStdString(s.point)) - 1)].toStdString();
            const int at = steps->currentRow() >= 0 ? steps->currentRow() + 1 : static_cast<int>(state->program.steps.size());
            state->program.steps.insert(state->program.steps.begin() + std::min<std::size_t>(static_cast<std::size_t>(at), state->program.steps.size()), s);
            (*fillSteps)();
            steps->selectRow(at);
            keep();
        });
    }
    const auto moveStep = [=](int by) {
        const int row = steps->currentRow();
        const int to = row + by;
        if (row < 0 || to < 0 || to >= static_cast<int>(state->program.steps.size())) return;
        std::swap(state->program.steps[static_cast<std::size_t>(row)], state->program.steps[static_cast<std::size_t>(to)]);
        (*fillSteps)();
        steps->selectRow(to);
        keep();
    };
    connect(up, &QPushButton::clicked, dialog, [=] { moveStep(-1); });
    connect(down, &QPushButton::clicked, dialog, [=] { moveStep(1); });
    connect(removeStep, &QPushButton::clicked, dialog, [=] {
        const int row = steps->currentRow();
        if (row < 0 || row >= static_cast<int>(state->program.steps.size())) return;
        state->program.steps.erase(state->program.steps.begin() + row);
        (*fillSteps)();
        keep();
    });
    connect(calibrate, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        QDialog d(dialog);
        d.setWindowTitle(tr("Calibrate"));
        auto* l = new QVBoxLayout(&d);
        auto* kind = new QComboBox(&d);
        kind->addItem(tr("Tool (TCP), 4 or more points"));
        kind->addItem(tr("Work frame, 3 points"));
        l->addWidget(kind);
        auto* help = new QLabel(&d);
        help->setWordWrap(true);
        l->addWidget(help);
        auto* list = new QTableWidget(0, 2, &d);
        list->setHorizontalHeaderLabels({tr("Point"), tr("Use as")});
        list->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        list->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        list->verticalHeader()->hide();
        l->addWidget(list, 1);
        auto* result = new QLabel(&d);
        result->setWordWrap(true);
        result->setTextInteractionFlags(Qt::TextSelectableByMouse);
        l->addWidget(result);
        auto* buttons = new QDialogButtonBox(&d);
        auto* compute = buttons->addButton(tr("Compute"), QDialogButtonBox::ActionRole);
        auto* use = buttons->addButton(tr("Use"), QDialogButtonBox::AcceptRole);
        buttons->addButton(QDialogButtonBox::Cancel);
        use->setEnabled(false);
        l->addWidget(buttons);
        const auto& pts = state->program.points;
        const auto fill = [=, &d] {
            list->setRowCount(static_cast<int>(pts.size()));
            const bool frame = kind->currentIndex() == 1;
            help->setText(frame ? tr("Touch with the tool (its TCP set first) the frame's origin, a point on its +X axis and a point on "
                                     "the +Y side of its XY plane; teach each as a point and choose them here.")
                                : tr("Touch one fixed point (a cone's tip) with the tool's tip from 4 or more poses turned "
                                     "differently (the more, the better); teach each as a point and tick them here."));
            for (int i = 0; i < list->rowCount(); ++i) {
                auto* item = new QTableWidgetItem(QString::fromStdString(pts[static_cast<std::size_t>(i)].name));
                item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
                list->setItem(i, 0, item);
                auto* role = new QComboBox(list);
                if (frame) role->addItems({tr("-"), tr("Origin"), tr("On +X"), tr("+Y side")});
                else role->addItems({tr("-"), tr("Touch")});
                list->setCellWidget(i, 1, role);
            }
            result->clear();
            use->setEnabled(false);
            (void)d;
        };
        fill();
        connect(kind, &QComboBox::currentIndexChanged, &d, [=](int) { fill(); });
        auto computed = std::make_shared<std::optional<ctrl3d::core::Transform>>();
        connect(compute, &QPushButton::clicked, &d, [=] {
            const std::size_t n = state->model->axes().size();
            const auto flange = [&](std::vector<double> a) {
                a.resize(n, 0.0);
                return rb::flangePose(*state->model, a);
            };
            computed->reset();
            if (kind->currentIndex() == 0) {
                std::vector<ctrl3d::core::Transform> poses;
                QStringList names;
                for (int i = 0; i < list->rowCount(); ++i) {
                    if (static_cast<QComboBox*>(list->cellWidget(i, 1))->currentIndex() == 1) {
                        poses.push_back(flange(pts[static_cast<std::size_t>(i)].axes));
                        names << list->item(i, 0)->text();
                    }
                }
                const auto cal = rb::calibrateTcp(poses);
                QStringList lines;
                if (!cal.errors.empty()) {
                    lines << tr("<b>TCP on the flange: X %1  Y %2  Z %3 mm</b>").arg(cal.tcp[0], 0, 'f', 2).arg(cal.tcp[1], 0, 'f', 2).arg(cal.tcp[2], 0, 'f', 2);
                    lines << tr("Largest error %1 mm, poses turned up to %2 degrees apart.").arg(cal.maxError, 0, 'f', 2).arg(cal.spread, 0, 'f', 0);
                    for (std::size_t k = 0; k < cal.errors.size(); ++k) lines << QStringLiteral("%1: %2 mm").arg(names[static_cast<int>(k)]).arg(cal.errors[k], 0, 'f', 2);
                }
                if (!cal.problem.empty()) lines << QStringLiteral("<span style='color:#d33'>") + QString::fromStdString(cal.problem).toHtmlEscaped() + QStringLiteral("</span>");
                result->setText(lines.join(QStringLiteral("<br>")));
                if (cal.ok) {
                    ctrl3d::core::Transform t = state->program.tool;
                    t.m[3] = cal.tcp[0];
                    t.m[7] = cal.tcp[1];
                    t.m[11] = cal.tcp[2];
                    *computed = t;
                }
            } else {
                std::array<std::optional<std::array<double, 3>>, 3> at;
                for (int i = 0; i < list->rowCount(); ++i) {
                    const int role = static_cast<QComboBox*>(list->cellWidget(i, 1))->currentIndex();
                    if (role < 1) continue;
                    const auto t = flange(pts[static_cast<std::size_t>(i)].axes) * state->program.tool;
                    at[static_cast<std::size_t>(role - 1)] = std::array<double, 3>{t.m[3], t.m[7], t.m[11]};
                }
                if (!at[0] || !at[1] || !at[2]) {
                    result->setText(tr("Choose a point for the origin, one on +X and one on the +Y side."));
                } else if (auto f = rb::frameFrom3Points(*at[0], *at[1], *at[2])) {
                    const auto r = rb::toRpy(*f);
                    result->setText(tr("<b>Work frame: X %1  Y %2  Z %3  A %4  B %5  C %6</b> (in the robot's base)")
                                        .arg(f->m[3], 0, 'f', 2).arg(f->m[7], 0, 'f', 2).arg(f->m[11], 0, 'f', 2)
                                        .arg(r[2], 0, 'f', 2).arg(r[1], 0, 'f', 2).arg(r[0], 0, 'f', 2));
                    *computed = *f;
                } else {
                    result->setText(tr("The 3 points are on one line."));
                }
            }
            use->setEnabled(computed->has_value());
        });
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        d.resize(560, 520);
        if (d.exec() != QDialog::Accepted || !computed->has_value()) return;
        if (kind->currentIndex() == 0) {
            state->program.tool = **computed;
            state->quiet = true;
            const auto abc = rb::toRpy(state->program.tool);
            const double t[6] = {state->program.tool.m[3], state->program.tool.m[7], state->program.tool.m[11], abc[2], abc[1], abc[0]};
            for (int k = 0; k < 6; ++k) tool[static_cast<std::size_t>(k)]->setValue(t[k]);
            state->quiet = false;
            fillPoints();
        } else {
            state->program.base = **computed;
            showFrame();
        }
        keep();
    });
    connect(framesButton, &QPushButton::clicked, dialog, [=] {
        QDialog d(dialog);
        d.setWindowTitle(tr("Tools and Frames"));
        auto* l = new QVBoxLayout(&d);
        auto* note = new QLabel(tr("Tool 1 and Base 1 are the program's own (above). These come after them, by name: a tool's TCP on the "
                                   "flange, a work frame in the robot's base (X Y Z mm, A B C degrees)."),
                                &d);
        note->setWordWrap(true);
        l->addWidget(note);
        auto* table = new QTableWidget(0, 8, &d);
        table->setHorizontalHeaderLabels({tr("Kind"), tr("Name"), QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z"), QStringLiteral("A"),
                                          QStringLiteral("B"), QStringLiteral("C")});
        table->verticalHeader()->hide();
        table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        table->setColumnWidth(0, 120);
        for (int k = 2; k < 8; ++k) table->setColumnWidth(k, 86);
        const auto addRow = [=](bool isTool, const rb::NamedFrame& f) {
            const int r = table->rowCount();
            table->insertRow(r);
            auto* kind = new QComboBox(table);
            kind->addItems({tr("Tool"), tr("Work frame")});
            kind->setCurrentIndex(isTool ? 0 : 1);
            table->setCellWidget(r, 0, kind);
            table->setItem(r, 1, new QTableWidgetItem(QString::fromStdString(f.name)));
            const auto abc = rb::toRpy(f.frame);
            const double v[6] = {f.frame.m[3], f.frame.m[7], f.frame.m[11], abc[2], abc[1], abc[0]};
            for (int k = 0; k < 6; ++k) {
                auto* b = new QDoubleSpinBox(table);
                b->setRange(k < 3 ? -10000 : -360, k < 3 ? 10000 : 360);
                b->setDecimals(k < 3 ? 1 : 2);
                b->setValue(v[k]);
                table->setCellWidget(r, 2 + k, b);
            }
        };
        for (const auto& t : state->program.tools) addRow(true, t);
        for (const auto& b : state->program.bases) addRow(false, b);
        l->addWidget(table, 1);
        auto* rowButtons = new QHBoxLayout;
        auto* addTool = new QPushButton(tr("Add Tool"), &d);
        auto* addFrame = new QPushButton(tr("Add Work Frame"), &d);
        auto* removeRow = new QPushButton(tr("Delete"), &d);
        rowButtons->addWidget(addTool);
        rowButtons->addWidget(addFrame);
        rowButtons->addStretch();
        rowButtons->addWidget(removeRow);
        l->addLayout(rowButtons);
        connect(addTool, &QPushButton::clicked, &d, [=] { addRow(true, {"Tool" + std::to_string(table->rowCount() + 2), state->program.tool}); });
        connect(addFrame, &QPushButton::clicked, &d, [=] { addRow(false, {"Base" + std::to_string(table->rowCount() + 2), state->program.base}); });
        connect(removeRow, &QPushButton::clicked, &d, [=] {
            if (table->currentRow() >= 0) table->removeRow(table->currentRow());
        });
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        d.resize(900, 380);
        if (d.exec() != QDialog::Accepted) return;
        state->program.tools.clear();
        state->program.bases.clear();
        for (int r = 0; r < table->rowCount(); ++r) {
            const auto value = [&](int k) { return static_cast<QDoubleSpinBox*>(table->cellWidget(r, 2 + k))->value(); };
            rb::NamedFrame f;
            f.name = table->item(r, 1) ? table->item(r, 1)->text().trimmed().toStdString() : std::string();
            if (f.name.empty()) continue;
            f.frame = rb::fromRpy(value(0), value(1), value(2), value(5), value(4), value(3));
            (static_cast<QComboBox*>(table->cellWidget(r, 0))->currentIndex() == 0 ? state->program.tools : state->program.bases).push_back(f);
        }
        (*fillSteps)();
        keep();
    });
    connect(clearPath, &QPushButton::clicked, dialog, [=, this] {
        const int row = steps->currentRow();
        if (!state->model || row < 0 || row >= static_cast<int>(state->program.steps.size())) return;
        const rb::ProgramStep step = state->program.steps[static_cast<std::size_t>(row)];
        const auto* goal = state->program.find(step.point);
        if (!goal || (step.type != rb::StepType::PTP && step.type != rb::StepType::LIN)) {
            report->setText(tr("Choose a PTP or LIN step to a point."));
            return;
        }
        std::vector<double> start = currentAxes();
        for (int k = row - 1; k >= 0; --k) {
            if (const auto* p = state->program.find(state->program.steps[static_cast<std::size_t>(k)].point)) {
                start = p->axes;
                break;
            }
        }
        std::vector<ctrl3d::core::JointId> driven;
        for (int k : state->model->axes()) {
            if (static_cast<std::size_t>(k) < state->placed.joints.size()) driven.push_back(state->placed.joints[static_cast<std::size_t>(k)]);
        }
        for (const auto& e : state->program.externals) {
            for (const auto& j : m_document.joints()) {
                if (j.name == e.joint) driven.push_back(j.id);
            }
        }
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        double gap = clearance->value();
        std::vector<ctrl3d::geom::CollisionPair> skipped;
        for (const auto& [a, b] : ctrl3d::io::skippedPairs(m_document)) skipped.push_back({a, b});
        const auto freeLinks = [=](const std::vector<double>& q) {
            const std::vector<double> arm(q.begin(), q.begin() + static_cast<std::ptrdiff_t>(std::min(q.size(), state->model->axes().size())));
            return ctrl3d::io::robotFreeLinks(state->placed, *state->model, arm);
        };
        auto cellPtr = std::make_unique<ctrl3d::geom::CellCollisions>(m_document, built, driven, gap, freeLinks, skipped);
        bool gapDropped = false;
        if (gap > 0 && (!cellPtr->clear(start) || !cellPtr->clear(goal->axes))) {
            gap = 0.0;  // an end nearer than the gap (a point on a table): only crossing counts
            gapDropped = true;
            cellPtr = std::make_unique<ctrl3d::geom::CellCollisions>(m_document, built, driven, 0.0, freeLinks, skipped);
        }
        auto& cell = *cellPtr;
        const auto plan = rb::planFreePath(*state->model, start, goal->axes, [&](const std::vector<double>& q) { return cell.clear(q); });
        QApplication::restoreOverrideCursor();
        if (!plan.ok) {
            QStringList hits;
            for (const std::vector<double>* q : {static_cast<const std::vector<double>*>(&start), &goal->axes}) {
                for (const auto& h : cell.hits(*q)) {
                    const auto* a = m_document.findComponent(h.a);
                    const auto* b = m_document.findComponent(h.b);
                    hits << QStringLiteral("%1 / %2").arg(a ? QString::fromStdString(a->name) : QString(), b ? QString::fromStdString(b->name) : QString());
                }
            }
            report->setText(QStringLiteral("<span style='color:#d33'>") + tr("No clear way: %1").arg(QString::fromStdString(plan.problem).toHtmlEscaped()) +
                            (hits.isEmpty() ? QString() : QStringLiteral(" (") + hits.join(QStringLiteral(", ")).toHtmlEscaped() + QStringLiteral(")")) +
                            QStringLiteral("</span>"));
            return;
        }
        auto& stepsNow = state->program.steps;
        const std::string prefix = step.point + "_V";
        int at = row;
        while (at > 0 && stepsNow[static_cast<std::size_t>(at - 1)].type == rb::StepType::PTP && stepsNow[static_cast<std::size_t>(at - 1)].point.rfind(prefix, 0) == 0) {
            stepsNow.erase(stepsNow.begin() + at - 1);
            --at;
        }
        std::erase_if(state->program.points, [&](const rb::ProgramPoint& p) { return p.name.rfind(prefix, 0) == 0; });
        for (std::size_t k = 0; k < plan.waypoints.size(); ++k) {
            const std::string n = prefix + std::to_string(k + 1);
            state->program.points.push_back({n, plan.waypoints[k]});
            rb::ProgramStep s;
            s.point = n;
            s.speed = step.type == rb::StepType::PTP ? step.speed : 50.0;
            s.comment = k == 0 ? tr("clear of the cell (planned)").toStdString() : std::string();
            stepsNow.insert(stepsNow.begin() + at + static_cast<std::ptrdiff_t>(k), s);
        }
        fillPoints();
        (*fillSteps)();
        steps->selectRow(at + static_cast<int>(plan.waypoints.size()));
        keep();
        if (gapDropped) report->setText(report->text() + QStringLiteral("<br><span style='color:#b70'>") +
                                         tr("An end of the move is nearer than the clearance to something: planned without it.") + QStringLiteral("</span>"));
        statusBar()->showMessage(plan.waypoints.empty() ? tr("The move is clear as it is")
                                                        : tr("%n point(s) added around the cell (%1 checks, %2 s)", nullptr, static_cast<int>(plan.waypoints.size()))
                                                              .arg(plan.checks).arg(plan.seconds, 0, 'f', 2),
                                 6000);
    });
    connect(steps, &QTableWidget::itemChanged, dialog, [=](QTableWidgetItem* item) {
        if (state->quiet || item->column() != 7) return;
        state->program.steps[static_cast<std::size_t>(item->row())].comment = item->text().toStdString();
        keep();
    });
    // Playing: the frame at the time in the view.
    const auto show = [=, this] {
        if (!state->line || state->line->frames.empty()) return;
        const std::size_t k = ctrl3d::core::study::frameAt(*state->line, state->time);
        previewFrame(state->line->frames[k]);
        const QSignalBlocker quiet(scrub);
        scrub->setValue(state->line->duration > 0 ? static_cast<int>(1000 * state->time / state->line->duration) : 0);
        QString said;
        for (const auto& e : state->result.events) {
            if (e.t > state->time + 1e-9) break;
            // Shown while its step lasts, and a moment after.
            const auto step = static_cast<std::size_t>(std::max(0, e.step));
            const double until = (step < state->result.stepEnd.size() ? state->result.stepEnd[step] : e.t) + 1.5;
            if (state->time > until) {
                said.clear();
                continue;
            }
            if (e.type == rb::StepType::Message) said = tr("Message: %1").arg(QString::fromStdString(e.text));
            else if (e.type == rb::StepType::Pause) said = tr("Paused: %1").arg(QString::fromStdString(e.text));
            else if (e.type == rb::StepType::WaitInput) said = tr("Waiting for input %1 = %2").arg(e.output).arg(e.value ? 1 : 0);
        }
        clock->setText(tr("%1 of %2 s").arg(state->time, 0, 'f', 2).arg(state->line->duration, 0, 'f', 2) +
                       (said.isEmpty() ? QString() : QStringLiteral("   ") + said));
        for (std::size_t i = 0; i < state->result.stepStart.size(); ++i) {
            if (state->time >= state->result.stepStart[i] - 1e-9 && state->time <= state->result.stepEnd[i] + 1e-9) {
                const QSignalBlocker q2(steps);
                steps->selectRow(static_cast<int>(i));
            }
        }
    };
    connect(&state->timer, &QTimer::timeout, dialog, [=] {
        if (!state->line) return;
        state->time += 0.033;
        if (state->time >= state->line->duration) {
            state->time = state->line->duration;
            state->timer.stop();
            run->setText(tr("Run"));
        }
        show();
    });
    connect(run, &QPushButton::clicked, dialog, [=, this] {
        if (state->timer.isActive()) {
            state->timer.stop();
            run->setText(tr("Run"));
            return;
        }
        if (!state->line) {
            std::string error;
            state->line = ctrl3d::io::programTimeline(m_document, state->program, 30.0, &state->result, &error, gravity());
            if (!state->line) {
                report->setText(QString::fromStdString(error));
                return;
            }
        }
        if (state->time >= state->line->duration - 1e-9) state->time = 0.0;
        state->timer.start(33);
        run->setText(tr("Stop"));
    });
    connect(scrub, &QSlider::valueChanged, dialog, [=](int v) {
        if (!state->line) return;
        state->timer.stop();
        run->setText(tr("Run"));
        state->time = state->line->duration * v / 1000.0;
        show();
    });
    connect(reach, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        const auto env = rb::reachEnvelope(*state->model, state->program.tool);
        const auto now = rb::flangePose(*state->model, currentAxes()) * state->program.tool;
        QDialog view(dialog);
        view.setWindowTitle(tr("Reach of %1").arg(QString::fromStdString(state->model->name)));
        auto* l = new QVBoxLayout(&view);
        l->addWidget(new ReachView(env, {now.m[3], now.m[11]}, tr("Reach %1 mm from the first axis; the dot: the tool now").arg(env.reach, 0, 'f', 0), &view));
        auto* note = new QLabel(tr("From the side, in the robot's base: its first axis at 0, the wrist straight. Inside the band the tool gets to."), &view);
        note->setWordWrap(true);
        l->addWidget(note);
        view.exec();
    });
    connect(cycleButton, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        const auto rep = rb::cycleReport(*state->model, state->program, state->result);
        QDialog view(dialog);
        view.setWindowTitle(tr("Cycle Time of %1").arg(QString::fromStdString(state->program.name)));
        view.resize(820, 560);
        auto* l = new QVBoxLayout(&view);
        const auto pct = [&](double x) { return rep.total > 0 ? x / rep.total * 100.0 : 0.0; };
        auto* head = new QLabel(tr("<b>%1 s</b> a cycle: moving %2 s (%3 %), waiting %4 s (%5 %), switching %6 s (%7 %), called programs %8 s (%9 %).")
                                    .arg(rep.total, 0, 'f', 2)
                                    .arg(rep.moving, 0, 'f', 2).arg(pct(rep.moving), 0, 'f', 0)
                                    .arg(rep.waiting, 0, 'f', 2).arg(pct(rep.waiting), 0, 'f', 0)
                                    .arg(rep.switching, 0, 'f', 2).arg(pct(rep.switching), 0, 'f', 0)
                                    .arg(rep.calling, 0, 'f', 2).arg(pct(rep.calling), 0, 'f', 0),
                                &view);
        head->setWordWrap(true);
        l->addWidget(head);
        auto* table = new QTableWidget(static_cast<int>(rep.rows.size()), 7, &view);
        table->setHorizontalHeaderLabels({tr("Step"), tr("Move"), tr("To"), tr("Time"), tr("Share"), tr("Way"), tr("Speed")});
        table->verticalHeader()->hide();
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Stretch);
        double longest = 0.0;
        for (const auto& r : rep.rows) longest = std::max(longest, r.seconds);
        for (int i = 0; i < table->rowCount(); ++i) {
            const auto& r = rep.rows[static_cast<std::size_t>(i)];
            const bool slow = std::find(rep.slowest.begin(), rep.slowest.end(), r.step) != rep.slowest.end();
            const auto item = [&](const QString& text) {
                auto* it = new QTableWidgetItem(text);
                if (slow) it->setForeground(QColor(0xd9, 0x48, 0x1c));
                return it;
            };
            table->setItem(i, 0, item(QString::number(r.step)));
            table->setItem(i, 1, item(QString::fromStdString(r.type)));
            table->setItem(i, 2, item(QString::fromStdString(r.target)));
            table->setItem(i, 3, item(QStringLiteral("%1 s").arg(r.seconds, 0, 'f', 2)));
            auto* bar = new QProgressBar(table);
            bar->setRange(0, 1000);
            bar->setValue(longest > 0 ? static_cast<int>(std::lround(r.seconds / longest * 1000)) : 0);
            bar->setFormat(QStringLiteral("%1 %").arg(r.share * 100.0, 0, 'f', 1));
            table->setCellWidget(i, 4, bar);
            table->setItem(i, 5, item(r.distance > 0 ? QStringLiteral("%1 mm").arg(r.distance, 0, 'f', 0) : QString()));
            table->setItem(i, 6, item(r.speed > 0 ? QStringLiteral("%1 mm/s").arg(r.speed, 0, 'f', 0) : QString()));
        }
        l->addWidget(table, 1);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &view);
        QPushButton* save = buttons->addButton(tr("Save CSV..."), QDialogButtonBox::ActionRole);
        connect(save, &QPushButton::clicked, &view, [&] {
            const QString path = QFileDialog::getSaveFileName(&view, tr("Save CSV"), QString::fromStdString(state->program.name) + QStringLiteral("_cycle.csv"), tr("CSV (*.csv)"));
            if (path.isEmpty()) return;
            std::ofstream out(path.toStdString(), std::ios::binary);
            out << rb::cycleCsv(rep);
        });
        connect(buttons, &QDialogButtonBox::rejected, &view, &QDialog::reject);
        l->addWidget(buttons);
        view.exec();
    });
    connect(mechanismsButton, &QPushButton::clicked, dialog, [=, this] {
        if (m_document.joints().empty()) {
            QMessageBox::information(dialog, tr("Mechanisms"), tr("Join the tool's moving parts with joints first (Assembly > Joint): a finger "
                                                                  "sliding on the gripper's body, the body on the robot's flange."));
            return;
        }
        QDialog d(dialog);
        d.setWindowTitle(tr("Mechanisms"));
        d.resize(720, 420);
        auto* l = new QVBoxLayout(&d);
        auto* help = new QLabel(tr("Each row: a joint of a mechanism, its value open and closed. Rows with the same mechanism name move "
                                   "together, when its output comes on (GRIP, OUT on) and off (RELEASE, OUT off)."),
                                &d);
        help->setWordWrap(true);
        l->addWidget(help);
        auto* table = new QTableWidget(0, 6, &d);
        table->setHorizontalHeaderLabels({tr("Mechanism"), tr("Output"), tr("Time"), tr("Joint"), tr("Open"), tr("Closed")});
        table->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Stretch);
        table->verticalHeader()->hide();
        l->addWidget(table, 1);
        const auto addRow = [&](const std::string& name, int out, double seconds, const std::string& joint, double open, double closed) {
            const int r = table->rowCount();
            table->insertRow(r);
            table->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(name)));
            auto* o = new QSpinBox(table);
            o->setRange(1, 4096);
            o->setValue(out);
            table->setCellWidget(r, 1, o);
            auto* sec = new QDoubleSpinBox(table);
            sec->setRange(0, 60);
            sec->setDecimals(2);
            sec->setSuffix(QStringLiteral(" s"));
            sec->setValue(seconds);
            table->setCellWidget(r, 2, sec);
            auto* j = new QComboBox(table);
            for (const auto& x : m_document.joints()) j->addItem(QString::fromStdString(x.name));
            j->setCurrentText(QString::fromStdString(joint));
            table->setCellWidget(r, 3, j);
            for (int c = 4; c < 6; ++c) {
                auto* v = new QDoubleSpinBox(table);
                v->setRange(-100000, 100000);
                v->setDecimals(2);
                v->setValue(c == 4 ? open : closed);
                table->setCellWidget(r, c, v);
            }
        };
        for (const auto& m : ctrl3d::io::toolMechanismsOf(m_document)) {
            for (const auto& j : m.joints) addRow(m.name, m.output, m.seconds, j.joint, j.open, j.closed);
        }
        auto* rowButtons = new QHBoxLayout;
        auto* add = new QPushButton(tr("Add Joint"), &d);
        auto* remove = new QPushButton(tr("Delete"), &d);
        rowButtons->addWidget(add);
        rowButtons->addWidget(remove);
        rowButtons->addStretch();
        l->addLayout(rowButtons);
        connect(add, &QPushButton::clicked, &d, [&] {
            const auto& j = m_document.joints().back();
            addRow("Gripper", 1, 0.3, j.name, j.low, j.high);
        });
        connect(remove, &QPushButton::clicked, &d, [&] {
            if (table->currentRow() >= 0) table->removeRow(table->currentRow());
        });
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        if (d.exec() != QDialog::Accepted) return;
        std::map<std::string, rb::ToolMechanism> made;
        for (int r = 0; r < table->rowCount(); ++r) {
            const std::string name = table->item(r, 0) ? table->item(r, 0)->text().trimmed().toStdString() : std::string();
            if (name.empty()) continue;
            auto& m = made[name];
            m.name = name;
            m.output = static_cast<QSpinBox*>(table->cellWidget(r, 1))->value();
            m.seconds = static_cast<QDoubleSpinBox*>(table->cellWidget(r, 2))->value();
            m.joints.push_back({static_cast<QComboBox*>(table->cellWidget(r, 3))->currentText().toStdString(),
                                static_cast<QDoubleSpinBox*>(table->cellWidget(r, 4))->value(), static_cast<QDoubleSpinBox*>(table->cellWidget(r, 5))->value()});
        }
        auto properties = m_document.properties();
        for (auto it = properties.begin(); it != properties.end();) {
            it = it->first.rfind(rb::kToolMechanismProperty, 0) == 0 ? properties.erase(it) : std::next(it);
        }
        for (const auto& [name, m] : made) properties[std::string(rb::kToolMechanismProperty) + name] = rb::mechanismText(m);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Tool mechanisms"));
        keep();
    });
    connect(paintButton, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        QDialog d(dialog);
        d.setWindowTitle(tr("Paint"));
        auto* form = new QFormLayout(&d);
        auto* parts = new QListWidget(&d);
        std::vector<ctrl3d::core::ComponentId> robotLinks;
        for (const auto& r : ctrl3d::io::robotsOf(m_document)) robotLinks.insert(robotLinks.end(), r.links.begin(), r.links.end());
        for (const auto& c : m_document.components()) {
            if (std::find(robotLinks.begin(), robotLinks.end(), c.id) != robotLinks.end()) continue;
            auto* it = new QListWidgetItem(QString::fromStdString(c.name), parts);
            it->setData(Qt::UserRole, static_cast<qulonglong>(c.id));
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            it->setCheckState(Qt::Unchecked);
        }
        parts->setMaximumHeight(140);
        const auto box = [&](double low, double high, double value, const QString& suffix) {
            auto* b = new QDoubleSpinBox(&d);
            b->setRange(low, high);
            b->setValue(value);
            b->setSuffix(suffix);
            return b;
        };
        auto* angle = box(5, 120, 40, QStringLiteral("°"));
        auto* rate = box(0.1, 1000, 20, QStringLiteral(" µm/s"));
        auto* distance = box(10, 2000, 200, QStringLiteral(" mm"));
        auto* wanted = box(0, 1000, 20, QStringLiteral(" µm"));
        auto* output = new QSpinBox(&d);
        output->setRange(0, 4096);
        output->setSpecialValueText(tr("always"));
        output->setValue(1);
        auto* up = new QCheckBox(tr("Count only the faces turned up (the painted side)"), &d);
        up->setChecked(true);
        form->addRow(tr("Painted parts:"), parts);
        form->addRow(tr("Spray cone:"), angle);
        form->addRow(tr("Film per second, straight on:"), rate);
        form->addRow(tr("At the distance:"), distance);
        form->addRow(tr("Gun on with output:"), output);
        form->addRow(tr("Film wanted:"), wanted);
        form->addRow(up);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        form->addRow(buttons);
        if (d.exec() != QDialog::Accepted) return;
        std::vector<ctrl3d::core::ComponentId> targets;
        for (int i = 0; i < parts->count(); ++i) {
            if (parts->item(i)->checkState() == Qt::Checked) targets.push_back(parts->item(i)->data(Qt::UserRole).toULongLong());
        }
        if (targets.empty()) return;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const auto& run = state->result;
        const int out = output->value();
        const double dt = 0.02;
        const auto base = ctrl3d::io::robotBaseNow(m_document, state->placed);
        std::vector<ctrl3d::core::Transform> gun;
        for (double t = 0.0; t <= run.duration + 1e-9; t += dt) {
            bool on = out == 0;
            for (const auto& e : run.events) {
                if (e.type == rb::StepType::Output && e.output == out && e.t <= t + 1e-9) on = e.value;
            }
            if (!on) continue;
            auto q = run.axesAt(t);
            q.resize(state->model->axes().size());
            gun.push_back(base * rb::flangePose(*state->model, q) * state->program.tool);
        }
        ctrl3d::geom::PaintGun g;
        g.angle = angle->value();
        g.rate = rate->value();
        g.distance = distance->value();
        const auto built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        const auto paint = ctrl3d::geom::paintSimulation(built, targets, gun, dt, g, 5.0, wanted->value(),
                                                          up->isChecked() ? std::optional<std::array<double, 3>>(std::array<double, 3>{0, 1, 0}) : std::nullopt);
        const auto image = ctrl3d::view::paintPicture(built, paint, targets, robotLinks);
        QApplication::restoreOverrideCursor();
        QImage picture(image.width, image.height, QImage::Format_ARGB32);
        for (int y = 0; y < image.height; ++y) {
            for (int x = 0; x < image.width; ++x) picture.setPixel(x, y, image.color[static_cast<std::size_t>(y * image.width + x)]);
        }
        QDialog view(dialog);
        view.setWindowTitle(tr("Paint Film"));
        auto* l = new QVBoxLayout(&view);
        auto* numbers = new QLabel(tr("Film %1 to %2 µm, mean %3 µm; %4 % of the area has at least %5 µm. Blue: none, green: as wanted, red: twice or more. "
                                      "Faces hidden from the gun are not taken into account.")
                                       .arg(paint.minimum, 0, 'f', 1)
                                       .arg(paint.maximum, 0, 'f', 1)
                                       .arg(paint.mean, 0, 'f', 1)
                                       .arg(paint.covered * 100.0, 0, 'f', 0)
                                       .arg(wanted->value(), 0, 'f', 0),
                                   &view);
        numbers->setWordWrap(true);
        l->addWidget(numbers);
        auto* pic = new QLabel(&view);
        pic->setPixmap(QPixmap::fromImage(picture).scaled(800, 600, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        l->addWidget(pic);
        auto* close = new QDialogButtonBox(QDialogButtonBox::Close, &view);
        connect(close, &QDialogButtonBox::rejected, &view, &QDialog::reject);
        l->addWidget(close);
        view.exec();
    });
    connect(mapButton, &QPushButton::clicked, dialog, [=, this] {
        const auto groups = ctrl3d::io::collisionGroups(m_document);
        if (groups.empty()) return;
        auto map = ctrl3d::io::collisionMapOf(m_document);
        QDialog d(dialog);
        d.setWindowTitle(tr("Collision Map"));
        d.resize(760, 560);
        auto* l = new QVBoxLayout(&d);
        auto* help = new QLabel(tr("Ticked: the pair is checked for collisions. Untick a gripper's fingers and the part they hold, a dress "
                                   "pack and its robot. A robot with itself: its links among each other."),
                                &d);
        help->setWordWrap(true);
        l->addWidget(help);
        const int n = static_cast<int>(groups.size());
        auto* table = new QTableWidget(n, n, &d);
        QStringList names;
        for (const auto& g : groups) names << QString::fromStdString(g.name);
        table->setHorizontalHeaderLabels(names);
        table->setVerticalHeaderLabels(names);
        const auto off = [&](const std::string& a, const std::string& b) {
            for (const auto& [x, y] : map) {
                if ((x == a && y == b) || (x == b && y == a) || (x == "*" && (y == a || y == b)) || (y == "*" && (x == a || x == b))) return true;
            }
            return false;
        };
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                auto* it = new QTableWidgetItem;
                if (j < i || (i == j && !groups[static_cast<std::size_t>(i)].robot)) {
                    it->setFlags(Qt::NoItemFlags);
                } else {
                    it->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
                    it->setCheckState(off(groups[static_cast<std::size_t>(i)].name, groups[static_cast<std::size_t>(j)].name) ? Qt::Unchecked : Qt::Checked);
                }
                table->setItem(i, j, it);
            }
        }
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        l->addWidget(table, 1);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &d);
        connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
        l->addWidget(buttons);
        if (d.exec() != QDialog::Accepted) return;
        // Wildcards stay as they were; the named pairs from the table.
        std::vector<std::pair<std::string, std::string>> next;
        for (const auto& p : map) {
            if (p.first == "*" || p.second == "*") next.push_back(p);
        }
        for (int i = 0; i < n; ++i) {
            for (int j = i; j < n; ++j) {
                auto* it = table->item(i, j);
                if ((it->flags() & Qt::ItemIsUserCheckable) && it->checkState() == Qt::Unchecked)
                    next.push_back({groups[static_cast<std::size_t>(i)].name, groups[static_cast<std::size_t>(j)].name});
            }
        }
        auto properties = m_document.properties();
        if (next.empty()) properties.erase(ctrl3d::io::kCollisionMapProperty);
        else properties[ctrl3d::io::kCollisionMapProperty] = ctrl3d::io::collisionMapText(next);
        execute(std::make_unique<ctrl3d::core::SetRouteCommand>(m_document.components(), m_document.mates(), properties, "Collision map"));
        statusBar()->showMessage(tr("Collision map: %1 pairs left out.").arg(next.size()), 6000);
    });
    // The controller's own program.
    if (state->model) {
        format->setCurrentIndex(std::max(0, format->findData(QString::fromStdString(rb::controllerFormat(state->model->maker)))));
    }
    connect(exportButton, &QPushButton::clicked, dialog, [=, this] {
        if (!state->model) return;
        QSettings settings;
        const QString folder = QFileDialog::getExistingDirectory(dialog, tr("Where the program goes"), settings.value(QStringLiteral("robot/exportFolder"), QDir::homePath()).toString());
        if (folder.isEmpty()) return;
        settings.setValue(QStringLiteral("robot/exportFolder"), folder);
        const QString f = format->currentData().toString();
        rb::ExportOptions options;
        options.arcTolerance = arcs->value();
        options.maxSteps = static_cast<std::size_t>(maxSteps->value());
        const rb::ControllerFiles files = rb::exportProgram(f.toStdString(), *state->model, state->program, ctrl3d::io::programsOf(m_document), options);
        QStringList written;
        for (const auto& [name, text] : files.files) {
            const QString path = QDir(folder).filePath(QString::fromStdString(name));
            QDir().mkpath(QFileInfo(path).absolutePath());
            std::ofstream out(path.toStdString(), std::ios::binary);
            out << text;
            written << QString::fromStdString(name);
        }
        QStringList notes;
        for (const auto& n : files.notes) notes << QString::fromStdString(n).toHtmlEscaped();
        QMessageBox::information(dialog, tr("Robot Program"),
                                 tr("Written: %1").arg(written.join(QStringLiteral(", "))) + QStringLiteral("<ul><li>") + notes.join(QStringLiteral("</li><li>")) +
                                     QStringLiteral("</li></ul>") + tr("Run it slowly on the robot first (T1 or reduced speed)."));
    });
    connect(close, &QPushButton::clicked, dialog, &QDialog::close);
    connect(dialog, &QDialog::finished, this, [this] { previewJoints(m_document.joints()); });
    load();
    dialog->show();
}
