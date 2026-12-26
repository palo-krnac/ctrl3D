#include "MainWindow.h"
#include "MotionTimeline.h"
#include "RenderDialog.h"

#include "SettingsDialog.h"
#include "Units.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <cmath>
#include <functional>
#include <string>

#include <QAction>
#include <map>

#include <QApplication>
#include <QSettings>
#include <QUrl>
#include <QRegularExpression>
#include <QDesktopServices>
#include <QCheckBox>
#include <QCloseEvent>
#include <QColorDialog>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QEventLoop>
#include <QFileDialog>
#include <QDir>
#include <QFileInfo>
#include <QFont>
#include <QFormLayout>
#include <QPainter>
#include <QHBoxLayout>
#include <QFrame>
#include <QToolButton>
#include <QInputDialog>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QScrollArea>
#include <QSplitter>
#include <QTimer>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QHeaderView>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QToolBar>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/core/Gear.h"
#include "ctrl3d/geom/StepImport.h"
#include "ctrl3d/geom/Weldment.h"
#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/Stl.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/RobotFiles.h"
#include "ctrl3d/geom/Gravity.h"
#include "ctrl3d/io/Dxf.h"
#include "ctrl3d/io/FreeCadImport.h"

#include "Icons.h"
#include "DrawingWidget.h"
#include "NestDialog.h"
#include <QStackedWidget>
#include "Theme.h"

using ctrl3d::core::ConstraintType;
using ctrl3d::core::Document;
using ctrl3d::core::DocumentType;
using ctrl3d::core::Feature;
using ctrl3d::core::FeatureId;
using ctrl3d::core::FeatureType;
using ctrl3d::core::Sketch;
using ctrl3d::core::SketchConstraint;
using ctrl3d::core::SketchPlane;

namespace {

// The parameters as a table: each row a band (every other one shaded), a line under it, a line
// between the names and the fields; the names small and wrapped rather than the panel wider.
class PropertyGrid : public QWidget {
public:
    using QWidget::QWidget;

protected:
    bool event(QEvent* e) override {
        if (e->type() == QEvent::LayoutRequest) tidy();
        return QWidget::event(e);
    }
    void paintEvent(QPaintEvent*) override {
        auto* form = qobject_cast<QFormLayout*>(layout());
        if (form == nullptr) return;
        QPainter p(this);
        const QColor band = palette().color(QPalette::AlternateBase);
        QColor line = palette().color(QPalette::Mid);
        line.setAlpha(90);
        int split = 0;
        for (int r = 0; r < form->rowCount(); ++r) {
            if (QLayoutItem* label = form->itemAt(r, QFormLayout::LabelRole)) split = std::max(split, label->geometry().right());
        }
        for (int r = 0; r < form->rowCount(); ++r) {
            QRect rect;
            for (const auto role : {QFormLayout::LabelRole, QFormLayout::FieldRole, QFormLayout::SpanningRole}) {
                QLayoutItem* item = form->itemAt(r, role);
                if (item != nullptr && item->widget() != nullptr && item->widget()->isVisible()) rect = rect.united(item->geometry());
            }
            if (rect.isEmpty()) continue;
            const QRect row(0, rect.top() - 2, width(), rect.height() + 4);
            if (r % 2 == 1) p.fillRect(row, band);
            p.setPen(line);
            p.drawLine(row.bottomLeft(), row.bottomRight());
            if (form->itemAt(r, QFormLayout::LabelRole) != nullptr && split > 0) p.drawLine(split + 4, row.top(), split + 4, row.bottom());
        }
    }

private:
    void tidy() {
        auto* form = qobject_cast<QFormLayout*>(layout());
        if (form == nullptr) return;
        for (int r = 0; r < form->rowCount(); ++r) {
            QLayoutItem* item = form->itemAt(r, QFormLayout::LabelRole);
            auto* label = item != nullptr ? qobject_cast<QLabel*>(item->widget()) : nullptr;
            if (label != nullptr && !label->wordWrap()) {
                label->setWordWrap(true);
                label->setMaximumWidth(std::max(70, width() * 45 / 100));
            }
        }
    }
};

}  // namespace

namespace {

// A field of the Parameters panel: a length in the unit of the settings, or a
// plain number (an angle, a count).
QDoubleSpinBox* makeSpin(double value, QWidget* parent, bool length = true) {
    QDoubleSpinBox* spin = nullptr;
    if (length) {
        spin = new LengthSpin(parent);
    } else {
        spin = new QDoubleSpinBox(parent);
        spin->setDecimals(3);
        spin->setRange(0.001, 1000000.0);
        spin->setKeyboardTracking(false);  // apply on Enter or when leaving the field
    }
    spin->setValue(value);
    return spin;
}

double paramOr(const Feature& feature, const char* key, double fallback) {
    const auto it = feature.params.find(key);
    return it == feature.params.end() ? fallback : it->second;
}

}  // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), m_kernel(ctrl3d::geom::createKernel()), m_settings(Settings::load()) {
    auto* central = new QWidget(this);
    auto* layout = new QVBoxLayout(central);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_viewport = new Viewport(central);
    layout->addWidget(buildRibbon());

    // One tab per open document.
    m_tabs = new QTabBar(central);
    m_tabs->setDocumentMode(true);
    m_tabs->setExpanding(false);
    m_tabs->setTabsClosable(true);
    m_tabs->setDrawBase(false);
    m_tabs->addTab(QString());
    m_open.resize(1);
    connect(m_tabs, &QTabBar::currentChanged, this, [this](int index) {
        if (!m_switching && index >= 0) {
            switchTo(index);
        }
    });
    connect(m_tabs, &QTabBar::tabCloseRequested, this, [this](int index) {
        if (!m_switching) {
            closeDocument(index);
        }
    });
    layout->addWidget(m_tabs);

    auto* splitter = new QSplitter(Qt::Horizontal, central);
    splitter->addWidget(buildLeftPanel());
    // The 3D view, or for a drawing the sheet.
    m_centre = new QStackedWidget(central);
    m_centre->addWidget(m_viewport);
    m_drawingWidget = new DrawingWidget(m_centre);
    m_centre->addWidget(m_drawingWidget);
    connectDrawingWidget();
    auto* middle = new QSplitter(Qt::Vertical, central);
    middle->addWidget(m_centre);
    middle->addWidget(buildTimeline(middle));
    middle->setStretchFactor(0, 1);
    middle->setStretchFactor(1, 0);
    middle->setCollapsible(1, false);
    splitter->addWidget(middle);
    splitter->addWidget(buildTaskPane());
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 0);
    splitter->setSizes({280, 940, 220});
    layout->addWidget(splitter, 1);

    setCentralWidget(central);
    buildMenus();

    m_sketchStateLabel = new QLabel(this);
    m_sketchStateLabel->hide();
    statusBar()->addPermanentWidget(m_sketchStateLabel);
    auto* renderInfo = new QLabel(this);
    statusBar()->addPermanentWidget(renderInfo);
    connect(m_viewport, &Viewport::renderInfoChanged, renderInfo, &QLabel::setText);
    statusBar()->addPermanentWidget(
        new QLabel(tr("Kernel: %1").arg(QString::fromStdString(m_kernel->name()))));
    m_unitLabel = new QLabel(Units::suffix(), this);
    statusBar()->addPermanentWidget(m_unitLabel);
    statusBar()->showMessage(tr("Select a plane or a face and click Sketch."));

    connect(m_viewport, &Viewport::fragmentDrawn, this, &MainWindow::appendToSketch);
    connect(m_viewport, &Viewport::dimensionPlaced, this, &MainWindow::placeDimension);
    connect(m_viewport, &Viewport::dimensionEditRequested, this, &MainWindow::editDimension);
    connect(m_viewport, &Viewport::entitySelected, this, &MainWindow::updateProperties);
    connect(m_viewport, &Viewport::pressed, this, &MainWindow::hideContextBar);
    connect(m_viewport, &Viewport::clicked, this, &MainWindow::showContextBar);
    connect(m_viewport, &Viewport::sketchEdited, this, [this](const Sketch& sketch) {
        if (m_activeSketch != 0) {
            execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, sketch));
        }
    });
    connect(m_viewport, &Viewport::deleteEntityRequested, this, &MainWindow::deleteSelected);
    connect(m_viewport, &Viewport::sketchToolChanged, this, &MainWindow::updateActions);
    connect(m_viewport, &Viewport::statusMessage, this,
            [this](const QString& text) { statusBar()->showMessage(text); });
    connect(m_viewport, &Viewport::sketchPicked, this, [this](int index, bool add) {
        if (index >= 0 && index < static_cast<int>(m_shownSketches.size())) {
            selectFeature(m_shownSketches[static_cast<std::size_t>(index)], add);
            statusBar()->showMessage(tr("Sketch selected. Extrude or Cut will use it."));
        }
    });
    connect(m_viewport, &Viewport::confirmRequested, this, &MainWindow::confirmAll);
    connect(m_viewport, &Viewport::measuringChanged, this, [this] {
        updateActions();
        hideContextBar();
    });
    connect(m_viewport, &Viewport::measured, this,
            [this](const QString& text) { statusBar()->showMessage(text); });
    connect(m_viewport, &Viewport::emptyClicked, this, [this] {
        // A click on nothing lets go of what was chosen in the tree as well.
        if (m_activeSketch == 0 && !m_pendingMate.active && !m_pendingJoint.active) {
            clearTreeSelection();
            statusBar()->clearMessage();
        }
    });
    connect(m_viewport, &Viewport::entitySelected, this, &MainWindow::updateConfirm);
    // In an assembly a click means a component, unless a mate or a joint asks for something to hold on to.
    m_viewport->setEdgePicking([this] { return !isAssembly() || m_pendingMate.active || m_toolPick || (m_pendingJoint.active && !m_pendingJoint.axis); });
    connect(m_viewport, &Viewport::modelDragged, this, &MainWindow::dragComponent);
    connect(m_viewport, &Viewport::modelDragFinished, this, &MainWindow::finishComponentDrag);
    connect(m_viewport, &Viewport::selectionChanged, this, [this] {
        updateConfirm();
        if (!isAssembly() && (m_sheetPick == 1 || m_sheetPick == 2) && !m_viewport->selectedEdges().empty()) {
            // The edge the waiting edge flange or hem was to be told: on with it.
            const bool hem = m_sheetPick == 2;
            endSheetGuide();
            QTimer::singleShot(0, this, [this, hem] { addEdgeFlange(hem); });
            return;
        }
        if (!isAssembly() && m_sheetPick == 5 && m_viewport->selectedFacePlane()) {
            // The face a form goes on: the form's own dialog offers a ready tool or an own outline.
            endSheetGuide();
            QTimer::singleShot(0, this, [this] { addForm(); });
            return;
        }
        if (!isAssembly() && m_sheetPick >= 3 && m_sheetPick <= 4 && m_viewport->selectedFacePlane()) {
            // The face the bend line or the form goes on: a sketch on it, ready to be drawn in.
            const int after = m_sheetPick == 5 ? 3 : m_sheetPick == 4 ? 2 : 1;
            endSheetGuide();
            QTimer::singleShot(0, this, [this, after] {
                toggleSketch();
                if (m_activeSketch != 0) {
                    m_bendAfterSketch = after;
                    showSheetHint(after == 3 ? tr("Draw the closed outline of the form, then confirm with the green tick.")
                                             : tr("Draw one straight line across the sheet where it is to bend, then "
                                                  "confirm with the green tick."));
                }
            });
            return;
        }
        if (isAssembly() && m_pendingMate.active) {
            pickForMate();
            return;
        }
        if (isAssembly() && m_pendingJoint.active) {
            pickForJoint();
            return;
        }
        if (isAssembly() && m_toolPick) {
            const auto pick = m_toolPick;  // it may end the picking itself
            if (m_viewport->hasSelectedFace() || !m_viewport->selectedEdges().empty()) pick();
            return;
        }
        if (isAssembly()) {
            // A click on the model picks the component the face belongs to.
            const int face = m_viewport->selectedFace();
            if (face >= 0 && face < static_cast<int>(m_faceComponent.size())) {
                selectComponent(m_faceComponent[static_cast<std::size_t>(face)]);
            }
            return;
        }
        const int edges = static_cast<int>(m_viewport->selectedEdges().size());
        if (edges > 0) {
            statusBar()->showMessage(
                tr("Selected edges: %1. Shift adds more. Fillet or Chamfer will change them.")
                    .arg(edges));
        } else if (m_viewport->hasSelectedFace()) {
            statusBar()->showMessage(tr("Face selected. Sketch starts drawing on it."));
        }
    });
    connect(m_tree, &QTreeWidget::itemDoubleClicked, this,
            [this](QTreeWidgetItem* item, int) {
                if (isDrawing()) {
                    if (item->data(0, Qt::UserRole).isValid()) {
                        openViewModel(item->data(0, Qt::UserRole).toInt());
                    }
                } else if (isAssembly() && !selectedPoses().empty()) {
                    goToPose(selectedPoses().front());
                } else if (isAssembly()) {
                    openComponent();
                } else {
                    editFeature(item);
                }
            });
    connect(m_tree, &QTreeWidget::itemSelectionChanged, this, [this] {
        if (!m_refreshing && isDrawing()) {
            drawingTreeSelectionChanged();
        } else if (!m_refreshing) {
            updateSketchView();
            updateProperties();
            updateConfirm();
            if (m_timeline != nullptr) {
                const auto chosen = selectedPoses();
                m_timeline->setSelected(chosen.size() == 1 ? chosen.front() : 0);
            }
        }
    });
    m_tree->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(m_tree, &QTreeWidget::customContextMenuRequested, this, &MainWindow::showTreeMenu);

    applySettings();
    refreshAll(true);
    updateTitle();
}

// ---------------------------------------------------------------------------
// Building the interface

// Every command of the window is made here. 'id' names it in the settings
// (keyboard shortcuts), whatever language the window speaks.
QAction* MainWindow::makeAction(const QString& id, const QString& icon, const QString& text,
                                const QString& tip) {
    auto* action = icon.isEmpty() ? new QAction(text, this) : new QAction(Icons::get(icon), text, this);
    action->setToolTip(tip.isEmpty() ? text : tip);
    action->setObjectName(id);
    if (!icon.isEmpty()) {
        m_iconActions.push_back({action, icon});
    }
    m_commands.push_back(action);
    return action;
}

QAction* MainWindow::makeStub(const QString& id, const QString& icon, const QString& text,
                              const QString& milestone) {
    QAction* action = makeAction(id, icon, text);
    connect(action, &QAction::triggered, this, [this, text, milestone] {
        statusBar()->showMessage(tr("%1: coming soon (%2)").arg(text, milestone), 4000);
    });
    return action;
}

QToolBar* MainWindow::addRibbonTab(const QString& title) {
    auto* bar = new QToolBar(m_ribbon);
    bar->setObjectName(QStringLiteral("ribbonBar"));
    bar->setMovable(false);
    m_ribbon->addTab(bar, title);
    m_ribbonBars.push_back(bar);
    styleRibbonBar(bar);
    return bar;
}

// The ribbon as the settings have it: small icons alone (their names in the tooltips), names
// beside them, or larger icons with their names under them.
void MainWindow::styleRibbonBar(QToolBar* bar) {
    const int labels = std::clamp(m_settings.ribbonLabels, 0, 2);
    bar->setIconSize(labels == 2 ? QSize(26, 26) : QSize(22, 22));
    bar->setToolButtonStyle(labels == 0 ? Qt::ToolButtonIconOnly : labels == 1 ? Qt::ToolButtonTextBesideIcon : Qt::ToolButtonTextUnderIcon);
    // Buttons with a menu of their own are widgets on the bar: they do not follow it by themselves.
    for (QToolButton* button : bar->findChildren<QToolButton*>()) {
        if (button->menu() == nullptr) continue;
        button->setIconSize(bar->iconSize());
        button->setToolButtonStyle(bar->toolButtonStyle());
    }
}

void MainWindow::styleRibbon() {
    if (m_ribbon == nullptr) return;
    for (QToolBar* bar : m_ribbonBars) styleRibbonBar(bar);
    const int labels = std::clamp(m_settings.ribbonLabels, 0, 2);
    m_ribbon->setFixedHeight(labels == 2 ? 108 : 82);
}

QWidget* MainWindow::buildRibbon() {
    m_ribbon = new QTabWidget(this);
    m_ribbon->setDocumentMode(true);
    m_ribbon->setFixedHeight(std::clamp(m_settings.ribbonLabels, 0, 2) == 2 ? 108 : 82);

    // Sketch tools, shared by the Features and Sketch tabs.
    m_sketchAction = makeAction("sketch", "pencil", tr("Sketch"),
                                tr("Start a sketch on the selected plane or face, or finish it"));
    m_sketchAction->setCheckable(true);
    connect(m_sketchAction, &QAction::triggered, this, &MainWindow::toggleSketch);

    m_selectAction = makeAction("select", "pointer", tr("Select"), tr("Select a line, circle or "
                                                                    "dimension (Esc)"));
    m_lineAction = makeAction("line", "line", tr("Line"), tr("Line: click points, the right "
                                                               "button ends it"));
    m_rectangleAction = makeAction("rectangle", "rectangle", tr("Rectangle"), tr("Rectangle: two opposite "
                                                                               "corners"));
    m_circleAction = makeAction("circle", "circle", tr("Circle"), tr("Circle: centre and a point "
                                                                         "on it"));
    m_arcAction = makeAction("arc", "arc", tr("Arc"),
                             tr("Arc: centre, start and end; move the mouse to set the direction"));
    m_trimAction = makeAction("trim", "scissors", tr("Trim"),
                              tr("Trim: click the part of a line, arc or circle that should go"));
    m_slotAction = makeAction("slot", "slot", tr("Slot"),
                              tr("Slot: click the two centres, then set the width"));
    m_dimensionAction = makeAction("smart-dimension", "dimensions", tr("Smart Dimension"),
        tr("Dimension: click a line, a circle or an arc, or two things (points, lines, circles) "
           "for a distance or an angle, then place the text and enter the value. Outside a "
           "sketch it measures the model: edges, corners and faces"));
    // One key each while sketching; they can be changed in the settings.
    m_lineAction->setShortcut(QKeySequence(Qt::Key_L));
    m_rectangleAction->setShortcut(QKeySequence(Qt::Key_R));
    m_circleAction->setShortcut(QKeySequence(Qt::Key_C));
    m_arcAction->setShortcut(QKeySequence(Qt::Key_A));
    m_trimAction->setShortcut(QKeySequence(Qt::Key_T));
    m_dimensionAction->setShortcut(QKeySequence(Qt::Key_D));
    const struct {
        QAction* action;
        Viewport::SketchTool tool;
    } tools[] = {{m_selectAction, Viewport::SketchTool::None},
                 {m_lineAction, Viewport::SketchTool::Line},
                 {m_rectangleAction, Viewport::SketchTool::Rectangle},
                 {m_circleAction, Viewport::SketchTool::Circle},
                 {m_arcAction, Viewport::SketchTool::Arc},
                 {m_trimAction, Viewport::SketchTool::Trim},
                 {m_slotAction, Viewport::SketchTool::Slot},
                 {m_dimensionAction, Viewport::SketchTool::Dimension}};
    for (const auto& item : tools) {
        item.action->setCheckable(true);
        const Viewport::SketchTool tool = item.tool;
        connect(item.action, &QAction::triggered, this, [this, tool] { chooseTool(tool); });
    }

    // Icons marked "placeholder" are the nearest Tabler icons. The CAD-specific
    // ones (extrude, fillet, shell, ...) will be drawn in the same style.
    QToolBar* features = addRibbonTab(tr("Features"));
    features->addAction(m_sketchAction);
    features->addSeparator();
    QAction* extrude = makeAction("extrude", "extrude", tr("Extrude"),             
                                  tr("Add material by extruding the selected sketch"));
    connect(extrude, &QAction::triggered, this, [this] { sweep(false); });
    features->addAction(extrude);
    QAction* cut = makeAction("cut", "cut", tr("Cut"),                          
                              tr("Remove material by the selected sketch, for example a hole"));
    connect(cut, &QAction::triggered, this, [this] { sweep(true); });
    features->addAction(cut);
    QAction* revolveAction = makeAction("revolve", "rotate-360", tr("Revolve"),
                                        tr("Turn the sketch profile about an axis: adds or "
                                           "removes material"));
    connect(revolveAction, &QAction::triggered, this, &MainWindow::revolve);
    features->addAction(revolveAction);
    features->addSeparator();
    QAction* fillet = makeAction("fillet", "fillet", tr("Fillet"),             
                                 tr("Round the selected edges"));
    connect(fillet, &QAction::triggered, this, [this] { blend(false); });
    features->addAction(fillet);
    QAction* chamfer = makeAction("chamfer", "chamfer", tr("Chamfer"),            
                                  tr("Bevel the selected edges"));
    connect(chamfer, &QAction::triggered, this, [this] { blend(true); });
    features->addAction(chamfer);
    QAction* sweepAction = makeAction("sweep", "sweep", tr("Sweep"),
                                      tr("Run a profile along a path: select the profile sketch and "
                                         "the path sketch in the tree (the second with Shift)"));
    connect(sweepAction, &QAction::triggered, this, [this] { addSweepOrLoft(false); });
    features->addAction(sweepAction);
    QAction* loftAction = makeAction("loft", "loft", tr("Loft"),
                                     tr("Join the profiles of two or more sketches on different planes "
                                        "into one solid: select them in the tree with Shift"));
    connect(loftAction, &QAction::triggered, this, [this] { addSweepOrLoft(true); });
    features->addAction(loftAction);
    QAction* holeAction = makeAction("hole", "hole", tr("Hole"),
                                     tr("Drill a hole, counterbore or countersink at every circle of the "
                                        "selected sketch"));
    connect(holeAction, &QAction::triggered, this, &MainWindow::addHole);
    features->addAction(holeAction);
    QAction* threadAction = makeAction("thread", "thread", tr("Thread"),
                                       tr("Cut a real thread on a pin or in a bore: a circle of the selected "
                                          "sketch marks its axis and where it starts"));
    connect(threadAction, &QAction::triggered, this, &MainWindow::addThread);
    features->addAction(threadAction);
    QAction* gearAction = makeAction("gear", "gear", tr("Gear"),
                                     tr("Design a spur, helical or internal gear, a rack, a gear pair or a planetary set: "
                                        "the involute cut by a hob, rated to ISO 6336, made as parts and an assembly"));
    connect(gearAction, &QAction::triggered, this, [this] { gearDesigner(QStringLiteral("external")); });
    features->addAction(gearAction);
    QAction* draftAction = makeAction("draft", "draft", tr("Draft"),
                                      tr("Tilt the side faces for moulding: select the flat face they "
                                         "stand on and enter the angle"));
    connect(draftAction, &QAction::triggered, this, &MainWindow::addDraft);
    features->addAction(draftAction);
    QAction* ribAction = makeAction("rib", "rib", tr("Rib"),
                                    tr("A thin wall from the open line of a sketch to the body: draw "
                                       "the free edge of the rib, then enter its thickness"));
    connect(ribAction, &QAction::triggered, this, &MainWindow::addRib);
    features->addAction(ribAction);
    QAction* shellAction = makeAction("shell", "shell", tr("Shell"),                   
                                      tr("Hollow the body: the selected face is opened and walls "
                                         "of the given thickness remain"));
    connect(shellAction, &QAction::triggered, this, &MainWindow::addShell);
    features->addAction(shellAction);
    features->addSeparator();
    QAction* linearPattern = makeAction("linear-pattern", "layout-grid", tr("Linear Pattern"),
                                        tr("Repeat the selected features in a row or a grid"));
    connect(linearPattern, &QAction::triggered, this,
            [this] { repeatFeatures(FeatureType::LinearPattern); });
    features->addAction(linearPattern);
    QAction* circularPattern = makeAction("circular-pattern", "circular-pattern", tr("Circular Pattern"),
                                          tr("Repeat the selected features about an axis"));
    connect(circularPattern, &QAction::triggered, this,
            [this] { repeatFeatures(FeatureType::CircularPattern); });
    features->addAction(circularPattern);
    QAction* mirrorAction = makeAction("mirror", "flip-vertical", tr("Mirror"),
                                       tr("Mirror the selected features or the whole body across "
                                          "a plane"));
    connect(mirrorAction, &QAction::triggered, this, [this] { repeatFeatures(FeatureType::Mirror); });
    features->addAction(mirrorAction);
    QAction* referencePlane = makeAction("reference-plane", "stack-2", tr("Reference Plane"),
        tr("A plane parallel to the selected face or plane, at a given distance"));
    connect(referencePlane, &QAction::triggered, this, &MainWindow::addReferencePlane);
    features->addAction(referencePlane);
    features->addSeparator();
    QAction* material = makeAction("material", "material", tr("Material"), tr("Material and colour of the "
                                                                              "part"));
    connect(material, &QAction::triggered, this, &MainWindow::showMaterial);
    features->addAction(material);

    QToolBar* sketch = addRibbonTab(tr("Sketch"));
    sketch->addAction(m_sketchAction);
    sketch->addSeparator();
    sketch->addAction(m_selectAction);
    sketch->addAction(m_dimensionAction);
    sketch->addSeparator();
    sketch->addAction(m_lineAction);
    sketch->addAction(m_rectangleAction);
    sketch->addAction(m_circleAction);
    sketch->addAction(m_arcAction);
    sketch->addAction(m_slotAction);
    sketch->addAction(m_trimAction);
    QAction* sketchFillet = makeAction("corner-fillet", "sketch-fillet", tr("Corner Fillet"),
        tr("Round a sketch corner: select two lines that meet (the second with Shift)"));
    connect(sketchFillet, &QAction::triggered, this, &MainWindow::filletSketchCorner);
    sketch->addAction(sketchFillet);
    QAction* offsetAction = makeAction("offset", "offset", tr("Offset"),
        tr("Offset: a copy of the closed outline the selected line, arc or circle belongs to, "
           "a given distance outside or inside it"));
    connect(offsetAction, &QAction::triggered, this, &MainWindow::offsetSketch);
    sketch->addAction(offsetAction);
    QAction* mirrorSketchAction = makeAction("mirror-sketch", "flip-vertical", tr("Mirror Sketch"),
        tr("Mirror everything in the sketch about the selected line"));
    connect(mirrorSketchAction, &QAction::triggered, this, &MainWindow::mirrorSketch);
    sketch->addAction(mirrorSketchAction);
    QAction* constructionAction = makeAction("construction-line", "construction", tr("Construction Line"),
        tr("Turn the selected lines into construction lines, which are not part of a profile, "
           "or back"));
    connect(constructionAction, &QAction::triggered, this, &MainWindow::toggleConstruction);
    sketch->addAction(constructionAction);
    sketch->addSeparator();
    // Relations between the entities selected with the Select tool.
    const struct {
        const char* icon;
        QString text;
        QString tip;
        ConstraintType type;
    } relations[] = {
        {"relation-horizontal", tr("Horizontal"), tr("The selected line becomes horizontal"),
         ConstraintType::Horizontal},
        {"relation-vertical", tr("Vertical"), tr("The selected line becomes vertical"),
         ConstraintType::Vertical},
        {"relation-parallel", tr("Parallel"),
         tr("The two selected lines become parallel (select the second with Shift)"), ConstraintType::Parallel},
        {"relation-perpendicular", tr("Perpendicular"),
         tr("The two selected lines become perpendicular (select the second with Shift)"),
         ConstraintType::Perpendicular},
        {"relation-equal", tr("Equal"),
         tr("Two lines get the same length or two circles the same size"), ConstraintType::Equal},
        {"relation-concentric", tr("Concentric"), tr("The two selected circles share their centre"),
         ConstraintType::Concentric},
        {"relation-tangent", tr("Tangent"), tr("The selected line touches the selected circle"),
         ConstraintType::Tangent},
        {"relation-on-line", tr("On Line"),
         tr("The nearer end of the first selected line will lie on the second line or its "
            "extension"),
         ConstraintType::PointOnLine},
    };
    for (const auto& relation : relations) {
        QAction* action = makeAction(QString::fromLatin1(relation.icon), relation.icon, relation.text,
                                     relation.tip);
        const ConstraintType type = relation.type;
        connect(action, &QAction::triggered, this, [this, type] { addRelation(type); });
        sketch->addAction(action);
    }

    m_featuresTab = 0;
    m_sketchTab = 1;
    QToolBar* assembly = addRibbonTab(tr("Assembly"));
    m_assemblyTab = m_ribbon->count() - 1;
    const auto assemblyAction = [&](const char* id, const char* icon, const QString& text,
                                    const QString& tip, auto handler) {
        QAction* action = makeAction(QStringLiteral("assembly-") + QLatin1String(id), icon, text, tip);
        connect(action, &QAction::triggered, this, handler);
        assembly->addAction(action);
    };
    assemblyAction("insert-component", "file-plus", tr("Insert Component"),
                   tr("Insert a part, an assembly or a STEP file into the assembly"),
                   [this] { insertComponents(); });
    assembly->addSeparator();
    assemblyAction("move", "move", tr("Move"), tr("Move the selected component by "
                                                                "a given distance"),
                   [this] { moveComponent(); });
    assemblyAction("rotate", "rotate-360", tr("Rotate"), tr("Turn the selected component about "
                                                            "its axis"),
                   [this] { rotateComponent(); });
    assembly->addSeparator();
    assemblyAction("coincident", "mate-coincident", tr("Coincident"),
                   tr("Mate: two flat faces onto each other. Click a face of one component, then "
                      "of the other."),
                   [this] { startMate(ctrl3d::core::Mate::Type::Coincident); });
    assemblyAction("distance", "mate-distance", tr("Distance"),
                   tr("Mate: two flat faces parallel at a given distance"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Distance); });
    assemblyAction("concentric", "relation-concentric", tr("Concentric"),
                   tr("Mate: two round faces (pin and hole) on a common axis"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Concentric); });
    assemblyAction("tangent", "relation-tangent", tr("Tangent"),
                   tr("Mate: a round face touches a flat face or another round face"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Tangent); });
    assemblyAction("parallel", "relation-parallel", tr("Parallel"),
                   tr("Mate: two faces or axes parallel; the component only turns"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Parallel); });
    assemblyAction("perpendicular", "relation-perpendicular", tr("Perpendicular"),
                   tr("Mate: two faces or axes perpendicular; the component only turns"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Perpendicular); });
    assemblyAction("angle", "angle", tr("Angle"),
                   tr("Mate: a given angle between the normals of two faces or between two axes"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Angle); });
    QToolBar* assemblyBar = assembly;
    // The plant: piping, air ducts, electrical, hydraulics - each its own tab, for assemblies.
    const auto plantTab = [&](const QString& title) {
        assembly = addRibbonTab(title);
        m_assemblyOnlyTabs.push_back(m_ribbon->count() - 1);
    };
    plantTab(tr("Piping"));
    assemblyAction("pipe-route", "route", tr("Pipe Route"),
                   tr("Lay pipes along a route of points: pipes cut to length, elbows at the bends, tees for "
                      "branches, flanges or caps at the ends; with its parts list and cut list"),
                   [this] { pipeRoute(); });
    assemblyAction("route-lines", "routes", tr("Route Lines"),
                   tr("Find and lay several lines at once from nozzle to nozzle: the biggest first, side by side over "
                      "the pipe racks, around everything else and never through each other"),
                   [this] { routeLines(); });
    assemblyAction("pipe-rack", "rack", tr("Pipe Rack"),
                   tr("A pipe rack of steel frames (HEA, HEB, IPE) with one to three levels, longitudinal beams, bracing "
                      "and base plates; along a line or under the routes"),
                   [this] { pipeRack(); });
    assemblyAction("pipe-flow", "droplet", tr("Pipe Flow"),
                   tr("Velocity and pressure drop of water, air or steam in a pipe or along a pipe route; the size a "
                      "flow needs"),
                   [this] { pipeFlow(); });
    assembly->addSeparator();
    assemblyAction("pipe-pid", "pid", tr("P&&ID"),
                   tr("The piping and instrumentation diagram of the assembly's pipe routes: valves, instruments, "
                      "reducers, vents and drains in their order along each line, with a legend and the line list"),
                   [this] { pipePid(); });
    assemblyAction("layout-drawing", "layout", tr("Layout Drawing"),
                   tr("The plant's layout as a drawing: a plan and an elevation of its equipment, racks, panels and routes on a "
                      "numbered grid, the routes labelled with their size and level, at a usual scale"),
                   [this] { layoutDrawing(); });
    plantTab(tr("HVAC"));
    assemblyAction("duct-route", "duct", tr("Duct Route"),
                   tr("Lay air ducts along a route of points: round (spiral) or rectangular ducts cut to length, bends, "
                      "tees and transitions, with their parts list"),
                   [this] { pipeRoute(QStringLiteral("duct")); });
    assemblyAction("duct-flow", "wind", tr("Air Flow"),
                   tr("Velocity and pressure drop of air in a duct or along a duct route; the size a flow needs"),
                   [this] { pipeFlow(); });
    assembly->addSeparator();
    assemblyAction("duct-layout", "layout", tr("Layout Drawing"),
                   tr("The plant's layout as a drawing: a plan and an elevation of its equipment, racks, panels and routes on a "
                      "numbered grid, the routes labelled with their size and level, at a usual scale"),
                   [this] { layoutDrawing(); });
    plantTab(tr("Electrical"));
    assemblyAction("tray-route", "cable-tray", tr("Cable Tray Route"),
                   tr("Lay cable trays along a route of points: straight trays cut to length, bends, tees and covers"),
                   [this] { pipeRoute(QStringLiteral("tray")); });
    assemblyAction("cables", "cables", tr("Cables"),
                   tr("The cable schedule: each cable from a component to a component led over the cable trays by the "
                      "shortest way, its length, and how full each tray gets"),
                   [this] { cableSchedule(); });
    assembly->addSeparator();
    assemblyAction("panel-layout", "panel", tr("Panel Layout"),
                   tr("An electrical panel: an enclosure with its mounting plate, DIN rails with wiring ducts between "
                      "them, the breakers, contactors, PLC and terminals along the rails; its parts list and its devices for plan32"),
                   [this] { panelLayout(); });
    plantTab(tr("Hydraulics"));
    assemblyAction("hydraulic-route", "hydraulic-tube", tr("Hydraulic Tube Route"),
                   tr("Lay hydraulic tubes (EN 10305-4) along a route of points: 24° cone fittings or tubes bent at the "
                      "corners with their bending table"),
                   [this] { pipeRoute(QStringLiteral("hyd-l")); });
    assemblyAction("hydraulic-flow", "droplet", tr("Oil Flow"),
                   tr("Velocity and pressure drop of hydraulic oil in a tube or along a route; the size a flow needs"),
                   [this] { pipeFlow(); });
    assembly->addSeparator();
    assemblyAction("hydraulic-schematic", "hydraulics", tr("Hydraulic Schematic"),
                   tr("The hydraulic circuit diagram (ISO 1219) of each power unit in the assembly: tank, motor and pump, relief "
                      "valve, filters, the directional valves with their solenoids, and the consumers the tube routes lead to"),
                   [this] { hydraulicSchematic(); });
    assembly = addRibbonTab(tr("Motion"));
    m_motionTab = m_ribbon->count() - 1;
    assemblyAction("motion", "motion", tr("Drive Train"),
                   tr("A drive train: motor, couplings, gearboxes, screw, rack, belt, winder and loads; its speeds, torques, forces "
                      "and losses, each element checked against its rating; its kinematic schematic"),
                   [this] { motionModel(); });
    assemblyAction("robot", "robot-arm", tr("Robot"),
                   tr("Moves a robot placed from the Library (Robots): axis by axis, or its tool to a pose (X, Y, Z, A, B, C in its "
                      "base) by inverse kinematics, jogged step by step; its tool on the flange; a pose kept for a motion study"),
                   [this] { robotJog(); });
    assemblyAction("robot-program", "robot-program", tr("Robot Program"),
                   tr("A robot's program: points taught where it stands, PTP, LIN and CIRC moves with speeds and approximation, "
                      "waits, outputs, gripping and carrying a part; run in the view with what goes wrong, its reach, written for "
                      "KUKA (KRL), ABB (RAPID) or FANUC (TP)"),
                   [this] { robotProgram(); });
    assemblyAction("urdf-import", "urdf-import", tr("Import URDF"),
                   tr("A robot or mechanism from ROS: a URDF or xacro file (its arguments asked for), its STL or COLLADA meshes "
                      "from the ROS packages around it; a component per body, a joint per moving joint keeping its ROS name"),
                   [this] { importUrdf(); });
    assemblyAction("ros-export", "ros-export", tr("Export to ROS"),
                   tr("The assembly as a ROS 2 description package: URDF with a link per component and a joint per joint, "
                      "meshes, package.xml, CMakeLists.txt, launch files for RViz and for the live link"),
                   [this] { exportRos(); });
    assemblyAction("ros-link", "ros-link", tr("ROS Link"),
                   tr("The live link with ROS through rosbridge: the assembly following a robot's /joint_states, publishing its "
                      "own joints, sending a motion study to a joint trajectory controller"),
                   [this] { rosLink(); });
    assemblyAction("robot-link", "robot-link", tr("Controller Link"),
                   tr("The live link with a real robot's controller - KUKA RSI, ABB EGM, FANUC Stream Motion, Universal Robots: "
                      "the assembly following the robot, a robot program run on it at reduced speed"),
                   [this] { robotLink(); });
    assemblyAction("signal-bus", "signal-bus", tr("Signal Bus"),
                   tr("Every signal between the machine and its PLC: from the sensors, drives and robots, with addresses for "
                      "SIMATIC, CODESYS, Modbus TCP, OPC UA and ctrl32; to and from TIA Portal, PLCopen XML, ctrl32 and plan32"),
                   [this] { signalBus(); });
    assemblyAction("virtual-drive", "virtual-drive", tr("Virtual Drive"),
                   tr("A servo drive as the PLC sees it - CiA 402 or PROFIdrive: its state machine, control and status words, "
                      "profile position, velocity, homing, cyclic modes - moving a joint of the assembly"),
                   [this] { virtualDrive(); });
    assemblyAction("commissioning", "commissioning", tr("Virtual Commissioning"),
                   tr("The machine for its real PLC program over Modbus TCP: the PLC reads the sensors from the geometry and the "
                      "drives' status, writes their control words and set-points at the signal bus's addresses, and the axes move"),
                   [this] { virtualCommissioning(); });
    assemblyAction("gcode", "gcode", tr("G-code"),
                   tr("A CNC program (LinuxCNC / ISO, Fanuc, Marlin) run on the machine's axes: read and planned as a controller "
                      "would (speed, acceleration and jerk per axis, corners, look-ahead), played and stepped line by line with the "
                      "toolpath, the axes' loads and travel beyond the axes"),
                   [this] { gcodeRun(); });
    assemblyAction("motion-study", "motion-study", tr("Motion Study"),
                   tr("The assembly moving over time: its joints driven by a drive train's move (a load's travel, a shaft's "
                      "turning) or through its poses; play, step and scrub it, check collisions frame by frame, film it as a video "
                      "(MP4, AVI or pictures) with the values in the picture"),
                   [this] { motionStudy(); });
    assemblyAction("motion-profile", "motion-profile", tr("Motion Profile"),
                   tr("A drive train over a move: trapezoid or S-curve, dwell, there and back, or a run at speed; the motor's "
                      "speed, torque and power over time against its ratings, the inertias reflected to it, each gearbox, coupling "
                      "and screw checked, the braking energy, a winder's diameter and tension"),
                   [this] { driveSizing(); });
    assemblyAction("linear-axis", "linear-axis", tr("Linear Axis"),
                   tr("A linear axis at once: profile rails with their carriages, a table, a ball screw in its fixed and "
                      "floating supports, its nut on a bracket; the guide's and the screw's life, speed and buckling checked"),
                   [this] { linearAxis(); });
    assemblyAction("sensors", "sensor", tr("Sensors"),
                   tr("The sensors in the assembly - proximity sensors, position switches, photoelectric and cylinder sensors, "
                      "encoders: what each senses now from the geometry and whether it is on; each axis's limit switches and "
                      "home sensor checked (where they switch, whether the axis stops before its ends); their PLC signals"),
                   [this] { sensorsDialog(); });
    assembly->addSeparator();
    assemblyAction("joint-revolute", "joint-revolute", tr("Revolute Joint"),
                   tr("Motion: a component turns about an axis of another. Click a round face "
                      "(its axis) or a flat face (the line through its centre) of the component "
                      "that stays, then the component that turns."),
                   [this] { startJoint(ctrl3d::core::Joint::Type::Revolute); });
    assemblyAction("joint-prismatic", "joint-prismatic", tr("Prismatic Joint"),
                   tr("Motion: a component slides along a direction of another. Click a flat "
                      "face (it slides along its normal) or a round face (along its axis) of the "
                      "component that stays, then the component that slides."),
                   [this] { startJoint(ctrl3d::core::Joint::Type::Prismatic); });
    assembly->addSeparator();
    assemblyAction("save-pose", "keyframe", tr("Save Pose"),
                   tr("Keep where the joints stand now as a pose. Poses in a row are a motion: "
                      "set the joints, save a pose, move them, save the next."),
                   [this] { savePose(); });
    assemblyAction("play-motion", "keyframes-play", tr("Play Motion"),
                   tr("Play the motion through the saved poses, from the first to the last. "
                      "Press again to stop."),
                   [this] { playMotion(); });
    m_timelineAction = makeAction(QStringLiteral("assembly-timeline"), "timeline", tr("Timeline"),
                                  tr("The motion through the poses under the view: poses dragged in time, the joints' values over "
                                     "time changed by the mouse, how long it stands in a pose, whether it stops there or runs through"));
    m_timelineAction->setCheckable(true);
    connect(m_timelineAction, &QAction::toggled, this, [this](bool on) { showTimeline(on); });
    assembly->addAction(m_timelineAction);
    assembly->addSeparator();
    assemblyAction("move-tool", "move-tool", tr("Move Tool"),
                   tr("Bring the end of an arm to a place and a direction: typed, in steps, or square onto a clicked face. The joints "
                      "are found by themselves"),
                   [this] { moveTool(); });
    {
        QAction* keep = makeAction(QStringLiteral("assembly-keep-direction"), "keep-direction", tr("Keep Direction"),
                                   tr("An arm dragged by its end with the mouse keeps the direction of the part that is dragged"));
        keep->setCheckable(true);
        m_keepDirection = QSettings().value(QStringLiteral("motion/keepDirection"), false).toBool();
        keep->setChecked(m_keepDirection);
        connect(keep, &QAction::toggled, this, [this](bool on) {
            m_keepDirection = on;
            QSettings().setValue(QStringLiteral("motion/keepDirection"), on);
        });
        assembly->addAction(keep);
    }
    assembly->addSeparator();
    {
        QAction* collisions = makeAction(QStringLiteral("assembly-collisions"), "collision", tr("Collisions"),
                                         tr("While joints move, show red the components that run into each "
                                            "other. Turn it off if a large assembly moves slowly."));
        collisions->setCheckable(true);
        m_collisionCheck = QSettings().value(QStringLiteral("motion/collisions"), true).toBool();
        collisions->setChecked(m_collisionCheck);
        connect(collisions, &QAction::toggled, this, [this](bool on) {
            m_collisionCheck = on;
            QSettings().setValue(QStringLiteral("motion/collisions"), on);
            if (isAssembly()) {
                const std::vector<ctrl3d::core::Component>& shown =
                    m_jointShown.empty() ? m_document.components() : m_jointShown;
                checkCollisions(shown, shown);
            }
        });
        assembly->addAction(collisions);
        QAction* stop = makeAction(QStringLiteral("assembly-collision-stop"), "collision-stop", tr("Stop at Collision"),
                                   tr("A joint moved by hand (slider, mouse) goes only as far as nothing is hit. "
                                      "Needs Collisions on; played motion is not stopped."));
        stop->setCheckable(true);
        m_collisionStop = QSettings().value(QStringLiteral("motion/stopAtCollision"), false).toBool();
        stop->setChecked(m_collisionStop);
        connect(stop, &QAction::toggled, this, [this](bool on) {
            m_collisionStop = on;
            QSettings().setValue(QStringLiteral("motion/stopAtCollision"), on);
        });
        assembly->addAction(stop);
    }
    assembly = assemblyBar;
    assembly->addSeparator();
    assemblyAction("hide-show", "eye", tr("Hide / Show"), tr("Hide the selected "
                                                                       "components or show them again"),
                   [this] { toggleComponentFlag(true); });
    assemblyAction("fixed-free", "anchor", tr("Fixed / Free"),
                   tr("A fixed component cannot be moved"), [this] { toggleComponentFlag(false); });
    assembly->addSeparator();
    assemblyAction("open-component", "folder-open", tr("Open Component"),
                   tr("Open the file of the selected component in a new tab"),
                   [this] { openComponent(); });
    assemblyAction("reload", "refresh", tr("Reload"), tr("Read all component files "
                                                                       "again"),
                   [this] {
                       if (m_assemblyBuilder) {
                           m_assemblyBuilder->clear();
                       }
                       refreshAll();
                   });

    QToolBar* sheetMetal = addRibbonTab(tr("Sheet Metal"));
    QAction* flangeAction = makeAction("base-flange", "base-flange", tr("Base Flange"),
                                       tr("Sheet metal from a sketch: an open chain of lines is the "
                                          "sheet seen from its edge and every corner becomes a bend; "
                                          "a closed outline is a flat plate"));
    connect(flangeAction, &QAction::triggered, this, &MainWindow::addBaseFlange);
    sheetMetal->addAction(flangeAction);
    QAction* edgeFlangeAction = makeAction("edge-flange", "edge-flange", tr("Edge Flange"),
                                           tr("A wall bent up from an edge of the plate, with a real bend. "
                                              "Click a straight outer edge of the plate first."));
    connect(edgeFlangeAction, &QAction::triggered, this, [this] { addEdgeFlange(false); });
    sheetMetal->addAction(edgeFlangeAction);
    QAction* hemAction = makeAction("hem", "hem", tr("Hem"),
                                    tr("Folds the edge of the sheet back onto itself, to stiffen it and to hide the "
                                       "sharp edge. Click a straight edge of the sheet first."));
    connect(hemAction, &QAction::triggered, this, [this] { addEdgeFlange(true); });
    sheetMetal->addAction(hemAction);
    QAction* bendAction = makeAction("sketched-bend", "sketched-bend", tr("Sketched Bend"),
                                     tr("Bends a plate along a line: draw one straight line across the plate on "
                                        "its face, then click here."));
    connect(bendAction, &QAction::triggered, this, [this] { addSketchedBend(false); });
    sheetMetal->addAction(bendAction);
    QAction* jogAction = makeAction("jog", "jog", tr("Jog"),
                                    tr("Steps a plate along a line: two bends, there and back, so that the far side "
                                       "stays parallel and ends higher or lower. Draw one straight line across "
                                       "the plate on its face, then click here."));
    connect(jogAction, &QAction::triggered, this, [this] { addSketchedBend(true); });
    sheetMetal->addAction(jogAction);
    QAction* formAction = makeAction("form", "form", tr("Form"),
                                     tr("Presses a shape into the sheet: a pocket as large as a closed outline, with "
                                        "walls square to the sheet (a dimple, a boss, an embossed panel). Draw the "
                                        "outline on a flat face of the sheet, then click here. The flat pattern "
                                        "stays whole there."));
    connect(formAction, &QAction::triggered, this, &MainWindow::addForm);
    sheetMetal->addAction(formAction);
    QAction* flatAction = makeAction("flat-pattern", "flat-pattern", tr("Flat Pattern"),
                                     tr("Shows the sheet rolled out flat; click again to bend it back"));
    connect(flatAction, &QAction::triggered, this, &MainWindow::toggleFlatPattern);
    sheetMetal->addAction(flatAction);
    m_dxfAction = makeAction("export-flat-dxf", "file-export", tr("Export DXF"),
                                    tr("Saves the flat sheet with its bend lines as a DXF file for cutting"));
    connect(m_dxfAction, &QAction::triggered, this, &MainWindow::exportFlatPattern);
    sheetMetal->addAction(m_dxfAction);
    QAction* nesting = makeAction("nesting", "nesting", tr("Nesting"),
                                  tr("Lays the flat sheets of parts out on stock sheets for a laser or plasma, as "
                                     "close as they go, and writes DXF files for the machine"));
    connect(nesting, &QAction::triggered, this, [this] {
        NestDialog dialog(*m_kernel, this);
        // The open part, when it is a saved sheet: in the list already.
        if (m_document.type() == DocumentType::Part && !m_filePath.isEmpty() && flatSheet()) {
            if (m_document.modified() && !saveDocument()) {
                return;
            }
            dialog.addPart(m_filePath);
        }
        dialog.exec();
    });
    sheetMetal->addAction(nesting);

    QToolBar* weldments = addRibbonTab(tr("Weldments"));
    QAction* memberAction = makeAction("structural-member", "structural-member", tr("Structural Member"),
                                       tr("A welded frame: a tube, angle or bar along every line of a "
                                          "sketch, mitred where two meet"));
    connect(memberAction, &QAction::triggered, this, &MainWindow::addStructuralMember);
    weldments->addAction(memberAction);
    QAction* capAction = makeAction("end-cap", "end-cap", tr("End Cap"),
                                    tr("Closes the selected ends of bars with plates: on the end, flush or inside"));
    connect(capAction, &QAction::triggered, this, [this] { addWeldPlate(false); });
    weldments->addAction(capAction);
    QAction* gussetAction = makeAction("gusset", "gusset", tr("Gusset"),
                                       tr("A stiffening plate in the corner of two selected flat faces"));
    connect(gussetAction, &QAction::triggered, this, [this] { addWeldPlate(true); });
    weldments->addAction(gussetAction);
    QAction* cutListAction = makeAction("cut-list", "cut-list", tr("Cut List"),
                                        tr("What the frame is made of: its bill, how the bars are cut out of "
                                           "stock, the welds, and the frame as an assembly of its parts"));
    connect(cutListAction, &QAction::triggered, this, &MainWindow::showCutList);
    weldments->addAction(cutListAction);
    QAction* jointAction = makeAction("joint-check", "list-check", tr("Joint Check"),
                                      tr("Bolts and fillet welds checked by EN 1993-1-8: shear, bearing, "
                                         "tension, the plate, the spacings; the welds along or across"));
    connect(jointAction, &QAction::triggered, this, &MainWindow::showJointCheck);
    weldments->addAction(jointAction);
    QAction* steelAction = makeAction("steel-structures", "building-warehouse", tr("Steel Structures"),
                                      tr("A hall and what belongs to it: the frame with its snow and wind, purlins, "
                                         "bracing, trusses, crane runways, stairs; checked, modelled and drawn"));
    connect(steelAction, &QAction::triggered, this, &MainWindow::showSteelStructures);
    weldments->addAction(steelAction);

    QToolBar* evaluate = addRibbonTab(tr("Evaluate"));
    evaluate->addAction(m_dimensionAction);  // outside a sketch it measures the model
    // Its key works on every tab, not only where its button is on show.
    addAction(m_dimensionAction);
    QAction* measureAction = makeAction("measure", "ruler-measure", tr("Measure"),
        tr("Length of the selected edges, area of the selected face, distance of two edges or of "
           "an edge and a face; with nothing selected the volume, surface and centre of mass of "
           "the body"));
    connect(measureAction, &QAction::triggered, this, &MainWindow::measureSelection);
    evaluate->addAction(measureAction);
    QAction* mass = makeAction("volume-and-mass", "cube", tr("Volume and Mass"), tr("Volume and mass of the body"));
    connect(mass, &QAction::triggered, this, [this] {
        if (isAssembly()) {
            QString text = Units::retag(
                tr("Assembly volume: %1 mm³").arg(Units::format(m_assemblyVolume, 3, 2)));
            if (m_assemblyMass > 0.0) {
                text += tr(" · Mass of the parts with a material: %1").arg(formatMass(m_assemblyMass));
            }
            statusBar()->showMessage(text);
            return;
        }
        if (m_shape.isNull()) {
            statusBar()->showMessage(tr("The model has no body yet."), 4000);
            return;
        }
        const double volume = m_kernel->volume(m_shape);
        QString text = Units::retag(tr("Volume: %1 mm³").arg(Units::format(volume, 3, 2)));
        const ctrl3d::core::Material* material =
            ctrl3d::core::findMaterial(m_document.appearance().material);
        if (material != nullptr) {
            text += tr(" · Mass: %1 (%2)")
                        .arg(formatMass(ctrl3d::core::massGrams(m_document.appearance(), volume)),
                             QString::fromStdString(material->name));
        } else {
            text += tr(" · Mass: set a material first");
        }
        statusBar()->showMessage(text);
    });
    evaluate->addAction(mass);
    QAction* interference = makeAction("interference", "collision", tr("Interference"),
                                       tr("Finds the components of the assembly that run into each other and "
                                          "shows them red"));
    connect(interference, &QAction::triggered, this, &MainWindow::showInterference);
    evaluate->addAction(interference);
    QAction* clashes = makeAction("clashes", "clashes", tr("Clashes"),
                                  tr("Routes, ducts, trays, racks, platforms, panels and equipment that run into each other or stand "
                                     "closer than a clearance"));
    connect(clashes, &QAction::triggered, this, &MainWindow::showClashes);
    evaluate->addAction(clashes);
    QAction* driveSizing = makeAction("drive-sizing", "drive-sizing", tr("Drive Sizing"),
                                      tr("Works out the torque and speed a load asks for and lists the motors "
                                         "and gearboxes of the library that can drive it"));
    connect(driveSizing, &QAction::triggered, this, &MainWindow::showDriveSizing);
    evaluate->addAction(driveSizing);
    QAction* materialEvaluate = makeAction("material-2", "material", tr("Material"), tr("Material and colour of the "
                                                                                        "part"));
    connect(materialEvaluate, &QAction::triggered, this, &MainWindow::showMaterial);
    evaluate->addAction(materialEvaluate);

    QToolBar* render = addRibbonTab(tr("Render"));
    QAction* renderAction = makeAction("final-render", "photo", tr("Final Render"),
                                       tr("A photorealistic picture of the model as it is turned now: "
                                          "studio light, soft shadows, reflections and the look of the "
                                          "material"));
    connect(renderAction, &QAction::triggered, this, &MainWindow::showRender);
    render->addAction(renderAction);

    buildDrawingTab();
    return m_ribbon;
}

QWidget* MainWindow::buildLeftPanel() {
    auto* splitter = new QSplitter(Qt::Vertical, this);
    m_leftSplitter = splitter;

    m_tree = new QTreeWidget(splitter);
    m_tree->setHeaderHidden(true);
    m_tree->setIconSize(QSize(18, 18));
    m_tree->setSelectionMode(QAbstractItemView::ExtendedSelection);
    // Features are dragged up and down the tree with the mouse: the order of the tree is the
    // order the part is built in. The drop is handled here (eventFilter), not by the widget.
    m_tree->setDragEnabled(true);
    m_tree->setAcceptDrops(true);
    m_tree->setDropIndicatorShown(true);
    m_tree->setDragDropMode(QAbstractItemView::InternalMove);
    m_tree->viewport()->installEventFilter(this);
    splitter->addWidget(m_tree);

    // Properties of whatever is selected: a feature in the tree, or a line,
    // circle or dimension of the sketch being edited.
    auto* panel = new QWidget(splitter);
    auto* panelLayout = new QVBoxLayout(panel);
    panelLayout->setContentsMargins(8, 6, 8, 6);
    auto* title = new QLabel(tr("Parameters"), panel);
    QFont bold = title->font();
    bold.setBold(true);
    title->setFont(bold);
    panelLayout->addWidget(title);
    // The rows sit in a scroll area, and a long label goes above its field: a feature with many
    // or long parameters must not push the panel wider and the model aside.
    auto* form = new PropertyGrid(panel);
    form->setObjectName(QStringLiteral("propertyGrid"));
    m_properties = new QFormLayout(form);
    m_properties->setContentsMargins(4, 4, 4, 4);
    m_properties->setHorizontalSpacing(10);
    m_properties->setVerticalSpacing(5);
    m_properties->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    m_properties->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_properties->setRowWrapPolicy(QFormLayout::DontWrapRows);
    auto* rows = new QScrollArea(panel);
    rows->setFrameShape(QFrame::NoFrame);
    rows->setWidgetResizable(true);
    rows->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    rows->setWidget(form);
    rows->viewport()->setAutoFillBackground(false);
    form->setAutoFillBackground(false);
    panelLayout->addWidget(rows, 1);
    splitter->addWidget(panel);

    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);
    return splitter;
}

namespace {
// A profile's table values, as the steel tables print them (cm, cm², cm⁴, cm⁶).
QString sectionText(const ctrl3d::core::SectionValues& v, bool tables) {
    const auto n = [](double value, int digits) { return QLocale().toString(value, 'f', digits); };
    QStringList lines;
    lines << MainWindow::tr("A %1 cm², G %2 kg/m, AL %3 m²/m").arg(n(v.area / 100.0, 2), n(v.mass, 2), n(v.surface, 3));
    lines << MainWindow::tr("Iy %1 cm⁴, Wel,y %2 cm³, Wpl,y %3 cm³, iy %4 cm")
                 .arg(n(v.Iy / 1e4, 1), n(v.Wely / 1e3, 1), n(v.Wply / 1e3, 1), n(v.iy / 10.0, 2));
    lines << MainWindow::tr("Iz %1 cm⁴, Wel,z %2 cm³, Wpl,z %3 cm³, iz %4 cm")
                 .arg(n(v.Iz / 1e4, 1), n(v.Welz / 1e3, 1), n(v.Wplz / 1e3, 1), n(v.iz / 10.0, 2));
    if (tables) {
        QString torsion = MainWindow::tr("It %1 cm⁴").arg(n(v.It / 1e4, 2));
        if (v.Wt > 0.0) torsion += MainWindow::tr(", Wt %1 cm³").arg(n(v.Wt / 1e3, 1));
        if (v.Iw > 0.0) torsion += MainWindow::tr(", Iw %1 cm⁶").arg(n(v.Iw / 1e6, 1));
        lines << torsion + MainWindow::tr(", Avz %1 cm²").arg(n(v.Avz / 100.0, 2));
    }
    return lines.join(QLatin1Char('\n'));
}

QString toolboxName(ctrl3d::core::ToolboxKind kind) {
    using ctrl3d::core::ToolboxKind;
    switch (kind) {
        case ToolboxKind::HexBolt:          return MainWindow::tr("Hexagon head screw");
        case ToolboxKind::SocketCapScrew:   return MainWindow::tr("Socket head cap screw");
        case ToolboxKind::CountersunkScrew: return MainWindow::tr("Countersunk socket screw");
        case ToolboxKind::SetScrew:         return MainWindow::tr("Set screw");
        case ToolboxKind::HexNut:           return MainWindow::tr("Hexagon nut");
        case ToolboxKind::Washer:           return MainWindow::tr("Plain washer");
        case ToolboxKind::ParallelPin:      return MainWindow::tr("Parallel pin");
        case ToolboxKind::ParallelKey:      return MainWindow::tr("Parallel key");
        case ToolboxKind::ExternalCirclip:  return MainWindow::tr("Retaining ring for shafts");
        case ToolboxKind::InternalCirclip:  return MainWindow::tr("Retaining ring for bores");
        case ToolboxKind::BallBearing:      return MainWindow::tr("Deep groove ball bearing");
        case ToolboxKind::HexBoltPartial:   return MainWindow::tr("Hexagon head bolt, part thread");
        case ToolboxKind::ButtonHeadScrew:  return MainWindow::tr("Button head socket screw");
        case ToolboxKind::SlottedCheeseScrew: return MainWindow::tr("Slotted cheese head screw");
        case ToolboxKind::SetScrewCone:     return MainWindow::tr("Set screw, cone point");
        case ToolboxKind::ThreadedRod:      return MainWindow::tr("Threaded rod");
        case ToolboxKind::ThinNut:          return MainWindow::tr("Thin hexagon nut");
        case ToolboxKind::LockNut:          return MainWindow::tr("Lock nut with nylon ring");
        case ToolboxKind::LargeWasher:      return MainWindow::tr("Large washer");
        case ToolboxKind::SpringWasher:     return MainWindow::tr("Spring washer");
        case ToolboxKind::InsertBearing:    return MainWindow::tr("Insert bearing UC");
        case ToolboxKind::PillowBlock:      return MainWindow::tr("Pillow block unit UCP");
        case ToolboxKind::FlangeUnit4:      return MainWindow::tr("Square flange unit UCF");
        case ToolboxKind::FlangeUnit2:      return MainWindow::tr("Oval flange unit UCFL");
        case ToolboxKind::TakeUpUnit:       return MainWindow::tr("Take-up unit UCT");
        case ToolboxKind::IBeam:            return MainWindow::tr("I-beam IPE");
        case ToolboxKind::WideBeamA:        return MainWindow::tr("Wide flange beam HEA");
        case ToolboxKind::WideBeamB:        return MainWindow::tr("Wide flange beam HEB");
        case ToolboxKind::WideBeamM:        return MainWindow::tr("Wide flange beam HEM");
        case ToolboxKind::IBeamN:           return MainWindow::tr("I-beam IPN");
        case ToolboxKind::Channel:          return MainWindow::tr("Channel UPE");
        case ToolboxKind::ChannelN:         return MainWindow::tr("Channel UPN");
        case ToolboxKind::ZPurlin:          return MainWindow::tr("Purlin Z, cold-formed");
        case ToolboxKind::CPurlin:          return MainWindow::tr("Purlin C, cold-formed");
        case ToolboxKind::EqualAngle:       return MainWindow::tr("Equal angle L");
        case ToolboxKind::UnequalAngle:     return MainWindow::tr("Unequal angle L");
        case ToolboxKind::SquareTube:       return MainWindow::tr("Square hollow section");
        case ToolboxKind::RectTube:         return MainWindow::tr("Rectangular hollow section");
        case ToolboxKind::HotSquareTube:    return MainWindow::tr("Square hollow section, hot finished");
        case ToolboxKind::HotRectTube:      return MainWindow::tr("Rectangular hollow section, hot finished");
        case ToolboxKind::FlatBar:          return MainWindow::tr("Flat bar FL");
        case ToolboxKind::RoundTube:        return MainWindow::tr("Round tube");
        case ToolboxKind::StepperMotor:     return MainWindow::tr("Stepper motor NEMA");
        case ToolboxKind::ServoMotor:       return MainWindow::tr("Servo motor");
        case ToolboxKind::PlanetaryGearbox: return MainWindow::tr("Planetary gearbox");
    }
    return {};
}

QString toolboxGroupName(ctrl3d::core::ToolboxGroup group) {
    using ctrl3d::core::ToolboxGroup;
    switch (group) {
        case ToolboxGroup::Screws:   return MainWindow::tr("Screws and bolts");
        case ToolboxGroup::Nuts:     return MainWindow::tr("Nuts");
        case ToolboxGroup::Washers:  return MainWindow::tr("Washers");
        case ToolboxGroup::Pins:     return MainWindow::tr("Pins and keys");
        case ToolboxGroup::Rings:    return MainWindow::tr("Retaining rings");
        case ToolboxGroup::Bearings: return MainWindow::tr("Bearings");
        case ToolboxGroup::Units:    return MainWindow::tr("Bearing units");
        case ToolboxGroup::Profiles: return MainWindow::tr("Profiles (sketch to extrude)");
        case ToolboxGroup::Motors:   return MainWindow::tr("Motors");
        case ToolboxGroup::Gearboxes: return MainWindow::tr("Gearboxes");
    }
    return {};
}

// The chapters of the library, each holding one or more groups.
enum class LibraryChapter { Fasteners, Bearings, Profiles, Drives };

LibraryChapter chapterOf(ctrl3d::core::ToolboxGroup group) {
    using ctrl3d::core::ToolboxGroup;
    switch (group) {
        case ToolboxGroup::Bearings:
        case ToolboxGroup::Units:    return LibraryChapter::Bearings;
        case ToolboxGroup::Profiles: return LibraryChapter::Profiles;
        case ToolboxGroup::Motors:
        case ToolboxGroup::Gearboxes: return LibraryChapter::Drives;
        default:                     return LibraryChapter::Fasteners;
    }
}

QString chapterName(LibraryChapter chapter) {
    switch (chapter) {
        case LibraryChapter::Fasteners: return MainWindow::tr("Fasteners");
        case LibraryChapter::Bearings:  return MainWindow::tr("Bearings and units");
        case LibraryChapter::Profiles:  return MainWindow::tr("Structural profiles (sketch to extrude)");
        case LibraryChapter::Drives:    return MainWindow::tr("Drives");
    }
    return {};
}
}  // namespace

// A standard part from the toolbox: into the assembly as a component, or
// opened as a part of its own.
void MainWindow::insertToolboxPart(int kindIndex) {
    using namespace ctrl3d::core;
    const ToolboxKind kind = static_cast<ToolboxKind>(kindIndex);
    const Standard standard = m_settings.standard == 1 ? Standard::Din : Standard::Iso;
    bool hasLength = false, sketchOnly = false;
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (entry.kind == kind) {
            hasLength = entry.hasLength;
            sketchOnly = entry.sketchOnly;
        }
    }
    if (sketchOnly && (isAssembly() || m_activeSketch != 0)) {
        statusBar()->showMessage(
            tr("A profile is added to a part as a sketch: open or start a part and finish the sketch "
               "you are in."), 8000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(toolboxName(kind));
    auto* form = new QFormLayout(&dialog);
    // What the part looks like, above its sizes.
    for (const ToolboxEntry& entry : toolboxKinds()) {
        const QPixmap picture(QStringLiteral(":/toolbox/%1.png").arg(QString::fromStdString(entry.id)));
        if (entry.kind == kind && !picture.isNull()) {
            auto* preview = new QLabel(&dialog);
            preview->setPixmap(picture.scaled(160, 160, Qt::KeepAspectRatio, Qt::SmoothTransformation));
            preview->setAlignment(Qt::AlignCenter);
            form->addRow(preview);
        }
    }
    auto* size = new QComboBox(&dialog);
    for (const std::string& each : toolboxSizes(kind)) {
        size->addItem(QString::fromStdString(each));
    }
    size->setCurrentIndex(std::min(4, size->count() - 1));
    form->addRow(tr("Size:"), size);
    auto* length = new QComboBox(&dialog);
    if (hasLength) {
        form->addRow(tr("Length (mm)"), length);
    } else {
        length->hide();
    }
    auto* name = new QLabel(&dialog);
    form->addRow(tr("Designation:"), name);
    // A profile shows its table values.
    auto* values = new QLabel(&dialog);
    values->setTextInteractionFlags(Qt::TextSelectableByMouse);
    values->hide();
    form->addRow(values);
    // A profile can be checked for what it is to carry (EN 1993-1-1).
    auto* check = new QGroupBox(tr("Check (EN 1993-1-1)"), &dialog);
    check->setCheckable(true);
    check->setChecked(false);
    auto* checkForm = new QFormLayout(check);
    auto* grade = new QComboBox(check);
    for (const SteelGrade& each : steelGrades()) grade->addItem(QString::fromStdString(each.name));
    grade->setCurrentIndex(2);  // S355
    checkForm->addRow(tr("Steel:"), grade);
    const auto loadSpin = [&](const QString& suffix, double low, double high) {
        auto* spin = new QDoubleSpinBox(check);
        spin->setRange(low, high);
        spin->setDecimals(1);
        spin->setSuffix(suffix);
        spin->setKeyboardTracking(false);
        return spin;
    };
    auto* lcrY = loadSpin(QStringLiteral(" mm"), 0.0, 100000.0);
    auto* lcrZ = loadSpin(QStringLiteral(" mm"), 0.0, 100000.0);
    lcrY->setValue(3000.0);
    lcrZ->setValue(3000.0);
    auto* axial = loadSpin(QStringLiteral(" kN"), -100000.0, 100000.0);
    auto* bendY = loadSpin(QStringLiteral(" kN·m"), -100000.0, 100000.0);
    auto* bendZ = loadSpin(QStringLiteral(" kN·m"), -100000.0, 100000.0);
    auto* shear = loadSpin(QStringLiteral(" kN"), -100000.0, 100000.0);
    checkForm->addRow(tr("Buckling length Lcr,y / Lcr,z:"), [&] {
        auto* row = new QWidget(check);
        auto* lay = new QHBoxLayout(row);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(lcrY);
        lay->addWidget(lcrZ);
        return row;
    }());
    checkForm->addRow(tr("Axial force N (+ compression):"), axial);
    checkForm->addRow(tr("Bending My / Mz:"), [&] {
        auto* row = new QWidget(check);
        auto* lay = new QHBoxLayout(row);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(bendY);
        lay->addWidget(bendZ);
        return row;
    }());
    checkForm->addRow(tr("Shear Vz:"), shear);
    // Lateral torsional buckling: the length between the holds of the compressed flange, the moment's shape.
    auto* lcrLT = loadSpin(QStringLiteral(" mm"), 0.0, 100000.0);
    lcrLT->setSpecialValueText(tr("held all along"));
    auto* shape = new QComboBox(check);
    shape->addItem(tr("Uniform moment (C1 1.0)"), 1.0);
    shape->addItem(tr("Uniform load (C1 1.13)"), 1.13);
    shape->addItem(tr("Load at the middle (C1 1.35)"), 1.35);
    shape->addItem(tr("Moment falling to nothing (C1 1.77)"), 1.77);
    checkForm->addRow(tr("Lateral hold spacing Lcr,LT:"), lcrLT);
    checkForm->addRow(tr("Moment shape:"), shape);
    auto* level = new QComboBox(check);
    level->addItem(tr("At the shear centre"), 0);
    level->addItem(tr("On the top flange"), 1);
    level->addItem(tr("Hanging from the bottom flange"), -1);
    checkForm->addRow(tr("Load acts:"), level);
    auto* verdict = new QLabel(check);
    verdict->setWordWrap(true);
    verdict->setTextInteractionFlags(Qt::TextSelectableByMouse);
    checkForm->addRow(verdict);
    check->hide();
    form->addRow(check);
    QDialog* host = &dialog;
    const auto recheck = [=] {
        for (QWidget* w : check->findChildren<QWidget*>()) {
            if (w != check) w->setVisible(check->isChecked());
        }
        if (!check->isChecked()) {
            host->adjustSize();
            return;
        }
        MemberLoads loads;
        loads.N = axial->value();
        loads.My = bendY->value();
        loads.Mz = bendZ->value();
        loads.Vz = shear->value();
        loads.LcrY = lcrY->value();
        loads.LcrZ = lcrZ->value();
        loads.LcrLT = lcrLT->value();
        loads.C1 = shape->currentData().toDouble();
        loads.loadLevel = level->currentData().toInt();
        const auto c = checkMember(kind, size->currentText().toStdString(), grade->currentText().toStdString(), loads);
        if (!c) {
            verdict->clear();
            return;
        }
        const auto pct = [](double use) { return QStringLiteral("%1 %").arg(use * 100.0, 0, 'f', 0); };
        QStringList lines;
        lines << tr("Class %1, fy %2 N/mm²").arg(c->sectionClass).arg(c->fy, 0, 'f', 0);
        if (c->sectionClass == 4) {
            lines << tr("Effective section: Aeff %1 cm², Weff,y %2 cm³, Weff,z %3 cm³")
                         .arg(c->Aeff / 100.0, 0, 'f', 2).arg(c->WeffY / 1e3, 0, 'f', 1).arg(c->WeffZ / 1e3, 0, 'f', 1);
        }
        lines << tr("Npl,Rd %1 kN; Nb,Rd y %2 kN (χ %3, curve %4), z %5 kN (χ %6, curve %7)")
                     .arg(c->NplRd, 0, 'f', 0).arg(c->NbRdY, 0, 'f', 0).arg(c->chiY, 0, 'f', 3)
                     .arg(c->curveY == '0' ? QStringLiteral("a0") : QString(QChar(c->curveY)))
                     .arg(c->NbRdZ, 0, 'f', 0).arg(c->chiZ, 0, 'f', 3)
                     .arg(c->curveZ == '0' ? QStringLiteral("a0") : QString(QChar(c->curveZ)));
        lines << tr("Mc,y,Rd %1 kN·m, Mc,z,Rd %2 kN·m, Vpl,Rd %3 kN").arg(c->McRdY, 0, 'f', 1).arg(c->McRdZ, 0, 'f', 1).arg(c->VplRd, 0, 'f', 0);
        if (c->NbRdV > 0.0) {
            lines << tr("Nb,Rd v %1 kN (χ %2, λ %3, curve b)").arg(c->NbRdV, 0, 'f', 0).arg(c->chiV, 0, 'f', 3).arg(c->lambdaV, 0, 'f', 3);
        }
        if (c->rhoShear > 0.0) lines << tr("Shear over half Vpl,Rd: ρ %1, Mc,y,Rd lowered").arg(c->rhoShear, 0, 'f', 3);
        if (c->McrLT > 0.0) {
            lines << tr("Mcr %1 kN·m, λLT %2, χLT %3 (curve %4), Mb,Rd %5 kN·m")
                         .arg(c->McrLT, 0, 'f', 1).arg(c->lambdaLT, 0, 'f', 3).arg(c->chiLT, 0, 'f', 3)
                         .arg(QString(QChar(c->curveLT))).arg(c->MbRd, 0, 'f', 1);
        }
        lines << tr("Use: axial %1, bending y %2, bending z %3, shear %4, together %5")
                     .arg(pct(c->useAxial), pct(c->useBendingY), pct(c->useBendingZ), pct(c->useShear), pct(c->useTogether));
        if (c->McrLT > 0.0) lines << tr("Use in lateral torsional buckling %1").arg(pct(c->useLTB));
        if (c->use661 > 0.0 || c->use662 > 0.0) {
            lines << tr("Annex B: kyy %1, kyz %2, kzy %3, kzz %4; (6.61) %5, (6.62) %6")
                         .arg(c->kyy, 0, 'f', 3).arg(c->kyz, 0, 'f', 3).arg(c->kzy, 0, 'f', 3).arg(c->kzz, 0, 'f', 3)
                         .arg(pct(c->use661), pct(c->use662));
        }
        QString text = lines.join(QStringLiteral("<br>"));
        text += c->worst <= 1.0 ? QStringLiteral("<br><b style=\"color:#1b7a2e\">%1</b>").arg(tr("It carries it."))
                                : QStringLiteral("<br><b style=\"color:#b00020\">%1</b>").arg(tr("It does not carry it."));
        for (const std::string& note : c->notes) text += QStringLiteral("<br><i>%1</i>").arg(QString::fromStdString(note).toHtmlEscaped());
        verdict->setText(text);
        // The notes wrapped on whole lines: the label as tall as its text at its width.
        verdict->setMinimumHeight(verdict->heightForWidth(std::max(verdict->width(), 400)));
        host->adjustSize();
    };
    connect(check, &QGroupBox::toggled, &dialog, recheck);
    connect(grade, &QComboBox::currentIndexChanged, &dialog, recheck);
    connect(shape, &QComboBox::currentIndexChanged, &dialog, recheck);
    connect(level, &QComboBox::currentIndexChanged, &dialog, recheck);
    for (QDoubleSpinBox* spin : {lcrY, lcrZ, axial, bendY, bendZ, shear, lcrLT}) {
        connect(spin, &QDoubleSpinBox::valueChanged, &dialog, recheck);
    }
    // A drive says what it can do, for choosing one by the load.
    auto* drive = new QLabel(&dialog);
    drive->setWordWrap(true);
    drive->hide();
    form->addRow(drive);
    const auto chosenLength = [=] { return hasLength ? length->currentData().toDouble() : 0.0; };
    const auto rename = [=] {
        name->setText(QString::fromStdString(
            toolboxDesignation(standard, kind, size->currentText().toStdString(), chosenLength())));
        const auto section = toolboxSection(kind, size->currentText().toStdString());
        values->setVisible(section.has_value());
        if (section) values->setText(sectionText(*section, true));
        check->setVisible(section.has_value());
        recheck();
        const auto data = toolboxDriveData(kind, size->currentText().toStdString(), chosenLength());
        drive->setVisible(data.has_value());
        if (data) {
            QStringList lines;
            if (data->ratio > 0.0) {
                lines << tr("Ratio: %1 : 1").arg(data->ratio, 0, 'f', 0);
                lines << tr("Torque allowed at the output: %1 N·m").arg(data->torque, 0, 'g', 3);
                lines << tr("Efficiency: %1 %").arg(data->efficiency * 100.0, 0, 'f', 0);
            } else {
                lines << (data->holding ? tr("Holding torque: %1 N·m") : tr("Rated torque: %1 N·m")).arg(data->torque, 0, 'g', 3);
            }
            if (data->speed > 0.0) {
                lines << tr("Rated speed: %1 rpm").arg(data->speed, 0, 'f', 0);
            }
            if (data->power > 0.0) {
                lines << tr("Rated power: %1 W").arg(data->power, 0, 'f', 0);
            }
            lines << (data->ratio > 0.0 ? tr("Typical values of this size; check the data sheet of the gearbox you buy.")
                                        : tr("Typical values of this size; check the data sheet of the motor you buy."));
            drive->setText(lines.join(QStringLiteral("\n")));
        }
    };
    const auto relist = [=] {
        const double before = chosenLength();
        length->clear();
        int nearest = 0;
        const std::vector<double> lengths = toolboxLengths(kind, size->currentText().toStdString());
        for (std::size_t i = 0; i < lengths.size(); ++i) {
            length->addItem(QString::number(lengths[i]), lengths[i]);
            if (std::abs(lengths[i] - before) < std::abs(lengths[static_cast<std::size_t>(nearest)] - before)) {
                nearest = static_cast<int>(i);
            }
        }
        // The first time: a middling length.
        length->setCurrentIndex(before > 0.0 ? nearest : static_cast<int>(lengths.size()) / 3);
        rename();
    };
    connect(size, &QComboBox::currentIndexChanged, &dialog, relist);
    connect(length, &QComboBox::currentIndexChanged, &dialog, rename);
    relist();
    form->addRow(new QLabel(sketchOnly ? tr("The profile is added as a sketch on the Front plane. "
                                            "Extrude it to the length you need.")
                                       : tr("The standard (ISO or DIN) is chosen in the settings."),
                            &dialog));
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    std::string error;
    const auto part = toolboxPart(standard, kind, size->currentText().toStdString(), chosenLength(), &error);
    if (!part) {
        statusBar()->showMessage(tr("The part cannot be made: %1").arg(QString::fromStdString(error)), 7000);
        return;
    }
    if (sketchOnly) {
        // Only the cross-section: a sketch in this part, to be extruded.
        const Feature& drawn = part->features().back();
        auto command = std::make_unique<AddFeatureCommand>(FeatureType::Sketch, part->name(),
                                                           std::map<std::string, double>{}, drawn.sketch);
        AddFeatureCommand* added = command.get();
        m_history.execute(m_document, std::move(command));
        const FeatureId sketchId = added->featureId();
        refreshAll(true);
        selectFeature(sketchId, false);
        m_viewport->zoomToFit();
        statusBar()->showMessage(tr("Profile %1 added as a sketch. Extrude it to the length you need.")
                                     .arg(QString::fromStdString(part->name())), 9000);
        return;
    }
    // Toolbox parts of a saved assembly live beside it, so the assembly can
    // be moved with them; otherwise in the program's own folder.
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) +
                     QStringLiteral("/toolbox");
    if (isAssembly() && !m_filePath.isEmpty()) {
        folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    }
    QDir().mkpath(folder);
    const QString path = QDir(folder).filePath(QString::fromStdString(part->name()) + QStringLiteral(".ctrl3d"));
    if (!ctrl3d::io::save(*part, path.toStdString(), error)) {
        QMessageBox::warning(this, toolboxName(kind),
                             tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    if (isAssembly()) {
        insertComponentFiles({path});
    } else if (openFile(path)) {
        statusBar()->showMessage(tr("Opened: %1").arg(path), 5000);
    }
}

namespace {
// The texts of the piping parts, written in the core in English: listed here for the tables.
[[maybe_unused]] const char* const kPipingTexts[] = {
    QT_TRANSLATE_NOOP("Piping", "Pipe"),
    QT_TRANSLATE_NOOP("Piping", "Standard"),
    QT_TRANSLATE_NOOP("Piping", "Size"),
    QT_TRANSLATE_NOOP("Piping", "Wall"),
    QT_TRANSLATE_NOOP("Piping", "SDR"),
    QT_TRANSLATE_NOOP("Piping", "First end"),
    QT_TRANSLATE_NOOP("Piping", "Second end"),
    QT_TRANSLATE_NOOP("Piping", "Length"),
    QT_TRANSLATE_NOOP("Piping", "EN 10220 / ISO 4200 - steel (EN 10216, EN 10217)"),
    QT_TRANSLATE_NOOP("Piping", "ASME B36.10M - steel, schedules"),
    QT_TRANSLATE_NOOP("Piping", "ASME B36.19M - stainless, schedules"),
    QT_TRANSLATE_NOOP("Piping", "EN ISO 1127 - stainless (EN 10216-5, EN 10217-7)"),
    QT_TRANSLATE_NOOP("Piping", "DIN 11850 - stainless, food and pharma (series 2)"),
    QT_TRANSLATE_NOOP("Piping", "EN 10255 - threaded steel (DIN 2440, DIN 2441)"),
    QT_TRANSLATE_NOOP("Piping", "EN 1057 - copper"),
    QT_TRANSLATE_NOOP("Piping", "EN 12201 / ISO 4427 - PE 100"),
    QT_TRANSLATE_NOOP("Piping", "EN ISO 1452 - PVC-U"),
    QT_TRANSLATE_NOOP("Piping", "Plain (square cut)"),
    QT_TRANSLATE_NOOP("Piping", "V bevel 30° (EN ISO 9692-1)"),
    QT_TRANSLATE_NOOP("Piping", "Bevel 37.5° (ASME B16.25)"),
    QT_TRANSLATE_NOOP("Piping", "J bevel (U groove)"),
    QT_TRANSLATE_NOOP("Piping", "Pipe thread (ISO 7-1)"),
    QT_TRANSLATE_NOOP("Piping", "Elbow"),
    QT_TRANSLATE_NOOP("Piping", "Tee"),
    QT_TRANSLATE_NOOP("Piping", "Reducer"),
    QT_TRANSLATE_NOOP("Piping", "Cap"),
    QT_TRANSLATE_NOOP("Piping", "Stub end"),
    QT_TRANSLATE_NOOP("Piping", "Branch"),
    QT_TRANSLATE_NOOP("Piping", "Small end"),
    QT_TRANSLATE_NOOP("Piping", "Angle"),
    QT_TRANSLATE_NOOP("Piping", "Radius"),
    QT_TRANSLATE_NOOP("Piping", "Type"),
    QT_TRANSLATE_NOOP("Piping", "Pattern"),
    QT_TRANSLATE_NOOP("Piping", "Ends"),
    QT_TRANSLATE_NOOP("Piping", "EN 10253-2 - steel (EN 10220 sizes)"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.9 - steel (B36.10M schedules)"),
    QT_TRANSLATE_NOOP("Piping", "EN 10253-4 - stainless (EN ISO 1127 sizes)"),
    QT_TRANSLATE_NOOP("Piping", "MSS SP-43 / ASME B16.9 - stainless (5S, 10S, 40S, 80S)"),
    QT_TRANSLATE_NOOP("Piping", "Long radius 1.5D (LR, EN 10253 type 3D)"),
    QT_TRANSLATE_NOOP("Piping", "Short radius 1D (SR, EN 10253 type 2D)"),
    QT_TRANSLATE_NOOP("Piping", "3D (R = 3 x NPS)"),
    QT_TRANSLATE_NOOP("Piping", "5D (R = 5 x NPS)"),
    QT_TRANSLATE_NOOP("Piping", "Concentric"),
    QT_TRANSLATE_NOOP("Piping", "Eccentric"),
    QT_TRANSLATE_NOOP("Piping", "Long (ASME B16.9)"),
    QT_TRANSLATE_NOOP("Piping", "Short (MSS SP-43)"),
    QT_TRANSLATE_NOOP("Piping", "Flange"),
    QT_TRANSLATE_NOOP("Piping", "Gasket"),
    QT_TRANSLATE_NOOP("Piping", "Stud bolts"),
    QT_TRANSLATE_NOOP("Piping", "Pressure (PN)"),
    QT_TRANSLATE_NOOP("Piping", "Class"),
    QT_TRANSLATE_NOOP("Piping", "Facing"),
    QT_TRANSLATE_NOOP("Piping", "Welding end"),
    QT_TRANSLATE_NOOP("Piping", "Material"),
    QT_TRANSLATE_NOOP("Piping", "Flanges"),
    QT_TRANSLATE_NOOP("Piping", "Gasket thickness"),
    QT_TRANSLATE_NOOP("Piping", "Thickness"),
    QT_TRANSLATE_NOOP("Piping", "Outside diameter D"),
    QT_TRANSLATE_NOOP("Piping", "Bolt circle K"),
    QT_TRANSLATE_NOOP("Piping", "Holes"),
    QT_TRANSLATE_NOOP("Piping", "Hole diameter L"),
    QT_TRANSLATE_NOOP("Piping", "Thickness C"),
    QT_TRANSLATE_NOOP("Piping", "Raised face d1"),
    QT_TRANSLATE_NOOP("Piping", "Raised face height f1"),
    QT_TRANSLATE_NOOP("Piping", "Pipe outside"),
    QT_TRANSLATE_NOOP("Piping", "Hub diameter N1"),
    QT_TRANSLATE_NOOP("Piping", "Length H"),
    QT_TRANSLATE_NOOP("Piping", "Straight neck H3"),
    QT_TRANSLATE_NOOP("Piping", "Bore B"),
    QT_TRANSLATE_NOOP("Piping", "Hub diameter"),
    QT_TRANSLATE_NOOP("Piping", "EN 1092-1 - steel flanges, PN"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.5 - flanges NPS 1/2 to 24, Class"),
    QT_TRANSLATE_NOOP("Piping", "Own sizes (flange generator)"),
    QT_TRANSLATE_NOOP("Piping", "EN 1514-1 - flat gaskets for PN flanges"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.21 - flat gaskets for Class flanges"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.20 - ring joint gaskets"),
    QT_TRANSLATE_NOOP("Piping", "Type 11 - weld neck"),
    QT_TRANSLATE_NOOP("Piping", "Type 01 - plate for welding"),
    QT_TRANSLATE_NOOP("Piping", "Type 02 - loose plate"),
    QT_TRANSLATE_NOOP("Piping", "Type 05 - blind"),
    QT_TRANSLATE_NOOP("Piping", "Type 12 - hubbed slip-on"),
    QT_TRANSLATE_NOOP("Piping", "Type 13 - hubbed threaded"),
    QT_TRANSLATE_NOOP("Piping", "Weld neck (WN)"),
    QT_TRANSLATE_NOOP("Piping", "Slip-on (SO)"),
    QT_TRANSLATE_NOOP("Piping", "Socket welding (SW)"),
    QT_TRANSLATE_NOOP("Piping", "Threaded (THD)"),
    QT_TRANSLATE_NOOP("Piping", "Lap joint (LJ)"),
    QT_TRANSLATE_NOOP("Piping", "Blind (BL)"),
    QT_TRANSLATE_NOOP("Piping", "Plate"),
    QT_TRANSLATE_NOOP("Piping", "Blind"),
    QT_TRANSLATE_NOOP("Piping", "Inside the bolts (IBC)"),
    QT_TRANSLATE_NOOP("Piping", "Full face (FF)"),
    QT_TRANSLATE_NOOP("Piping", "Octagonal ring"),
    QT_TRANSLATE_NOOP("Piping", "Oval ring"),
    QT_TRANSLATE_NOOP("Piping", "Type A - flat face"),
    QT_TRANSLATE_NOOP("Piping", "Type B1 - raised face"),
    QT_TRANSLATE_NOOP("Piping", "Type B2 - raised face, fine finish"),
    QT_TRANSLATE_NOOP("Piping", "Raised face (RF)"),
    QT_TRANSLATE_NOOP("Piping", "Flat face (FF)"),
    QT_TRANSLATE_NOOP("Piping", "Ring joint (RTJ)"),
    QT_TRANSLATE_NOOP("Piping", "Raised face"),
    QT_TRANSLATE_NOOP("Piping", "Flat face"),
    QT_TRANSLATE_NOOP("Piping", "Carbon steel"),
    QT_TRANSLATE_NOOP("Piping", "Stainless steel"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.20 - spiral wound gaskets"),
    QT_TRANSLATE_NOOP("Piping", "With centering ring (CG)"),
    QT_TRANSLATE_NOOP("Piping", "With centering and inner ring (CGI)"),
    QT_TRANSLATE_NOOP("Piping", "Type C - tongue"),
    QT_TRANSLATE_NOOP("Piping", "Type D - groove"),
    QT_TRANSLATE_NOOP("Piping", "Type E - spigot"),
    QT_TRANSLATE_NOOP("Piping", "Type F - recess"),
    QT_TRANSLATE_NOOP("Piping", "Type G - O-ring spigot"),
    QT_TRANSLATE_NOOP("Piping", "Type H - O-ring groove"),
    QT_TRANSLATE_NOOP("Piping", "Valve"),
    QT_TRANSLATE_NOOP("Piping", "EN 558 - PN valves (flanged)"),
    QT_TRANSLATE_NOOP("Piping", "ASME B16.10 - Class valves (flanged)"),
    QT_TRANSLATE_NOOP("Piping", "Gate valve"),
    QT_TRANSLATE_NOOP("Piping", "Globe valve"),
    QT_TRANSLATE_NOOP("Piping", "Ball valve"),
    QT_TRANSLATE_NOOP("Piping", "Butterfly valve (wafer)"),
    QT_TRANSLATE_NOOP("Piping", "Butterfly valve"),
    QT_TRANSLATE_NOOP("Piping", "Swing check valve"),
    QT_TRANSLATE_NOOP("Piping", "Y strainer"),
    QT_TRANSLATE_NOOP("Piping", "Cast iron"),
    QT_TRANSLATE_NOOP("Piping", "Face to face"),
    QT_TRANSLATE_NOOP("Piping", "EN 558 series 14 (short, DIN 3202 F4)"),
    QT_TRANSLATE_NOOP("Piping", "Short pattern (ASME B16.10)"),
    QT_TRANSLATE_NOOP("Piping", "Long pattern (full bore, ASME B16.10)"),
    QT_TRANSLATE_NOOP("Piping", "EN 558 series 15 (long, DIN 3202 F5)"),
    QT_TRANSLATE_NOOP("Piping", "Pipe support"),
    QT_TRANSLATE_NOOP("Piping", "Supports"),
    QT_TRANSLATE_NOOP("Piping", "Support span"),
    QT_TRANSLATE_NOOP("Piping", "By the pipe (ASME B31.1)"),
    QT_TRANSLATE_NOOP("Piping", "Pipe clamp with hanger rod"),
    QT_TRANSLATE_NOOP("Piping", "Pipe shoe"),
    QT_TRANSLATE_NOOP("Piping", "U-bolt (DIN 3570)"),
    QT_TRANSLATE_NOOP("Piping", "U-bolt"),
    QT_TRANSLATE_NOOP("Piping", "Galvanized steel"),
    QT_TRANSLATE_NOOP("Piping", "None"),
    QT_TRANSLATE_NOOP("Piping", "Plastic fitting"),
    QT_TRANSLATE_NOOP("Piping", "Threaded fitting"),
    QT_TRANSLATE_NOOP("Piping", "Press fitting"),
    QT_TRANSLATE_NOOP("Piping", "Elbow 90°"),
    QT_TRANSLATE_NOOP("Piping", "Elbow 45°"),
    QT_TRANSLATE_NOOP("Piping", "Coupler"),
    QT_TRANSLATE_NOOP("Piping", "Socket (coupling)"),
    QT_TRANSLATE_NOOP("Piping", "Hexagon nipple"),
    QT_TRANSLATE_NOOP("Piping", "Plug"),
    QT_TRANSLATE_NOOP("Piping", "Union"),
    QT_TRANSLATE_NOOP("Piping", "Tee"),
    QT_TRANSLATE_NOOP("Piping", "Reducer"),
    QT_TRANSLATE_NOOP("Piping", "Cap"),
    QT_TRANSLATE_NOOP("Piping", "Small end"),
    QT_TRANSLATE_NOOP("Piping", "PE 100 electrofusion (EN 12201-3, EN 1555-3)"),
    QT_TRANSLATE_NOOP("Piping", "PVC-U solvent cement (EN ISO 1452-3)"),
    QT_TRANSLATE_NOOP("Piping", "EN 10242 - malleable iron, Rp threads"),
    QT_TRANSLATE_NOOP("Piping", "EN 1254-7 - copper press"),
    QT_TRANSLATE_NOOP("Piping", "PE 100"),
    QT_TRANSLATE_NOOP("Piping", "PVC-U"),
    QT_TRANSLATE_NOOP("Piping", "Black"),
    QT_TRANSLATE_NOOP("Piping", "Copper"),
    QT_TRANSLATE_NOOP("Piping", "System"),
    QT_TRANSLATE_NOOP("Piping", "Bends"),
    QT_TRANSLATE_NOOP("Piping", "Branches"),
    QT_TRANSLATE_NOOP("Piping", "Insulation"),
    QT_TRANSLATE_NOOP("Piping", "Operating temperature"),
    QT_TRANSLATE_NOOP("Piping", "Inductive sensor"),
    QT_TRANSLATE_NOOP("Piping", "Capacitive sensor"),
    QT_TRANSLATE_NOOP("Piping", "Position switch"),
    QT_TRANSLATE_NOOP("Piping", "Photoelectric sensor"),
    QT_TRANSLATE_NOOP("Piping", "Cylinder sensor"),
    QT_TRANSLATE_NOOP("Piping", "Rotary encoder"),
    QT_TRANSLATE_NOOP("Piping", "Output"),
    QT_TRANSLATE_NOOP("Piping", "Connection"),
    QT_TRANSLATE_NOOP("Piping", "Contacts"),
    QT_TRANSLATE_NOOP("Piping", "Body"),
    QT_TRANSLATE_NOOP("Piping", "Pulses per revolution"),
    QT_TRANSLATE_NOOP("Piping", "Bits per revolution"),
    QT_TRANSLATE_NOOP("Piping", "Flush"),
    QT_TRANSLATE_NOOP("Piping", "Non-flush"),
    QT_TRANSLATE_NOOP("Piping", "Connector"),
    QT_TRANSLATE_NOOP("Piping", "Cable"),
    QT_TRANSLATE_NOOP("Piping", "Plunger"),
    QT_TRANSLATE_NOOP("Piping", "Roller plunger"),
    QT_TRANSLATE_NOOP("Piping", "Roller lever"),
    QT_TRANSLATE_NOOP("Piping", "Metal"),
    QT_TRANSLATE_NOOP("Piping", "Plastic"),
    QT_TRANSLATE_NOOP("Piping", "T-slot"),
    QT_TRANSLATE_NOOP("Piping", "C-slot"),
    QT_TRANSLATE_NOOP("Piping", "Clamping flange"),
    QT_TRANSLATE_NOOP("Piping", "Synchro flange"),
    QT_TRANSLATE_NOOP("Piping", "Diffuse"),
    QT_TRANSLATE_NOOP("Piping", "Background suppression"),
    QT_TRANSLATE_NOOP("Piping", "Retro-reflective"),
    QT_TRANSLATE_NOOP("Piping", "Through-beam"),
    QT_TRANSLATE_NOOP("Piping", "Electronic (magnetoresistive)"),
    QT_TRANSLATE_NOOP("Piping", "Reed contact"),
    QT_TRANSLATE_NOOP("Piping", "Incremental"),
    QT_TRANSLATE_NOOP("Piping", "Absolute singleturn"),
    QT_TRANSLATE_NOOP("Piping", "Absolute multiturn"),
    QT_TRANSLATE_NOOP("Piping", "Switching flag"),
    QT_TRANSLATE_NOOP("Piping", "Sensor bracket"),
    QT_TRANSLATE_NOOP("Piping", "Actuator"),
    QT_TRANSLATE_NOOP("Piping", "Slot"),
    QT_TRANSLATE_NOOP("Piping", "Three-phase motor"),
    QT_TRANSLATE_NOOP("Piping", "Servo motor"),
    QT_TRANSLATE_NOOP("Piping", "Jaw coupling"),
    QT_TRANSLATE_NOOP("Piping", "Planetary gearbox"),
    QT_TRANSLATE_NOOP("Piping", "Power"),
    QT_TRANSLATE_NOOP("Piping", "Brake"),
    QT_TRANSLATE_NOOP("Piping", "Bore 1"),
    QT_TRANSLATE_NOOP("Piping", "Bore 2"),
    QT_TRANSLATE_NOOP("Piping", "Ratio"),
    QT_TRANSLATE_NOOP("Piping", "Foot (B3)"),
    QT_TRANSLATE_NOOP("Piping", "Flange (B5)"),
    QT_TRANSLATE_NOOP("Piping", "Profile rail"),
    QT_TRANSLATE_NOOP("Piping", "Ball carriage"),
    QT_TRANSLATE_NOOP("Piping", "Ball screw"),
    QT_TRANSLATE_NOOP("Piping", "Ball nut"),
    QT_TRANSLATE_NOOP("Piping", "Screw support"),
    QT_TRANSLATE_NOOP("Piping", "Lead"),
    QT_TRANSLATE_NOOP("Piping", "Ball track"),
    QT_TRANSLATE_NOOP("Piping", "Bore"),
    QT_TRANSLATE_NOOP("Piping", "Bore height"),
    QT_TRANSLATE_NOOP("Piping", "Use"),
    QT_TRANSLATE_NOOP("Piping", "Flanged"),
    QT_TRANSLATE_NOOP("Piping", "Narrow"),
    QT_TRANSLATE_NOOP("Piping", "Fixed (BK)"),
    QT_TRANSLATE_NOOP("Piping", "Floating (BF)"),
    QT_TRANSLATE_NOOP("Piping", "Long"),
    QT_TRANSLATE_NOOP("Piping", "Modelled"),
    QT_TRANSLATE_NOOP("Piping", "Plain"),
    QT_TRANSLATE_NOOP("Piping", "Table"),
    QT_TRANSLATE_NOOP("Piping", "Rail spacer"),
    QT_TRANSLATE_NOOP("Piping", "Nut bracket"),
    QT_TRANSLATE_NOOP("Piping", "Hydraulic power unit"),
    QT_TRANSLATE_NOOP("Piping", "Motor"),
    QT_TRANSLATE_NOOP("Piping", "Pump displacement"),
    QT_TRANSLATE_NOOP("Piping", "Relief valve setting"),
    QT_TRANSLATE_NOOP("Piping", "Valve size"),
    QT_TRANSLATE_NOOP("Piping", "Stations"),
    QT_TRANSLATE_NOOP("Piping", "Spool"),
    QT_TRANSLATE_NOOP("Piping", "24° cone fitting"),
    QT_TRANSLATE_NOOP("Piping", "Hydraulic hose"),
    QT_TRANSLATE_NOOP("Piping", "Hose"),
    QT_TRANSLATE_NOOP("Piping", "EN 10305-4 - precision steel tube for hydraulics"),
    QT_TRANSLATE_NOOP("Piping", "ISO 8434-1 / DIN 2353 - 24° cone, light (L)"),
    QT_TRANSLATE_NOOP("Piping", "ISO 8434-1 / DIN 2353 - 24° cone, heavy (S)"),
    QT_TRANSLATE_NOOP("Piping", "Hydraulic tube EN 10305-4, 24° cone fittings L"),
    QT_TRANSLATE_NOOP("Piping", "Hydraulic tube EN 10305-4, 24° cone fittings S"),
    QT_TRANSLATE_NOOP("Piping", "EN 853 1SN (one steel braid)"),
    QT_TRANSLATE_NOOP("Piping", "EN 853 2SN (two steel braids)"),
    QT_TRANSLATE_NOOP("Piping", "EN 856 4SP (four spirals)"),
    QT_TRANSLATE_NOOP("Piping", "EN 856 4SH (four spirals, heavy)"),
    QT_TRANSLATE_NOOP("Piping", "Stainless"),
    QT_TRANSLATE_NOOP("Piping", "Enclosure"),
    QT_TRANSLATE_NOOP("Piping", "DIN rail"),
    QT_TRANSLATE_NOOP("Piping", "Wiring duct"),
    QT_TRANSLATE_NOOP("Piping", "Modular device"),
    QT_TRANSLATE_NOOP("Piping", "Door"),
    QT_TRANSLATE_NOOP("Piping", "Rail"),
    QT_TRANSLATE_NOOP("Piping", "Width in modules (17.5 mm)"),
    QT_TRANSLATE_NOOP("Piping", "Wall-mounting"),
    QT_TRANSLATE_NOOP("Piping", "Floor-standing (with plinth)"),
    QT_TRANSLATE_NOOP("Piping", "Closed"),
    QT_TRANSLATE_NOOP("Piping", "None (the inside shown)"),
    QT_TRANSLATE_NOOP("Piping", "TS 35 x 7.5"),
    QT_TRANSLATE_NOOP("Piping", "TS 35 x 15"),
    QT_TRANSLATE_NOOP("Piping", "Circuit breaker 1P"),
    QT_TRANSLATE_NOOP("Piping", "Circuit breaker 2P"),
    QT_TRANSLATE_NOOP("Piping", "Circuit breaker 3P"),
    QT_TRANSLATE_NOOP("Piping", "Circuit breaker 4P"),
    QT_TRANSLATE_NOOP("Piping", "Residual current device 2P"),
    QT_TRANSLATE_NOOP("Piping", "Residual current device 4P"),
    QT_TRANSLATE_NOOP("Piping", "RCBO 1P+N"),
    QT_TRANSLATE_NOOP("Piping", "Surge protective device T1+T2 3P+N"),
    QT_TRANSLATE_NOOP("Piping", "Main switch 3P"),
    QT_TRANSLATE_NOOP("Piping", "Contactor 3P"),
    QT_TRANSLATE_NOOP("Piping", "Motor protection circuit breaker"),
    QT_TRANSLATE_NOOP("Piping", "Interface relay"),
    QT_TRANSLATE_NOOP("Piping", "Power supply 24 V DC"),
    QT_TRANSLATE_NOOP("Piping", "PLC"),
    QT_TRANSLATE_NOOP("Piping", "inovaea module"),
    QT_TRANSLATE_NOOP("Piping", "Terminal 2.5 mm²"),
    QT_TRANSLATE_NOOP("Piping", "Terminal 2.5 mm² N (blue)"),
    QT_TRANSLATE_NOOP("Piping", "Terminal 2.5 mm² PE"),
    QT_TRANSLATE_NOOP("Piping", "End stop"),
    QT_TRANSLATE_NOOP("Piping", "Device"),
    QT_TRANSLATE_NOOP("Piping", "Product"),
    QT_TRANSLATE_NOOP("Piping", "Landings"),
    QT_TRANSLATE_NOOP("Piping", "Stair landings"),
    QT_TRANSLATE_NOOP("Piping", "Every 3 m at most, straight on"),
    QT_TRANSLATE_NOOP("Piping", "Straight on"),
    QT_TRANSLATE_NOOP("Piping", "Turning back"),
    QT_TRANSLATE_NOOP("Piping", "Wind"),
    QT_TRANSLATE_NOOP("Piping", "Wind from"),
    QT_TRANSLATE_NOOP("Piping", "Along X and along Z"),
    QT_TRANSLATE_NOOP("Piping", "Along X"),
    QT_TRANSLATE_NOOP("Piping", "Along Z"),
    QT_TRANSLATE_NOOP("Piping", "Way up"),
    QT_TRANSLATE_NOOP("Piping", "On the side"),
    QT_TRANSLATE_NOOP("Piping", "Stair width"),
    QT_TRANSLATE_NOOP("Piping", "Opening from the side's start"),
    QT_TRANSLATE_NOOP("Piping", "Self-closing gate"),
    QT_TRANSLATE_NOOP("Piping", "In front"),
    QT_TRANSLATE_NOOP("Piping", "At the back"),
    QT_TRANSLATE_NOOP("Piping", "Friction at supports"),
    QT_TRANSLATE_NOOP("Piping", "0.1 (PTFE slide plates)"),
    QT_TRANSLATE_NOOP("Piping", "0.3 (steel on steel)"),
    QT_TRANSLATE_NOOP("Piping", "Silencer at the start"),
    QT_TRANSLATE_NOOP("Piping", "Branch height"),
    QT_TRANSLATE_NOOP("Piping", "Silencer"),
    QT_TRANSLATE_NOOP("Piping", "Duct"),
    QT_TRANSLATE_NOOP("Piping", "Duct fitting"),
    QT_TRANSLATE_NOOP("Piping", "Damper"),
    QT_TRANSLATE_NOOP("Piping", "Air outlet"),
    QT_TRANSLATE_NOOP("Piping", "Duct hanger"),
    QT_TRANSLATE_NOOP("Piping", "Shape"),
    QT_TRANSLATE_NOOP("Piping", "Branch diameter"),
    QT_TRANSLATE_NOOP("Piping", "Small end width"),
    QT_TRANSLATE_NOOP("Piping", "Small end height"),
    QT_TRANSLATE_NOOP("Piping", "Airflow"),
    QT_TRANSLATE_NOOP("Piping", "Outlets on the ends"),
    QT_TRANSLATE_NOOP("Piping", "Dampers"),
    QT_TRANSLATE_NOOP("Piping", "Velocity at most"),
    QT_TRANSLATE_NOOP("Piping", "Hangers"),
    QT_TRANSLATE_NOOP("Piping", "Hanger spacing"),
    QT_TRANSLATE_NOOP("Piping", "HVAC duct (EN 1505 / EN 1506)"),
    QT_TRANSLATE_NOOP("Piping", "Round (spiral, EN 1506)"),
    QT_TRANSLATE_NOOP("Piping", "Rectangular (EN 1505)"),
    QT_TRANSLATE_NOOP("Piping", "Bend"),
    QT_TRANSLATE_NOOP("Piping", "End cap"),
    QT_TRANSLATE_NOOP("Piping", "Volume damper"),
    QT_TRANSLATE_NOOP("Piping", "Volume damper with actuator"),
    QT_TRANSLATE_NOOP("Piping", "Fire damper (EN 15650)"),
    QT_TRANSLATE_NOOP("Piping", "Grille"),
    QT_TRANSLATE_NOOP("Piping", "Square ceiling diffuser"),
    QT_TRANSLATE_NOOP("Piping", "Disc valve"),
    QT_TRANSLATE_NOOP("Piping", "By the duct: diffuser, valve or grille"),
    QT_TRANSLATE_NOOP("Piping", "End caps"),
    QT_TRANSLATE_NOOP("Piping", "On each branch"),
    QT_TRANSLATE_NOOP("Piping", "From the ceiling"),
    QT_TRANSLATE_NOOP("Piping", "Platform"),
    QT_TRANSLATE_NOOP("Piping", "Stair"),
    QT_TRANSLATE_NOOP("Piping", "Fixed ladder"),
    QT_TRANSLATE_NOOP("Piping", "Guard rail"),
    QT_TRANSLATE_NOOP("Piping", "Floor"),
    QT_TRANSLATE_NOOP("Piping", "Frame UPN"),
    QT_TRANSLATE_NOOP("Piping", "Legs to the floor"),
    QT_TRANSLATE_NOOP("Piping", "Guard rail in front"),
    QT_TRANSLATE_NOOP("Piping", "Guard rail at the back"),
    QT_TRANSLATE_NOOP("Piping", "Guard rail on the left"),
    QT_TRANSLATE_NOOP("Piping", "Guard rail on the right"),
    QT_TRANSLATE_NOOP("Piping", "Height to climb"),
    QT_TRANSLATE_NOOP("Piping", "Clear width"),
    QT_TRANSLATE_NOOP("Piping", "Pitch"),
    QT_TRANSLATE_NOOP("Piping", "Stringer UPN"),
    QT_TRANSLATE_NOOP("Piping", "Handrails"),
    QT_TRANSLATE_NOOP("Piping", "Rung pitch"),
    QT_TRANSLATE_NOOP("Piping", "From the wall"),
    QT_TRANSLATE_NOOP("Piping", "Safety cage"),
    QT_TRANSLATE_NOOP("Piping", "Cage from"),
    QT_TRANSLATE_NOOP("Piping", "Handrail height"),
    QT_TRANSLATE_NOOP("Piping", "Toe board"),
    QT_TRANSLATE_NOOP("Piping", "Grating (press-locked 34 x 38)"),
    QT_TRANSLATE_NOOP("Piping", "Chequer plate"),
    QT_TRANSLATE_NOOP("Piping", "Hot-dip galvanized"),
    QT_TRANSLATE_NOOP("Piping", "Painted"),
    QT_TRANSLATE_NOOP("Piping", "Both sides"),
    QT_TRANSLATE_NOOP("Piping", "Left"),
    QT_TRANSLATE_NOOP("Piping", "Right"),
    QT_TRANSLATE_NOOP("Piping", "Automatic above 3 m"),
    QT_TRANSLATE_NOOP("Piping", "Cable tray (EN 61537)"),
    QT_TRANSLATE_NOOP("Piping", "Ceiling trapezes (two rods and a strut)"),
    QT_TRANSLATE_NOOP("Piping", "Wall brackets"),
    QT_TRANSLATE_NOOP("Piping", "Floor stands"),
    QT_TRANSLATE_NOOP("Piping", "Perforated tray"),
    QT_TRANSLATE_NOOP("Piping", "Solid tray (trunking)"),
    QT_TRANSLATE_NOOP("Piping", "Cable ladder"),
    QT_TRANSLATE_NOOP("Piping", "Wire mesh tray"),
    QT_TRANSLATE_NOOP("Piping", "Pre-galvanized (Sendzimir, EN 10346)"),
    QT_TRANSLATE_NOOP("Piping", "Hot-dip galvanized (EN ISO 1461)"),
    QT_TRANSLATE_NOOP("Piping", "Stainless steel 1.4301"),
    QT_TRANSLATE_NOOP("Piping", "Powder coated RAL 7035"),
    QT_TRANSLATE_NOOP("Piping", "Flat bend"),
    QT_TRANSLATE_NOOP("Piping", "Riser bend, inside (up)"),
    QT_TRANSLATE_NOOP("Piping", "Riser bend, outside (down)"),
    QT_TRANSLATE_NOOP("Piping", "Connector (splice plates)"),
    QT_TRANSLATE_NOOP("Piping", "Ceiling trapeze"),
    QT_TRANSLATE_NOOP("Piping", "Wall bracket"),
    QT_TRANSLATE_NOOP("Piping", "Floor stand"),
    QT_TRANSLATE_NOOP("Piping", "Riser wall fixing"),
    QT_TRANSLATE_NOOP("Piping", "Left (along the route)"),
    QT_TRANSLATE_NOOP("Piping", "Right (along the route)"),
    QT_TRANSLATE_NOOP("Piping", "Cable tray"),
    QT_TRANSLATE_NOOP("Piping", "Cable tray fitting"),
    QT_TRANSLATE_NOOP("Piping", "Cable tray support"),
    QT_TRANSLATE_NOOP("Piping", "Tray"),
    QT_TRANSLATE_NOOP("Piping", "Side height"),
    QT_TRANSLATE_NOOP("Piping", "Finish"),
    QT_TRANSLATE_NOOP("Piping", "Cover"),
    QT_TRANSLATE_NOOP("Piping", "Fitting"),
    QT_TRANSLATE_NOOP("Piping", "Branch width"),
    QT_TRANSLATE_NOOP("Piping", "Support"),
    QT_TRANSLATE_NOOP("Piping", "Tray width"),
    QT_TRANSLATE_NOOP("Piping", "Rods to the ceiling"),
    QT_TRANSLATE_NOOP("Piping", "Post to the floor"),
    QT_TRANSLATE_NOOP("Piping", "Support spacing"),
    QT_TRANSLATE_NOOP("Piping", "Wall on the"),
    QT_TRANSLATE_NOOP("Piping", "Fill at most"),
    QT_TRANSLATE_NOOP("Piping", "Volumetric testing of welds"),
    QT_TRANSLATE_NOOP("Piping", "By the code (EN 13480-5 / ASME B31.3)"),
    QT_TRANSLATE_NOOP("Piping", "Add with a valve (thredolet, nipple, ball valve, plug)"),
    QT_TRANSLATE_NOOP("Piping", "Ball valve (female threads)"),
    QT_TRANSLATE_NOOP("Piping", "Spring supports"),
    QT_TRANSLATE_NOOP("Piping", "Spring type"),
    QT_TRANSLATE_NOOP("Piping", "Variability at most"),
    QT_TRANSLATE_NOOP("Piping", "Spring where it moves more than"),
    QT_TRANSLATE_NOOP("Piping", "Spring"),
    QT_TRANSLATE_NOOP("Piping", "Mounting"),
    QT_TRANSLATE_NOOP("Piping", "Travel series"),
    QT_TRANSLATE_NOOP("Piping", "Total travel"),
    QT_TRANSLATE_NOOP("Piping", "Hot load"),
    QT_TRANSLATE_NOOP("Piping", "Cold load"),
    QT_TRANSLATE_NOOP("Piping", "Movement (up +)"),
    QT_TRANSLATE_NOOP("Piping", "Rod length"),
    QT_TRANSLATE_NOOP("Piping", "Height under the pipe"),
    QT_TRANSLATE_NOOP("Piping", "Spring support"),
    QT_TRANSLATE_NOOP("Piping", "Where the pipe moves"),
    QT_TRANSLATE_NOOP("Piping", "Variable"),
    QT_TRANSLATE_NOOP("Piping", "Constant"),
    QT_TRANSLATE_NOOP("Piping", "Variable, constant where it must"),
    QT_TRANSLATE_NOOP("Piping", "S (30 mm)"),
    QT_TRANSLATE_NOOP("Piping", "M (60 mm)"),
    QT_TRANSLATE_NOOP("Piping", "L (120 mm)"),
    QT_TRANSLATE_NOOP("Piping", "Support on the steel below"),
    QT_TRANSLATE_NOOP("Piping", "Riser (two under its clamp)"),
    QT_TRANSLATE_NOOP("Piping", "Hanger (from above)"),
    QT_TRANSLATE_NOOP("Piping", "Variable spring"),
    QT_TRANSLATE_NOOP("Piping", "Constant hanger"),
    QT_TRANSLATE_NOOP("Piping", "Equipment"),
    QT_TRANSLATE_NOOP("Piping", "Size (EN 733)"),
    QT_TRANSLATE_NOOP("Piping", "Diameter"),
    QT_TRANSLATE_NOOP("Piping", "Height (tangent to tangent)"),
    QT_TRANSLATE_NOOP("Piping", "Inlet"),
    QT_TRANSLATE_NOOP("Piping", "Outlet"),
    QT_TRANSLATE_NOOP("Piping", "Side nozzle"),
    QT_TRANSLATE_NOOP("Piping", "Shell"),
    QT_TRANSLATE_NOOP("Piping", "Tube length"),
    QT_TRANSLATE_NOOP("Piping", "Shell nozzles"),
    QT_TRANSLATE_NOOP("Piping", "Tube nozzles"),
    QT_TRANSLATE_NOOP("Piping", "Suction"),
    QT_TRANSLATE_NOOP("Piping", "Discharge"),
    QT_TRANSLATE_NOOP("Piping", "Nozzle flanges"),
    QT_TRANSLATE_NOOP("Piping", "Centrifugal pump (EN 733)"),
    QT_TRANSLATE_NOOP("Piping", "Vertical vessel"),
    QT_TRANSLATE_NOOP("Piping", "Tank"),
    QT_TRANSLATE_NOOP("Piping", "Shell and tube heat exchanger"),
    QT_TRANSLATE_NOOP("Piping", "Compressor"),
    QT_TRANSLATE_NOOP("Piping", "Pipe rack member"),
    QT_TRANSLATE_NOOP("Piping", "Profile"),
    QT_TRANSLATE_NOOP("Piping", "Column"),
    QT_TRANSLATE_NOOP("Piping", "Cross beam"),
    QT_TRANSLATE_NOOP("Piping", "Longitudinal beams"),
    QT_TRANSLATE_NOOP("Piping", "Width"),
    QT_TRANSLATE_NOOP("Piping", "Height"),
    QT_TRANSLATE_NOOP("Piping", "Levels"),
    QT_TRANSLATE_NOOP("Piping", "Level spacing"),
    QT_TRANSLATE_NOOP("Piping", "Bay (most)"),
    QT_TRANSLATE_NOOP("Piping", "Bracing"),
    QT_TRANSLATE_NOOP("Piping", "Base plates"),
    QT_TRANSLATE_NOOP("Piping", "At every level"),
    QT_TRANSLATE_NOOP("Piping", "At the top level"),
    QT_TRANSLATE_NOOP("Piping", "X bracing in the end bays"),
    QT_TRANSLATE_NOOP("Piping", "None"),
    QT_TRANSLATE_NOOP("Piping", "Yes"),
    QT_TRANSLATE_NOOP("Piping", "No"),
    QT_TRANSLATE_NOOP("Piping", "Depth"),
    QT_TRANSLATE_NOOP("Piping", "Thickness"),
    QT_TRANSLATE_NOOP("Piping", "Length"),
    QT_TRANSLATE_NOOP("Piping", "Size"),
    QT_TRANSLATE_NOOP("Piping", "Design pressure"),
    QT_TRANSLATE_NOOP("Piping", "Design code"),
    QT_TRANSLATE_NOOP("Piping", "Corrosion allowance"),
    QT_TRANSLATE_NOOP("Piping", "None (no wall check)"),
    QT_TRANSLATE_NOOP("Piping", "ASME B31.3 (process piping)"),
    QT_TRANSLATE_NOOP("Piping", "EN 13480-3 (industrial piping)"),
    QT_TRANSLATE_NOOP("Piping", "The joint's set with its nuts"),
    QT_TRANSLATE_NOOP("Piping", "One stud (threaded)"),
    QT_TRANSLATE_NOOP("Piping", "the pump's shut-off head does not reach the system's static head: no flow"),
    QT_TRANSLATE_NOOP("Piping", "the pump runs out past its largest flow: the system asks less than its curve gives"),
    QT_TRANSLATE_NOOP("Piping", "the pump runs far from its rated flow (70 - 120 % is good): choose another pump or impeller"),
    QT_TRANSLATE_NOOP("Piping", "NPSH available is less than needed plus 0.5 m: the pump cavitates - raise the tank, lower the pump, shorten or widen the suction line"),
    QT_TRANSLATE_NOOP("Piping", "Medium"),
    QT_TRANSLATE_NOOP("Piping", "Water"),
    QT_TRANSLATE_NOOP("Piping", "Heating water"),
    QT_TRANSLATE_NOOP("Piping", "Steam"),
    QT_TRANSLATE_NOOP("Piping", "Condensate"),
    QT_TRANSLATE_NOOP("Piping", "Compressed air"),
    QT_TRANSLATE_NOOP("Piping", "Gas"),
    QT_TRANSLATE_NOOP("Piping", "Oil"),
    QT_TRANSLATE_NOOP("Piping", "Other"),
    QT_TRANSLATE_NOOP("Piping", "Instrument"),
    QT_TRANSLATE_NOOP("Piping", "Dial"),
    QT_TRANSLATE_NOOP("Piping", "Range"),
    QT_TRANSLATE_NOOP("Piping", "Stem"),
    QT_TRANSLATE_NOOP("Piping", "Magnetic flowmeter"),
    QT_TRANSLATE_NOOP("Piping", "Magnetic flowmeter (ISO 13359)"),
    QT_TRANSLATE_NOOP("Piping", "Dial thermometer in a thermowell"),
    QT_TRANSLATE_NOOP("Piping", "Pressure gauge with gauge valve"),
    QT_TRANSLATE_NOOP("Piping", "Slope"),
    QT_TRANSLATE_NOOP("Piping", "Vents and drains"),
    QT_TRANSLATE_NOOP("Piping", "Add (thredolet and plug)"),
    QT_TRANSLATE_NOOP("Piping", "None (no expansion check)"),
    QT_TRANSLATE_NOOP("Piping", "Anchor (fixed point)"),
    QT_TRANSLATE_NOOP("Piping", "Guide"),
    QT_TRANSLATE_NOOP("Piping", "Expansion joint"),
    QT_TRANSLATE_NOOP("Piping", "Axial travel"),
    QT_TRANSLATE_NOOP("Piping", "Spring rate"),
    QT_TRANSLATE_NOOP("Piping", "Effective area"),
    QT_TRANSLATE_NOOP("Piping", "Service"),
    QT_TRANSLATE_NOOP("Piping", "Insulation thickness"),
    QT_TRANSLATE_NOOP("Piping", "Cladding"),
    QT_TRANSLATE_NOOP("Piping", "Mineral wool"),
    QT_TRANSLATE_NOOP("Piping", "Elastomer (closed cell)"),
    QT_TRANSLATE_NOOP("Piping", "PU foam"),
    QT_TRANSLATE_NOOP("Piping", "Heating, hot water (to 90 °C)"),
    QT_TRANSLATE_NOOP("Piping", "Hot (to 180 °C)"),
    QT_TRANSLATE_NOOP("Piping", "Steam (over 180 °C)"),
    QT_TRANSLATE_NOOP("Piping", "Chilled water"),
    QT_TRANSLATE_NOOP("Piping", "Aluminium sheet"),
    QT_TRANSLATE_NOOP("Piping", "Galvanized sheet"),
    QT_TRANSLATE_NOOP("Piping", "Stainless sheet"),
    QT_TRANSLATE_NOOP("Piping", "By the service and the pipe"),
    QT_TRANSLATE_NOOP("Piping", "Pipe insulation"),
    QT_TRANSLATE_NOOP("Piping", "Pipe outside"),
    QT_TRANSLATE_NOOP("Piping", "Thickness"),
    QT_TRANSLATE_NOOP("Piping", "Bend radius"),
    QT_TRANSLATE_NOOP("Piping", "Path"),
    QT_TRANSLATE_NOOP("Piping", "Tees"),
    QT_TRANSLATE_NOOP("Piping", "Weldolets on the run pipe"),
    QT_TRANSLATE_NOOP("Piping", "Set in (stub-in)"),
    QT_TRANSLATE_NOOP("Piping", "Branch outlet (olet)"),
    QT_TRANSLATE_NOOP("Piping", "Weldolet (butt weld)"),
    QT_TRANSLATE_NOOP("Piping", "Sockolet (socket weld, 3000)"),
    QT_TRANSLATE_NOOP("Piping", "Thredolet (threaded, 3000)"),
    QT_TRANSLATE_NOOP("Piping", "Run pipe"),
    QT_TRANSLATE_NOOP("Piping", "Branch"),
    QT_TRANSLATE_NOOP("Piping", "Holes"),
    QT_TRANSLATE_NOOP("Piping", "Welded elbows"),
    QT_TRANSLATE_NOOP("Piping", "Bent pipe, R = 3 D"),
    QT_TRANSLATE_NOOP("Piping", "Bent pipe, R = 5 D"),
    QT_TRANSLATE_NOOP("Piping", "Bent pipe"),
    QT_TRANSLATE_NOOP("Piping", "Steel, butt welded"),
    QT_TRANSLATE_NOOP("Piping", "PE 100, electrofusion"),
    QT_TRANSLATE_NOOP("Piping", "PVC-U, solvent cement"),
    QT_TRANSLATE_NOOP("Piping", "Steel tube EN 10255, threaded (EN 10242)"),
    QT_TRANSLATE_NOOP("Piping", "Copper EN 1057, press (EN 1254-7)"),
};

}  // namespace

QString MainWindow::pipingText(const std::string& text) {
    return QCoreApplication::translate("Piping", text.c_str());
}

void MainWindow::insertPipingPart(const QString& kindId) {
    namespace piping = ctrl3d::core::piping;
    const piping::PipingKindEntry* entry = piping::findPipingKind(kindId.toStdString());
    if (entry == nullptr) {
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(pipingText(entry->name));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* name = new QLabel(&dialog);
    name->setWordWrap(true);
    QFont bold = name->font();
    bold.setBold(true);
    name->setFont(bold);
    layout->addWidget(name);
    // What the standard asks of it (platforms, stairs, ladders, guard rails).
    auto* checks = new QLabel(&dialog);
    checks->setWordWrap(true);
    checks->hide();
    layout->addWidget(checks);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    // The fields, asked again whenever one changes: a later one's options follow the earlier ones.
    piping::PipingChoice chosen;
    QSettings remembered;
    const QString memory = QStringLiteral("piping/%1/").arg(kindId);
    for (const piping::PipingField& field : piping::pipingFields(entry->kind)) {
        const QString kept = remembered.value(memory + QString::fromStdString(field.id)).toString();
        if (!kept.isEmpty()) {
            chosen[field.id] = kept.toStdString();
        }
    }
    const auto refresh = [&] {
        name->setText(QString::fromStdString(piping::pipingDesignation(entry->kind, chosen)));
        QStringList lines;
        for (const std::string& line : piping::accessChecks(entry->kind, chosen)) lines << QString::fromStdString(line);
        checks->setText(lines.join(QLatin1Char('\n')));
        checks->setVisible(!lines.isEmpty());
    };
    std::function<void()> rebuild;
    rebuild = [&] {
        while (form->rowCount() > 0) {
            form->removeRow(0);
        }
        const auto fields = piping::pipingFields(entry->kind, chosen);
        chosen.clear();
        for (const piping::PipingField& field : fields) {
            chosen[field.id] = field.value;
        }
        for (const piping::PipingField& field : fields) {
            const QString label = pipingText(field.label) + QLatin1Char(':');
            if (field.number) {
                auto* box = new QDoubleSpinBox(&dialog);
                box->setRange(field.low, field.high);
                box->setDecimals(field.unit.empty() ? 0 : 1);
                box->setSuffix(QStringLiteral(" ") + QString::fromStdString(field.unit));
                box->setValue(std::atof(field.value.c_str()));
                form->addRow(label, box);
                const std::string id = field.id;
                connect(box, &QDoubleSpinBox::valueChanged, &dialog, [&chosen, &refresh, id](double value) {
                    chosen[id] = QString::number(value, 'g', 10).toStdString();
                    refresh();
                });
                continue;
            }
            auto* box = new QComboBox(&dialog);
            box->setMaxVisibleItems(20);
            for (const std::string& option : field.options) {
                box->addItem(pipingText(piping::pipingOptionName(field.id, option)), QString::fromStdString(option));
            }
            box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(field.value))));
            form->addRow(label, box);
            const std::string id = field.id;
            connect(box, &QComboBox::currentIndexChanged, &dialog, [&chosen, &rebuild, &dialog, box, id](int) {
                chosen[id] = box->currentData().toString().toStdString();
                QTimer::singleShot(0, &dialog, [&rebuild] { rebuild(); });
            });
        }
        refresh();
    };
    rebuild();
    dialog.resize(520, dialog.sizeHint().height());
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    for (const auto& [id, value] : chosen) {
        remembered.setValue(memory + QString::fromStdString(id), QString::fromStdString(value));
    }
    std::string error;
    const auto part = piping::pipingPart(entry->kind, chosen, &error);
    if (!part) {
        statusBar()->showMessage(tr("The part cannot be made: %1").arg(QString::fromStdString(error)), 7000);
        return;
    }
    // Kept beside a saved assembly, like the toolbox's parts; otherwise in the program's folder.
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (isAssembly() && !m_filePath.isEmpty()) {
        folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    }
    QDir().mkpath(folder);
    QString file = QString::fromStdString(part->name());
    for (const QChar bad : {QLatin1Char('/'), QLatin1Char('\\'), QLatin1Char(':'), QLatin1Char('*'), QLatin1Char('?'),
                            QLatin1Char('"'), QLatin1Char('<'), QLatin1Char('>'), QLatin1Char('|')}) {
        file.replace(bad, QLatin1Char('-'));
    }
    const QString path = QDir(folder).filePath(file + QStringLiteral(".ctrl3d"));
    if (!ctrl3d::io::save(*part, path.toStdString(), error)) {
        QMessageBox::warning(this, pipingText(entry->name), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    if (isAssembly()) {
        insertComponentFiles({path});
        // A platform's way up: its stair or ladder beside it, placed to its opening.
        if (const auto companion = piping::accessCompanion(entry->kind, chosen)) {
            std::string why;
            const auto other = piping::pipingPart(companion->kind, companion->choice, &why);
            QString name = QString::fromStdString(other ? other->name() : std::string());
            for (const QChar bad : {QLatin1Char('/'), QLatin1Char('\\'), QLatin1Char(':'), QLatin1Char('*'), QLatin1Char('?'),
                                    QLatin1Char('"'), QLatin1Char('<'), QLatin1Char('>'), QLatin1Char('|')}) {
                name.replace(bad, QLatin1Char('-'));
            }
            const QString otherPath = QDir(folder).filePath(name + QStringLiteral(".ctrl3d"));
            if (other && ctrl3d::io::save(*other, otherPath.toStdString(), error)) {
                // Where the platform went (the origin, as inserted), and the way up placed by it.
                const ctrl3d::core::Component* platform = m_document.components().empty() ? nullptr : &m_document.components().back();
                ctrl3d::core::Component component;
                component.path = QFileInfo(otherPath).absoluteFilePath().toStdString();
                component.placement = platform != nullptr ? platform->placement * companion->placement : companion->placement;
                if (m_history.execute(m_document, std::make_unique<ctrl3d::core::AddComponentCommand>(std::move(component)))) refreshAll(true);
            }
        }
    } else if (openFile(path)) {
        statusBar()->showMessage(tr("Opened: %1").arg(path), 5000);
    }
}

QWidget* MainWindow::buildTaskPane() {
    auto* pane = new QTabWidget(this);
    pane->setDocumentMode(true);
    // The library: standard parts made to size in groups that fold away,
    // and below them the user's own parts.
    auto* library = new QWidget(pane);
    auto* libraryLayout = new QVBoxLayout(library);
    libraryLayout->setContentsMargins(0, 0, 0, 0);
    libraryLayout->setSpacing(2);
    m_library = new QTreeWidget(library);
    m_library->setHeaderHidden(true);
    m_library->setIconSize(QSize(40, 40));
    m_library->setIndentation(14);
    m_library->setContextMenuPolicy(Qt::CustomContextMenu);
    QSettings folded;
    const auto heading = [&](const QString& text, const QString& key, QTreeWidgetItem* under = nullptr) {
        auto* item = under != nullptr ? new QTreeWidgetItem(under) : new QTreeWidgetItem(m_library);
        item->setText(0, text);
        item->setFlags(Qt::ItemIsEnabled);
        QFont bold = item->font(0);
        bold.setBold(true);
        item->setFont(0, bold);
        item->setData(0, Qt::UserRole, -1);
        item->setData(0, Qt::UserRole + 2, key);  // under which its open or folded state is kept
        return item;
    };
    // Chapters (fasteners, bearings, profiles, drives) hold the groups; a
    // chapter of one group shows its parts directly.
    std::map<int, int> groupsIn;
    {
        int last = -1;
        for (const ctrl3d::core::ToolboxEntry& entry : ctrl3d::core::toolboxKinds()) {
            if (static_cast<int>(entry.group) != last) {
                last = static_cast<int>(entry.group);
                ++groupsIn[static_cast<int>(chapterOf(entry.group))];
            }
        }
    }
    int group = -1, chapter = -1;
    QTreeWidgetItem* parent = nullptr;
    QTreeWidgetItem* chapterItem = nullptr;
    for (const ctrl3d::core::ToolboxEntry& entry : ctrl3d::core::toolboxKinds()) {
        if (static_cast<int>(chapterOf(entry.group)) != chapter) {
            chapter = static_cast<int>(chapterOf(entry.group));
            chapterItem = heading(chapterName(chapterOf(entry.group)), QStringLiteral("chapter%1").arg(chapter));
        }
        if (static_cast<int>(entry.group) != group) {
            group = static_cast<int>(entry.group);
            parent = groupsIn[chapter] > 1 ? heading(toolboxGroupName(entry.group),
                                                     QStringLiteral("group%1").arg(group), chapterItem)
                                           : chapterItem;
        }
        auto* item = new QTreeWidgetItem(parent);
        item->setText(0, toolboxName(entry.kind));
        item->setData(0, Qt::UserRole, static_cast<int>(entry.kind));
        // A small picture of the part in the list, a larger one in the tip.
        const QString picture = QStringLiteral(":/toolbox/%1.png").arg(QString::fromStdString(entry.id));
        if (QFile::exists(picture)) {
            item->setIcon(0, QIcon(picture));
        }
        const QString hint = entry.sketchOnly ? tr("Double click to choose a size: the profile is added to "
                                                   "the part as a sketch, ready to extrude")
                                              : tr("Double click to choose a size and add the part");
        item->setToolTip(0, QFile::exists(picture)
                                ? QStringLiteral("<p><img src=\"%1\" width=\"192\" height=\"192\"></p><p>%2</p>")
                                      .arg(picture, hint.toHtmlEscaped())
                                : hint);
    }
    // Piping: pipes, fittings and flanges made to their standards, chosen field by field.
    {
        QTreeWidgetItem* pipingRoot = heading(tr("Piping"), QStringLiteral("piping"));
        QTreeWidgetItem* trayRoot = nullptr;  // cable trays under their own heading
        QTreeWidgetItem* accessRoot = nullptr;  // steel access too
        QTreeWidgetItem* ductRoot = nullptr;    // and HVAC ducts
        QTreeWidgetItem* panelRoot = nullptr;   // and electrical panels
        QTreeWidgetItem* linearRoot = nullptr;  // and linear motion
        QTreeWidgetItem* sensorRoot = nullptr;  // and sensors
        for (const auto& entry : ctrl3d::core::piping::pipingKinds()) {
            const bool tray = std::string(entry.id).rfind("tray", 0) == 0;
            const bool access = std::string(entry.id).rfind("access", 0) == 0;
            const bool duct = std::string(entry.id).rfind("duct", 0) == 0;
            const bool panel = std::string(entry.id).rfind("panel", 0) == 0;
            const bool linear = std::string(entry.id).rfind("linear", 0) == 0 || std::string(entry.id).rfind("drive", 0) == 0;
            const bool sensor = std::string(entry.id).rfind("sensor", 0) == 0;
            if (linear && linearRoot == nullptr) linearRoot = heading(tr("Drives and linear motion"), QStringLiteral("linear"));
            if (sensor && sensorRoot == nullptr) sensorRoot = heading(tr("Sensors"), QStringLiteral("sensors"));
            if (panel && panelRoot == nullptr) panelRoot = heading(tr("Electrical panels"), QStringLiteral("panels"));
            if (duct && ductRoot == nullptr) ductRoot = heading(tr("HVAC ducts"), QStringLiteral("ducts"));
            if (tray && trayRoot == nullptr) trayRoot = heading(tr("Cable trays"), QStringLiteral("trays"));
            if (access && accessRoot == nullptr) accessRoot = heading(tr("Platforms, stairs and ladders"), QStringLiteral("access"));
            auto* item = new QTreeWidgetItem(tray     ? trayRoot
                                             : access ? accessRoot
                                             : duct   ? ductRoot
                                             : panel  ? panelRoot
                                             : linear ? linearRoot
                                             : sensor ? sensorRoot
                                                      : pipingRoot);
            item->setText(0, pipingText(entry.name));
            item->setData(0, Qt::UserRole, -1);
            item->setData(0, Qt::UserRole + 3, QString::fromStdString(entry.id));
            const QString picture = QStringLiteral(":/toolbox/piping_%1.png").arg(QString::fromStdString(entry.id));
            if (QFile::exists(picture)) {
                item->setIcon(0, QIcon(picture));
            }
            const QString hint = tr("Double click to choose the standard, size, wall and ends and add the part");
            item->setToolTip(0, QFile::exists(picture)
                                    ? QStringLiteral("<p><img src=\"%1\" width=\"192\" height=\"192\"></p><p>%2</p>")
                                          .arg(picture, hint.toHtmlEscaped())
                                    : hint);
        }
    }
    // Gears: worked out and cut in the gear designer.
    {
        QTreeWidgetItem* gears = heading(tr("Gears"), QStringLiteral("gears"));
        const std::pair<QString, QString> kinds[] = {
            {tr("Spur or helical gear"), QStringLiteral("external")},
            {tr("Internal gear (ring)"), QStringLiteral("internal")},
            {tr("Rack"), QStringLiteral("rack")},
            {tr("Gear pair"), QStringLiteral("pair")},
            {tr("Planetary set"), QStringLiteral("planetary")},
        };
        for (const auto& [text, mode] : kinds) {
            auto* item = new QTreeWidgetItem(gears);
            item->setText(0, text);
            item->setIcon(0, Icons::get("gear"));
            item->setData(0, Qt::UserRole, -1);
            item->setData(0, Qt::UserRole + 5, mode);
            item->setToolTip(0, tr("The involute cut by a hob (ISO 21771), profile shift, helix, backlash; the pair rated to "
                                   "ISO 6336. Double click to open the gear designer."));
        }
    }
    // Robots: the ROS-Industrial models compiled in, by maker.
    {
        QFile index(QStringLiteral(":/robots/index.json"));
        if (index.open(QIODevice::ReadOnly)) {
            QTreeWidgetItem* robots = heading(tr("Robots"), QStringLiteral("robots"));
            std::map<QString, QTreeWidgetItem*> makers;
            for (const QJsonValue& v : QJsonDocument::fromJson(index.readAll()).array()) {
                const QJsonObject r = v.toObject();
                const QString maker = r.value(QStringLiteral("maker")).toString();
                if (!makers.count(maker)) makers[maker] = heading(maker, QStringLiteral("robots/") + maker, robots);
                auto* item = new QTreeWidgetItem(makers[maker]);
                item->setText(0, r.value(QStringLiteral("name")).toString());
                item->setData(0, Qt::UserRole, -1);
                item->setData(0, Qt::UserRole + 4, r.value(QStringLiteral("id")).toString());
                const QString picture = QStringLiteral(":/toolbox/robot_%1.png").arg(r.value(QStringLiteral("id")).toString());
                item->setIcon(0, QFile::exists(picture) ? QIcon(picture) : Icons::get("robot-arm"));
                const QString text = tr("%1 %2: payload %3 kg, reach %4 mm. Model from ROS-Industrial (%5). Double click to place it.")
                                         .arg(maker, r.value(QStringLiteral("name")).toString())
                                         .arg(r.value(QStringLiteral("payload")).toDouble())
                                         .arg(r.value(QStringLiteral("reach")).toDouble())
                                         .arg(r.value(QStringLiteral("licence")).toString());
                item->setToolTip(0, QFile::exists(picture) ? QStringLiteral("<p><img src=\"%1\" width=\"192\" height=\"192\"></p><p>%2</p>").arg(picture, text.toHtmlEscaped())
                                                           : text);
            }
        }
    }
    m_ownRoot = heading(tr("My parts"), QStringLiteral("own"));
    refreshOwnLibrary();
    // Chapters and groups open as they were left; the first time the
    // chapters show their groups, folded.
    for (int i = 0; i < m_library->topLevelItemCount(); ++i) {
        QTreeWidgetItem* top = m_library->topLevelItem(i);
        const QString key = QStringLiteral("library/open/") + top->data(0, Qt::UserRole + 2).toString();
        // A chapter of groups shows them; one that lists its parts directly stays folded.
        const bool ofGroups = top == m_ownRoot ||
                              (top->childCount() > 0 && !top->child(0)->data(0, Qt::UserRole + 2).toString().isEmpty());
        top->setExpanded(folded.value(key, ofGroups).toBool());
        for (int k = 0; k < top->childCount(); ++k) {
            const QString below = top->child(k)->data(0, Qt::UserRole + 2).toString();
            if (!below.isEmpty()) {
                top->child(k)->setExpanded(folded.value(QStringLiteral("library/open/") + below, false).toBool());
            }
        }
    }
    const auto remember = [](QTreeWidgetItem* item, bool open) {
        const QString key = item->data(0, Qt::UserRole + 2).toString();
        if (!key.isEmpty()) {
            QSettings().setValue(QStringLiteral("library/open/") + key, open);
        }
    };
    connect(m_library, &QTreeWidget::itemExpanded, this, [remember](QTreeWidgetItem* item) { remember(item, true); });
    connect(m_library, &QTreeWidget::itemCollapsed, this, [remember](QTreeWidgetItem* item) { remember(item, false); });
    connect(m_library, &QTreeWidget::itemClicked, this, [](QTreeWidgetItem* item) {
        // A click anywhere on a heading folds or unfolds it, not just on its arrow.
        if (item->childCount() > 0 && item->data(0, Qt::UserRole).toInt() < 0) {
            item->setExpanded(!item->isExpanded());
        }
    });
    connect(m_library, &QTreeWidget::itemActivated, this, [this](QTreeWidgetItem* item) {
        const QString own = item->data(0, Qt::UserRole + 1).toString();
        const QString piping = item->data(0, Qt::UserRole + 3).toString();
        const QString robot = item->data(0, Qt::UserRole + 4).toString();
        const QString gear = item->data(0, Qt::UserRole + 5).toString();
        if (!gear.isEmpty()) {
            gearDesigner(gear);
        } else if (!robot.isEmpty()) {
            placeRobot(robot);
        } else if (!piping.isEmpty()) {
            insertPipingPart(piping);
        } else if (!own.isEmpty()) {
            useOwnLibraryPart(own);
        } else if (item->data(0, Qt::UserRole).toInt() >= 0) {
            insertToolboxPart(item->data(0, Qt::UserRole).toInt());
        }
    });
    connect(m_library, &QTreeWidget::customContextMenuRequested, this, &MainWindow::showLibraryMenu);
    libraryLayout->addWidget(m_library, 1);
    auto* buttons = new QVBoxLayout;  // one above the other: the panel is narrow
    buttons->setContentsMargins(4, 0, 4, 4);
    buttons->setSpacing(2);
    auto* addFiles = new QPushButton(tr("Add own parts…"), library);
    addFiles->setToolTip(tr("Copies part and solid files into the library, under My parts"));
    connect(addFiles, &QPushButton::clicked, this, [this] { addOwnLibraryParts({}); });
    buttons->addWidget(addFiles);
    auto* addCurrent = new QPushButton(tr("Add current part"), library);
    addCurrent->setToolTip(tr("Copies the part that is open into the library, under My parts"));
    connect(addCurrent, &QPushButton::clicked, this, &MainWindow::addCurrentToLibrary);
    buttons->addWidget(addCurrent);
    libraryLayout->addLayout(buttons);
    pane->addTab(library, tr("Library"));
    for (const QString& title : {tr("Materials"), tr("Appearances")}) {
        auto* list = new QListWidget(pane);
        list->addItem(tr("Empty for now"));
        list->setEnabled(false);
        pane->addTab(list, title);
    }
    return pane;
}

// The user's own library: a folder of the program's data. Its subfolders
// are the categories, the part and solid files in them the parts.
QString MainWindow::ownLibraryFolder() const {
    return QDir(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)).filePath(QStringLiteral("library"));
}

void MainWindow::refreshOwnLibrary() {
    if (m_ownRoot == nullptr) {
        return;
    }
    // Which categories were open, to leave them so.
    QStringList open;
    for (int i = 0; i < m_ownRoot->childCount(); ++i) {
        if (m_ownRoot->child(i)->isExpanded()) {
            open << m_ownRoot->child(i)->text(0);
        }
    }
    qDeleteAll(m_ownRoot->takeChildren());
    const QStringList kinds = {QStringLiteral("*.ctrl3d"), QStringLiteral("*.step"), QStringLiteral("*.stp"),
                               QStringLiteral("*.brep"), QStringLiteral("*.brp")};
    const auto list = [&](const QDir& folder, QTreeWidgetItem* parent) {
        for (const QFileInfo& file : folder.entryInfoList(kinds, QDir::Files, QDir::Name | QDir::IgnoreCase)) {
            auto* item = new QTreeWidgetItem(parent);
            item->setText(0, file.completeBaseName());
            item->setIcon(0, Icons::get(file.suffix().compare(QStringLiteral("ctrl3d"), Qt::CaseInsensitive) == 0
                                            ? "cube" : "file"));
            item->setData(0, Qt::UserRole, -1);
            item->setData(0, Qt::UserRole + 1, file.absoluteFilePath());
            item->setToolTip(0, tr("Double click to add it to the assembly, or to open it") +
                                    QStringLiteral("\n") + QDir::toNativeSeparators(file.absoluteFilePath()));
        }
    };
    const QDir root(ownLibraryFolder());
    for (const QFileInfo& folder : root.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name | QDir::IgnoreCase)) {
        auto* category = new QTreeWidgetItem(m_ownRoot);
        category->setText(0, folder.fileName());
        category->setFlags(Qt::ItemIsEnabled);
        category->setData(0, Qt::UserRole, -1);
        category->setData(0, Qt::UserRole + 3, folder.absoluteFilePath());
        list(QDir(folder.absoluteFilePath()), category);
        category->setExpanded(open.contains(folder.fileName()));
    }
    list(root, m_ownRoot);
    if (m_ownRoot->childCount() == 0) {
        auto* empty = new QTreeWidgetItem(m_ownRoot);
        empty->setText(0, tr("Nothing here yet: add parts with the buttons below"));
        empty->setFlags(Qt::NoItemFlags);
        empty->setData(0, Qt::UserRole, -1);
    }
}

// Copies files into the library; with no files given, asks which.
void MainWindow::addOwnLibraryParts(QStringList files) {
    if (files.isEmpty()) {
        files = QFileDialog::getOpenFileNames(this, tr("Add to library"), {},
                                              tr("Parts and solids (*.ctrl3d *.step *.stp *.brep *.brp)"));
    }
    if (files.isEmpty()) {
        return;
    }
    // Which category: one there is, a new one, or none.
    const QDir root(ownLibraryFolder());
    QStringList categories = {tr("No category")};
    categories << root.entryList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name | QDir::IgnoreCase);
    bool ok = false;
    QString category = QInputDialog::getItem(this, tr("Add to library"),
                                             tr("Category (choose one or type a new name):"), categories, 0, true, &ok)
                           .trimmed();
    if (!ok) {
        return;
    }
    // A name that could not be a folder is made into one that can.
    static const QRegularExpression unfit(QStringLiteral(R"([\\/:*?"<>|]|^\.+$)"));
    category.replace(unfit, QStringLiteral("_"));
    QDir target = root;
    if (!category.isEmpty() && category != tr("No category")) {
        target = QDir(root.filePath(category));
    }
    if (!QDir().mkpath(target.absolutePath())) {
        QMessageBox::warning(this, tr("Add to library"),
                             tr("The file could not be copied:\n%1").arg(QDir::toNativeSeparators(target.absolutePath())));
        return;
    }
    QStringList added;
    for (const QString& file : files) {
        const QFileInfo info(file);
        // Nothing in the library is written over: a second part of the same name gets a number.
        QString name = info.fileName();
        for (int number = 2; target.exists(name); ++number) {
            name = QStringLiteral("%1 (%2).%3").arg(info.completeBaseName()).arg(number).arg(info.suffix());
        }
        if (QFile::copy(file, target.filePath(name))) {
            added << QFileInfo(name).completeBaseName();
        } else {
            QMessageBox::warning(this, tr("Add to library"),
                                 tr("The file could not be copied:\n%1").arg(QDir::toNativeSeparators(file)));
        }
    }
    refreshOwnLibrary();
    m_ownRoot->setExpanded(true);
    for (int i = 0; i < m_ownRoot->childCount(); ++i) {
        if (m_ownRoot->child(i)->text(0) == target.dirName() && target != root) {
            m_ownRoot->child(i)->setExpanded(true);
        }
    }
    if (!added.isEmpty()) {
        statusBar()->showMessage(tr("Added to the library: %1").arg(added.join(QStringLiteral(", "))), 6000);
    }
}

void MainWindow::addCurrentToLibrary() {
    if (isAssembly() || m_filePath.isEmpty() || m_document.modified()) {
        statusBar()->showMessage(tr("Save the part to a file first, then add it to the library. "
                                    "(An assembly cannot be added.)"), 8000);
        return;
    }
    addOwnLibraryParts({m_filePath});
}

// A part of the user's own: into the assembly that is open, or opened.
void MainWindow::useOwnLibraryPart(const QString& path) {
    if (isAssembly()) {
        insertComponentFiles({path});
    } else if (path.endsWith(QStringLiteral(".ctrl3d"), Qt::CaseInsensitive)) {
        if (openFile(path)) {
            statusBar()->showMessage(tr("Opened: %1").arg(path), 5000);
        }
    } else {
        statusBar()->showMessage(tr("A solid file is added to an assembly: open or start an assembly first."), 8000);
    }
}

void MainWindow::showLibraryMenu(const QPoint& position) {
    QTreeWidgetItem* item = m_library->itemAt(position);
    const QString own = item != nullptr ? item->data(0, Qt::UserRole + 1).toString() : QString();
    const QString category = item != nullptr ? item->data(0, Qt::UserRole + 3).toString() : QString();
    QMenu menu(this);
    if (!own.isEmpty()) {
        menu.addAction(tr("Insert or open"), this, [this, own] { useOwnLibraryPart(own); });
        menu.addAction(tr("Remove from library"), this, [this, own] {
            const QString name = QFileInfo(own).completeBaseName();
            if (QMessageBox::question(this, tr("Remove from library"),
                                      tr("Remove %1 from the library? Its file in the library is deleted; this "
                                         "cannot be undone. Assemblies that use it will miss it.").arg(name)) ==
                QMessageBox::Yes) {
                QFile::remove(own);
                refreshOwnLibrary();
            }
        });
        menu.addSeparator();
    } else if (!category.isEmpty() && QDir(category).isEmpty()) {
        menu.addAction(tr("Remove empty category"), this, [this, category] {
            QDir().rmdir(category);
            refreshOwnLibrary();
        });
        menu.addSeparator();
    }
    menu.addAction(tr("Add own parts…"), this, [this] { addOwnLibraryParts({}); });
    menu.addAction(tr("Add current part"), this, &MainWindow::addCurrentToLibrary);
    menu.addAction(tr("Open library folder"), this, [this] {
        QDir().mkpath(ownLibraryFolder());
        QDesktopServices::openUrl(QUrl::fromLocalFile(ownLibraryFolder()));
    });
    menu.addAction(tr("Reload"), this, &MainWindow::refreshOwnLibrary);
    menu.exec(m_library->viewport()->mapToGlobal(position));
}

// Drive sizing: the load on one side, what it asks of the shaft and the
// motors and gearboxes of the library that can give it on the other.
void MainWindow::showDriveSizing() {
    using ctrl3d::core::DriveLoad;
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Drive Sizing"));
    dialog.resize(860, 620);
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* kind = new QComboBox(&dialog);
    kind->addItem(tr("Turning load on the shaft"));
    kind->addItem(tr("Mass on a ball screw"));
    kind->addItem(tr("Mass on a belt or a rack"));
    form->addRow(tr("Load:"), kind);
    const auto spin = [&](double low, double high, double value, int decimals, const QString& unit) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setRange(low, high);
        box->setDecimals(decimals);
        box->setValue(value);
        box->setSuffix(QStringLiteral(" ") + unit);
        return box;
    };
    QDoubleSpinBox* torque = spin(0, 1e5, 1.0, 3, QStringLiteral("N·m"));
    QDoubleSpinBox* inertia = spin(0, 1e7, 10.0, 3, QStringLiteral("kg·cm²"));
    QDoubleSpinBox* speed = spin(0, 1e5, 300.0, 1, tr("rpm"));
    QDoubleSpinBox* mass = spin(0, 1e5, 20.0, 2, QStringLiteral("kg"));
    QDoubleSpinBox* velocity = spin(0, 1e5, 250.0, 1, QStringLiteral("mm/s"));
    QDoubleSpinBox* force = spin(0, 1e6, 0.0, 1, QStringLiteral("N"));
    QDoubleSpinBox* friction = spin(0, 2, 0.1, 2, QString());
    auto* vertical = new QCheckBox(tr("The mass is lifted (vertical axis)"), &dialog);
    QDoubleSpinBox* lead = spin(0.1, 1000, 5.0, 2, QStringLiteral("mm"));
    QDoubleSpinBox* diameter = spin(1, 5000, 30.0, 2, QStringLiteral("mm"));
    QDoubleSpinBox* ramp = spin(0.01, 100, 0.2, 2, QStringLiteral("s"));
    QDoubleSpinBox* safety = spin(1, 10, 1.5, 2, QString());
    form->addRow(tr("Torque to keep it turning:"), torque);
    form->addRow(tr("Inertia of the load:"), inertia);
    form->addRow(tr("Speed:"), speed);
    form->addRow(tr("Mass:"), mass);
    form->addRow(tr("Speed:"), velocity);
    form->addRow(tr("Force against the motion:"), force);
    form->addRow(tr("Friction coefficient of the guide:"), friction);
    form->addRow(vertical);
    form->addRow(tr("Lead of the screw:"), lead);
    form->addRow(tr("Diameter of the pulley or pinion:"), diameter);
    form->addRow(tr("Time to reach the speed:"), ramp);
    form->addRow(tr("Safety factor:"), safety);
    auto* summary = new QLabel(&dialog);
    summary->setWordWrap(true);
    layout->addWidget(summary);
    auto* table = new QTableWidget(&dialog);
    table->setColumnCount(6);
    table->setHorizontalHeaderLabels({tr("Motor"), tr("Gearbox"), tr("Motor torque needed"), tr("Motor loaded to"),
                                      tr("Motor speed"), tr("Inertia ratio")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->verticalHeader()->hide();
    layout->addWidget(table, 1);
    auto* note = new QLabel(tr("A first estimate from typical rated values: a servo motor is held to its rated torque "
                               "and speed, a stepper motor to half its holding torque and 600 rpm. An inertia ratio "
                               "above 10 makes a drive hard to tune. Check the choice against the maker's data."),
                            &dialog);
    note->setWordWrap(true);
    layout->addWidget(note);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);

    const auto work = [=] {
        const int chosen = kind->currentIndex();
        const bool rotary = chosen == 0;
        for (QWidget* row : {static_cast<QWidget*>(torque), static_cast<QWidget*>(inertia), static_cast<QWidget*>(speed)}) {
            form->setRowVisible(row, rotary);
        }
        for (QWidget* row : {static_cast<QWidget*>(mass), static_cast<QWidget*>(velocity), static_cast<QWidget*>(force),
                             static_cast<QWidget*>(friction), static_cast<QWidget*>(vertical)}) {
            form->setRowVisible(row, !rotary);
        }
        form->setRowVisible(lead, chosen == 1);
        form->setRowVisible(diameter, chosen == 2);
        DriveLoad load;
        load.kind = chosen == 0 ? DriveLoad::Kind::Rotary : chosen == 1 ? DriveLoad::Kind::Screw : DriveLoad::Kind::Belt;
        load.torque = torque->value();
        load.inertia = inertia->value() * 1e-4;
        load.speed = speed->value();
        load.mass = mass->value();
        load.velocity = velocity->value();
        load.force = force->value();
        load.friction = friction->value();
        load.vertical = vertical->isChecked();
        load.lead = lead->value();
        load.diameter = diameter->value();
        load.rampSeconds = ramp->value();
        const ctrl3d::core::DriveNeed need = ctrl3d::core::driveNeed(load);
        summary->setText(tr("The load asks of its shaft: %1 N·m at speed, %2 N·m while speeding up, at %3 rpm; "
                            "it has an inertia of %4 kg·cm².")
                             .arg(need.steadyTorque, 0, 'g', 3)
                             .arg(need.peakTorque, 0, 'g', 3)
                             .arg(need.speed, 0, 'f', 0)
                             .arg(need.inertia * 1e4, 0, 'g', 3));
        const std::vector<ctrl3d::core::DriveChoice> choices = ctrl3d::core::driveChoices(need, safety->value());
        table->setRowCount(static_cast<int>(choices.size()));
        for (int row = 0; row < static_cast<int>(choices.size()); ++row) {
            const ctrl3d::core::DriveChoice& choice = choices[static_cast<std::size_t>(row)];
            const QStringList cells = {
                QString::fromStdString(choice.motor),
                choice.gearbox.empty() ? tr("none (direct)") : QString::fromStdString(choice.gearbox),
                QStringLiteral("%1 N·m").arg(choice.motorTorque, 0, 'g', 3),
                QStringLiteral("%1 %").arg(choice.used * 100.0, 0, 'f', 0),
                tr("%1 rpm").arg(choice.motorSpeed, 0, 'f', 0),
                QStringLiteral("%1 : 1").arg(choice.inertiaRatio, 0, 'g', 3)};
            for (int column = 0; column < cells.size(); ++column) {
                table->setItem(row, column, new QTableWidgetItem(cells[column]));
            }
        }
        if (choices.empty()) {
            summary->setText(summary->text() + QStringLiteral("\n") +
                             tr("No motor of the library carries this load with the safety factor asked for."));
        }
    };
    connect(kind, &QComboBox::currentIndexChanged, &dialog, work);
    connect(vertical, &QCheckBox::toggled, &dialog, work);
    for (QDoubleSpinBox* box : {torque, inertia, speed, mass, velocity, force, friction, lead, diameter, ramp, safety}) {
        connect(box, &QDoubleSpinBox::valueChanged, &dialog, work);
    }
    work();
    dialog.exec();
}

void MainWindow::buildMenus() {
    QMenu* file = menuBar()->addMenu(tr("&File"));
    QAction* newAction = makeAction("new-part", "file-plus", tr("&New Part"));
    newAction->setShortcut(QKeySequence::New);
    connect(newAction, &QAction::triggered, this, &MainWindow::newPart);
    file->addAction(newAction);

    QAction* newAssemblyAction = makeAction("new-assembly", "assembly", tr("New &Assembly"));
    connect(newAssemblyAction, &QAction::triggered, this, &MainWindow::newAssembly);
    file->addAction(newAssemblyAction);

    QAction* newDrawingAction = makeAction("new-drawing", "drawing", tr("New &Drawing"),
                                           tr("A drawing of the open part or assembly, or of a file you choose"));
    connect(newDrawingAction, &QAction::triggered, this, &MainWindow::newDrawing);
    file->addAction(newDrawingAction);

    QAction* open = makeAction("open", "folder-open", tr("&Open…"));
    open->setShortcut(QKeySequence::Open);
    connect(open, &QAction::triggered, this, &MainWindow::openDocument);
    file->addAction(open);

    QAction* save = makeAction("save", "device-floppy", tr("&Save"));
    save->setShortcut(QKeySequence::Save);
    connect(save, &QAction::triggered, this, [this] { saveDocument(); });
    file->addAction(save);

    QAction* saveAs = makeAction("save-as", QString(), tr("Save &As…"));
    saveAs->setShortcut(QKeySequence::SaveAs);
    connect(saveAs, &QAction::triggered, this, [this] { saveDocumentAs(); });
    file->addAction(saveAs);
    QAction* properties = makeAction("document-properties", QString(), tr("P&roperties…"),
                                     tr("Part number, description and other properties drawings can write"));
    connect(properties, &QAction::triggered, this, &MainWindow::editProperties);
    file->addAction(properties);
    QAction* asTemplate = makeAction("drawing-save-template", QString(), tr("Save as &Template…"),
                                     tr("The open drawing's sheets, title block and settings as a template for new drawings"));
    connect(asTemplate, &QAction::triggered, this, &MainWindow::saveDrawingTemplate);
    file->addAction(asTemplate);
    file->addSeparator();

    QAction* importAction = makeAction("import-step", "file", tr("&Import STEP…"));
    connect(importAction, &QAction::triggered, this, &MainWindow::importStep);
    file->addAction(importAction);

    QAction* freecad = makeAction("import-freecad-fcstd", "assembly", tr("Import &FreeCAD (.FCStd)…"));
    connect(freecad, &QAction::triggered, this, &MainWindow::importFreeCad);
    file->addAction(freecad);

    QAction* step = makeAction("export-step", "file-export", tr("Export STEP…"));
    connect(step, &QAction::triggered, this, &MainWindow::exportStep);
    file->addAction(step);

    QAction* stl = makeAction("export-stl", "file-export", tr("Export STL for 3D Printing…"));
    connect(stl, &QAction::triggered, this, &MainWindow::exportStl);
    file->addAction(stl);
    QAction* ifc = makeAction("export-ifc", "building-factory-2", tr("Export IFC…"),
                              tr("A building model for designers and structural engineers: bars with their profile, steel and axis, plates, foundations, sheets, gates"));
    connect(ifc, &QAction::triggered, this, &MainWindow::exportIfc);
    QAction* nc = makeAction("export-nc", "file-code", tr("NC Files of Bars and Plates (DSTV)…"),
                             tr("A *.nc1 file of every bar and plate, with its holes, notches and slanted ends, "
                                "for saw and drill lines and plate cutters, and a list of them"));
    connect(nc, &QAction::triggered, this, &MainWindow::exportNc);
    file->addAction(ifc);
    file->addAction(nc);
    file->addAction(m_dxfAction);

    file->addSeparator();
    QAction* closeTab = makeAction("close-document", QString(), tr("&Close Document"));
    closeTab->setShortcut(QKeySequence::Close);
    connect(closeTab, &QAction::triggered, this, [this] { closeDocument(m_current); });
    file->addAction(closeTab);
    QAction* nextTab = makeAction("next-document", QString(), tr("Next Document"));
    nextTab->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Tab));
    connect(nextTab, &QAction::triggered, this, [this] {
        if (m_open.size() > 1) {
            switchTo((m_current + 1) % static_cast<int>(m_open.size()));
        }
    });
    file->addAction(nextTab);
    QAction* quit = makeAction("quit", QString(), tr("&Quit"));
    quit->setShortcut(QKeySequence::Quit);
    connect(quit, &QAction::triggered, this, &QWidget::close);
    file->addAction(quit);

    QMenu* edit = menuBar()->addMenu(tr("&Edit"));
    m_undoAction = makeAction("undo", "arrow-back-up", tr("&Undo"));
    m_undoAction->setShortcut(QKeySequence::Undo);
    connect(m_undoAction, &QAction::triggered, this, &MainWindow::undo);
    edit->addAction(m_undoAction);

    m_redoAction = makeAction("redo", "arrow-forward-up", tr("&Redo"));
    m_redoAction->setShortcut(QKeySequence::Redo);
    connect(m_redoAction, &QAction::triggered, this, &MainWindow::redo);
    edit->addAction(m_redoAction);

    QAction* remove = makeAction("delete", "x", tr("&Delete"));
    remove->setShortcut(QKeySequence::Delete);
    connect(remove, &QAction::triggered, this, &MainWindow::deleteSelected);
    edit->addAction(remove);

    QAction* rebuild = makeAction("rebuild", "refresh", tr("Re&build"));
    rebuild->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_B));
    connect(rebuild, &QAction::triggered, this, [this] { refreshAll(); });
    edit->addAction(rebuild);

    QMenu* tools = menuBar()->addMenu(tr("&Tools"));
    QAction* settings = makeAction("settings", "settings", tr("&Settings…"));
    connect(settings, &QAction::triggered, this, &MainWindow::showSettings);
    tools->addAction(settings);

    QMenu* help = menuBar()->addMenu(tr("&Help"));
    QAction* about = makeAction("about", QString(), tr("&About ctrl3CAD"));
    connect(about, &QAction::triggered, this, [this] {
        QMessageBox::about(this, tr("About ctrl3CAD"),
                           tr("ctrl3CAD %1\n\nGeometry kernel: %2")
                               .arg(QApplication::applicationVersion(),
                                    QString::fromStdString(m_kernel->name())));
    });
    help->addAction(about);
}

// ---------------------------------------------------------------------------
// Settings

void MainWindow::applySettings() {
    Theme::apply(*qApp, m_settings.scheme);
    styleRibbon();
    // The DWG converter chosen, for the export to find.
    if (!m_settings.dwgConverter.isEmpty()) {
        qputenv("CTRL3D_DWG_CONVERTER", m_settings.dwgConverter.toUtf8());
    } else if (m_ownDwgConverter) {
        qunsetenv("CTRL3D_DWG_CONVERTER");
    }
    m_ownDwgConverter = !m_settings.dwgConverter.isEmpty();
    m_viewport->setOptions(m_settings.smoothing, m_settings.gridSnap);
    m_viewport->setNavigation(m_settings);
    m_viewport->setCubeCorner(m_settings.cubeCorner);
    m_viewport->setViewBar(m_settings.viewBar);
    Units::set(m_settings.imperial ? Units::System::Imperial : Units::System::Metric);
    if (m_unitLabel != nullptr) {
        m_unitLabel->setText(Units::suffix());
    }
    applyShortcuts();
    refreshIcons();
}

QString MainWindow::formatMass(double grams) {
    if (grams >= 1e6) {
        return tr("%1 t").arg(grams / 1e6, 0, 'f', 3);
    }
    if (grams >= 1000.0) {
        return tr("%1 kg").arg(grams / 1000.0, 0, 'f', 3);
    }
    return tr("%1 g").arg(grams, 0, 'f', 2);
}

// Material and colour of the part: a material from the library gives the
// part its colour and density; the colour can be overridden.
void MainWindow::showMaterial() {
    if (isAssembly()) {
        statusBar()->showMessage(
            tr("The material is set in the part. Open the component and set it there."), 6000);
        return;
    }
    // With faces selected (Shift adds more) it is those that are coloured.
    const std::vector<int> faces = m_viewport->selectedFaces();
    if (!faces.empty()) {
        QDialog ask(this);
        ask.setWindowTitle(tr("Material and Colour"));
        auto* column = new QVBoxLayout(&ask);
        column->addWidget(new QLabel(tr("Faces selected: %1. What should get a colour?").arg(faces.size()), &ask));
        auto* theFaces = new QPushButton(tr("The selected faces..."), &ask);
        auto* clear = new QPushButton(tr("Take their colour away"), &ask);
        auto* whole = new QPushButton(tr("The whole part..."), &ask);
        auto* cancel = new QPushButton(tr("Cancel"), &ask);
        bool coloured = false;
        for (const int face : faces) {
            coloured = coloured || m_document.faceColors().count(face) != 0;
        }
        clear->setEnabled(coloured);
        QPushButton* clicked = nullptr;
        for (QPushButton* button : {theFaces, clear, whole, cancel}) {
            column->addWidget(button);
            connect(button, &QPushButton::clicked, &ask, [&ask, &clicked, button] {
                clicked = button;
                ask.accept();
            });
        }
        theFaces->setDefault(true);
        ask.exec();
        if (clicked == theFaces) {
            const auto first = m_document.faceColors().find(faces.back());
            const QColor picked = QColorDialog::getColor(
                first != m_document.faceColors().end() ? QColor::fromRgb(first->second) : QColor(0x2F, 0x80, 0xED), this,
                tr("Colour of the selected faces"));
            if (picked.isValid()) {
                execute(std::make_unique<ctrl3d::core::SetFaceColorCommand>(faces, 0xFF000000u | (picked.rgb() & 0xFFFFFFu)));
                m_viewport->clearSelection();  // so that the colour shows, not the selection over it
            }
            return;
        }
        if (clicked == clear) {
            execute(std::make_unique<ctrl3d::core::SetFaceColorCommand>(faces, 0));
            m_viewport->clearSelection();
            return;
        }
        if (clicked != whole) {
            return;
        }
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Material and Colour"));
    auto* form = new QFormLayout(&dialog);

    const ctrl3d::core::Appearance current = m_document.appearance();
    auto* material = new QComboBox(&dialog);
    material->addItem(tr("No material"), QString());
    for (const ctrl3d::core::Material& item : ctrl3d::core::materialLibrary()) {
        material->addItem(QString::fromStdString(item.name), QString::fromStdString(item.id));
    }
    material->setCurrentIndex(
        std::max(0, material->findData(QString::fromStdString(current.material))));
    form->addRow(tr("Material:"), material);

    auto* density = new QLabel(&dialog);
    form->addRow(tr("Density:"), density);
    auto* massLabel = new QLabel(&dialog);
    form->addRow(tr("Mass:"), massLabel);

    // The chosen colour; 0 means the colour of the material.
    auto color = std::make_shared<std::uint32_t>(current.color);
    auto* swatch = new QPushButton(&dialog);
    swatch->setFixedHeight(28);
    auto* byMaterial = new QPushButton(tr("By material"), &dialog);
    auto* colorRow = new QHBoxLayout;
    colorRow->addWidget(swatch, 1);
    colorRow->addWidget(byMaterial);
    form->addRow(tr("Colour:"), colorRow);

    auto* whole = new QCheckBox(tr("Not cut in sections (shaft, pin, key)"), &dialog);
    whole->setToolTip(tr("In a section of an assembly drawing the part is shown whole (ISO 128-50). "
                         "Screws and other parts with an outer thread are left whole anyway."));
    whole->setChecked(current.wholeInSections);
    form->addRow(whole);
    auto* opacity = new QSpinBox(&dialog);
    opacity->setRange(5, 100);
    opacity->setSuffix(QStringLiteral(" %"));
    opacity->setValue(current.opacity);
    opacity->setToolTip(tr("Less than 100 % lets the parts behind it show through (insulation, guards, covers)."));
    form->addRow(tr("Opacity:"), opacity);

    const double volume = m_shape.isNull() ? 0.0 : m_kernel->volume(m_shape);
    const auto chosen = [material, color, whole, opacity] {
        ctrl3d::core::Appearance appearance;
        appearance.material = material->currentData().toString().toStdString();
        appearance.color = *color;
        appearance.wholeInSections = whole->isChecked();
        appearance.opacity = opacity->value();
        return appearance;
    };
    const auto refresh = [=] {
        const ctrl3d::core::Appearance appearance = chosen();
        const double kgPerM3 = ctrl3d::core::densityOf(appearance);
        density->setText(kgPerM3 > 0.0 ? tr("%1 kg/m³").arg(kgPerM3, 0, 'f', 0) : tr("–"));
        massLabel->setText(kgPerM3 > 0.0 && volume > 0.0
                               ? formatMass(ctrl3d::core::massGrams(appearance, volume))
                               : tr("–"));
        const std::uint32_t shown = ctrl3d::core::displayColor(appearance);
        const QColor fill = shown != 0 ? QColor::fromRgb(shown) : QColor(0xC8, 0xC8, 0xC8);
        swatch->setStyleSheet(
            QStringLiteral("background-color: %1; border: 1px solid #808080;").arg(fill.name()));
        swatch->setText(*color != 0 ? tr("custom") : QString());
        byMaterial->setEnabled(*color != 0);
    };
    connect(material, &QComboBox::currentIndexChanged, &dialog, refresh);
    connect(swatch, &QPushButton::clicked, &dialog, [=, &dialog] {
        const std::uint32_t shown = ctrl3d::core::displayColor(chosen());
        const QColor picked = QColorDialog::getColor(
            shown != 0 ? QColor::fromRgb(shown) : QColor(0xC8, 0xC8, 0xC8), &dialog, tr("Part colour"));
        if (picked.isValid()) {
            *color = 0xFF000000u | (picked.rgb() & 0xFFFFFFu);
            refresh();
        }
    });
    connect(byMaterial, &QPushButton::clicked, &dialog, [=] {
        *color = 0;
        refresh();
    });
    refresh();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);

    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const ctrl3d::core::Appearance appearance = chosen();
    if (!(appearance == current)) {
        execute(std::make_unique<ctrl3d::core::SetAppearanceCommand>(appearance));
    }
}

QAction* MainWindow::command(const QString& id) const {
    for (QAction* action : m_commands) {
        if (action->objectName() == id) {
            return action;
        }
    }
    return nullptr;
}

void MainWindow::hideContextBar() {
    if (m_contextBar != nullptr) {
        m_contextBar->hide();
    }
}

// A click in the view brings up the commands that fit what was clicked: a
// face, edges, something in the sketch, a component.
void MainWindow::showContextBar(const QPointF& position) {
    hideContextBar();
    if (!m_settings.contextBar || m_pendingMate.active || m_pendingJoint.active || m_viewport->measuring()) {
        return;
    }
    using Kind = Viewport::Entity::Kind;
    QStringList ids;
    if (m_activeSketch != 0) {
        if (m_viewport->sketchTool() != Viewport::SketchTool::None) {
            return;  // a drawing tool is at work
        }
        const Viewport::Entity first = m_viewport->selectedEntity();
        const Viewport::Entity second = m_viewport->secondEntity();
        const auto count = [&](Kind kind) {
            return (first.kind == kind ? 1 : 0) + (second.kind == kind ? 1 : 0);
        };
        const int lines = count(Kind::Line), round = count(Kind::Circle) + count(Kind::Arc);
        if (lines == 2) {
            ids << "relation-parallel" << "relation-perpendicular" << "relation-equal" << "relation-on-line"
                << "corner-fillet";
        } else if (lines == 1 && round == 1) {
            ids << "relation-tangent";
        } else if (round == 2) {
            ids << "relation-equal" << "relation-concentric";
        } else if (lines == 1) {
            ids << "relation-horizontal" << "relation-vertical" << "smart-dimension" << "construction-line"
                << "offset" << "mirror-sketch" << "delete";
        } else if (round == 1) {
            ids << "smart-dimension" << "offset" << "delete";
        } else if (first.kind == Kind::Dimension) {
            ids << "delete";
        }
    } else if (isAssembly()) {
        if (m_viewport->hasSelectedFace()) {
            ids << "assembly-coincident" << "assembly-distance" << "assembly-concentric"
                << "assembly-tangent"
                << "assembly-parallel" << "assembly-perpendicular" << "assembly-angle" << "assembly-move"
                << "assembly-rotate" << "assembly-hide-show" << "assembly-fixed-free"
                << "assembly-open-component";
        }
    } else if (!m_viewport->selectedEdges().empty()) {
        ids << "fillet" << "chamfer" << "measure";
    } else if (m_viewport->hasSelectedFace()) {
        ids << "sketch" << "hole" << "shell" << "draft" << "reference-plane" << "measure";
    } else if (!selectedFeatures().empty()) {
        const Feature* feature = m_document.find(selectedFeatures().front());
        if (feature != nullptr && feature->sketch) {
            ids << "extrude" << "cut" << "revolve" << "hole" << "rib" << "sketch";
        }
    }
    if (ids.isEmpty()) {
        return;
    }
    if (m_contextBar == nullptr) {
        m_contextBar = new QFrame(m_viewport);
        m_contextBar->setObjectName(QStringLiteral("contextBar"));
        m_contextBar->setFrameShape(QFrame::StyledPanel);
        m_contextBar->setAutoFillBackground(true);
        auto* row = new QHBoxLayout(m_contextBar);
        row->setContentsMargins(3, 3, 3, 3);
        row->setSpacing(1);
    }
    QLayout* row = m_contextBar->layout();
    while (QLayoutItem* item = row->takeAt(0)) {
        delete item->widget();
        delete item;
    }
    for (const QString& id : ids) {
        QAction* action = command(id);
        if (action == nullptr || !action->isEnabled()) {
            continue;
        }
        auto* button = new QToolButton(m_contextBar);
        button->setDefaultAction(action);
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setIconSize(QSize(20, 20));
        button->setAutoRaise(true);
        connect(button, &QToolButton::triggered, this, &MainWindow::hideContextBar);
        row->addWidget(button);
    }
    if (row->count() == 0) {
        return;
    }
    m_contextBar->adjustSize();
    // Up and to the right of the cursor, kept inside the view.
    const QSize size = m_contextBar->sizeHint();
    const int x = std::clamp(static_cast<int>(position.x()) + 14, 4,
                             std::max(4, m_viewport->width() - size.width() - 4));
    const int y = std::clamp(static_cast<int>(position.y()) - size.height() - 14, 4,
                             std::max(4, m_viewport->height() - size.height() - 4));
    m_contextBar->move(x, y);
    m_contextBar->show();
    m_contextBar->raise();
}

// The shortcut every command has: the user's own where there is one, else
// the one it was made with.
void MainWindow::applyShortcuts() {
    for (QAction* action : m_commands) {
        const QString id = action->objectName();
        if (m_standardShortcuts.find(id) == m_standardShortcuts.end()) {
            m_standardShortcuts[id] = action->shortcut();
        }
        const auto changed = m_settings.shortcuts.find(id);
        action->setShortcut(changed != m_settings.shortcuts.end() ? changed->second
                                                                  : m_standardShortcuts[id]);
    }
}

void MainWindow::showSettings() {
    std::vector<CommandInfo> commands;
    for (QAction* action : m_commands) {
        QString title = action->text();
        title.remove(QLatin1Char('&'));
        commands.push_back({action->objectName(), title, action->shortcut(),
                            m_standardShortcuts[action->objectName()]});
    }
    SettingsDialog dialog(m_settings, std::move(commands), this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const Settings chosen = dialog.result();
    const bool remesh = chosen.quality != m_settings.quality;
    const bool language = chosen.language != m_settings.language;
    m_settings = chosen;
    m_settings.save();
    applySettings();
    hideContextBar();
    updateSketchView();  // the base planes may be shown or hidden now
    updateProperties();  // lengths may be shown in another unit now
    m_viewport->update();
    if (remesh) {
        rebuildModel(false);
    }
    if (language) {
        statusBar()->showMessage(tr("The language changes when the program is started again."), 8000);
    }
}

// ---------------------------------------------------------------------------
// Refreshing

// A feature dropped in the tree: moved to stand before the one it was dropped on (onto its
// upper half) or after it (onto its lower half, or below the last one).
bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (m_tree == nullptr || watched != m_tree->viewport() || event->type() != QEvent::Drop) {
        return QMainWindow::eventFilter(watched, event);
    }
    auto* drop = static_cast<QDropEvent*>(event);
    drop->setDropAction(Qt::IgnoreAction);
    drop->accept();
    const auto topOf = [](QTreeWidgetItem* item) {
        while (item != nullptr && item->parent() != nullptr && item->parent()->parent() != nullptr) {
            item = item->parent();
        }
        return item;
    };
    const auto idOf = [](QTreeWidgetItem* item) {
        return item != nullptr ? static_cast<FeatureId>(item->data(0, Qt::UserRole).toULongLong()) : FeatureId{0};
    };
    QTreeWidgetItem* dragged = topOf(m_tree->currentItem());
    const QPoint where = drop->position().toPoint();
    QTreeWidgetItem* target = topOf(m_tree->itemAt(where));
    const FeatureId id = idOf(dragged);
    if (isAssembly() || id == 0 || m_document.find(id) == nullptr || dragged == target) {
        return true;
    }
    FeatureId before = 0;
    if (target != nullptr) {
        const bool lower = where.y() > m_tree->visualItemRect(target).center().y();
        if (!lower) {
            before = idOf(target);
        } else if (target->parent() != nullptr) {
            const int next = target->parent()->indexOfChild(target) + 1;
            before = next < target->parent()->childCount() ? idOf(target->parent()->child(next)) : FeatureId{0};
        }
        if (before == id) {
            return true;
        }
    }
    // Tried on a copy first: a refusal has a reason to show.
    Document probe = m_document;
    std::string why;
    if (!probe.moveFeature(id, before, &why)) {
        statusBar()->showMessage(tr("It cannot be moved there: %1.").arg(QString::fromStdString(why)), 8000);
        return true;
    }
    if (m_history.execute(m_document, std::make_unique<ctrl3d::core::MoveFeatureCommand>(id, before))) {
        refreshAll();
        selectFeature(id, false);
    }
    return true;
}

void MainWindow::editProperties() {
    if (m_document.type() == ctrl3d::core::DocumentType::Drawing) {
        QMessageBox::information(this, tr("Properties"),
                                 tr("A drawing writes the properties of the part or assembly it shows: open that one and set them there."));
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Properties"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* hint = new QLabel(tr("Drawings write a property where a note or a title block field has $PRP:\"Name\". "
                               "Title or Description and Number or Part number fill an empty title and drawing number."),
                            &dialog);
    hint->setWordWrap(true);
    layout->addWidget(hint);
    auto* table = new QTableWidget(0, 2, &dialog);
    table->setHorizontalHeaderLabels({tr("Name"), tr("Value")});
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    const auto addRow = [table](const QString& key, const QString& value) {
        const int row = table->rowCount();
        table->insertRow(row);
        table->setItem(row, 0, new QTableWidgetItem(key));
        table->setItem(row, 1, new QTableWidgetItem(value));
    };
    for (const auto& [key, value] : m_document.properties()) {
        addRow(QString::fromStdString(key), QString::fromStdString(value));
    }
    if (m_document.properties().empty()) {
        // In English, as the title block looks for them.
        addRow(QStringLiteral("Description"), QString());
        addRow(QStringLiteral("Part number"), QString());
    }
    table->setMinimumSize(460, 220);
    layout->addWidget(table);
    auto* row = new QHBoxLayout;
    auto* add = new QPushButton(Icons::get("plus"), tr("Add"), &dialog);
    auto* remove = new QPushButton(Icons::get("trash"), tr("Remove"), &dialog);
    row->addWidget(add);
    row->addWidget(remove);
    row->addStretch();
    layout->addLayout(row);
    connect(add, &QPushButton::clicked, &dialog, [&] {
        addRow(QString(), QString());
        table->editItem(table->item(table->rowCount() - 1, 0));
    });
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        if (table->currentRow() >= 0) {
            table->removeRow(table->currentRow());
        }
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    std::map<std::string, std::string> properties;
    for (int r = 0; r < table->rowCount(); ++r) {
        const QString key = table->item(r, 0) != nullptr ? table->item(r, 0)->text().trimmed().remove(QLatin1Char('"')) : QString();
        const QString value = table->item(r, 1) != nullptr ? table->item(r, 1)->text().trimmed() : QString();
        if (!key.isEmpty() && !value.isEmpty()) {
            properties[key.toStdString()] = value.toStdString();
        }
    }
    if (properties != m_document.properties()) {
        execute(std::make_unique<ctrl3d::core::SetPropertiesCommand>(std::move(properties)));
    }
}

bool MainWindow::execute(std::unique_ptr<ctrl3d::core::Command> command) {
    if (!m_history.execute(m_document, std::move(command))) {
        return false;
    }
    refreshAll();
    return true;
}

void MainWindow::refreshAll(bool fit) {
    if (isDrawing()) {
        m_centre->setCurrentWidget(m_drawingWidget);
        refreshDrawing();
        refreshDrawingTree();
        drawingProperties();
        updateActions();
        updateTitle();
        refreshTimeline();
        return;
    }
    if (m_centre != nullptr) {
        m_centre->setCurrentWidget(m_viewport);
    }
    // The sketch being edited may have been removed by undo.
    if (m_activeSketch != 0 && m_document.find(m_activeSketch) == nullptr) {
        m_activeSketch = 0;
        m_viewport->endSketch();
    }
    refreshTree();
    rebuildModel(fit);
    updateSketchView();
    updateProperties();
    updateActions();
    updateTitle();
    refreshTimeline();
}

// The faces tinted in an assembly: red those of components that collide,
// otherwise in the selection colour those of the components chosen in the tree.
void MainWindow::markFaces() {
    std::vector<ctrl3d::core::ComponentId> chosen;
    for (const ctrl3d::geom::CollisionPair& pair : m_collisionShown) {
        chosen.push_back(pair.a);
        chosen.push_back(pair.b);
    }
    const bool colliding = !chosen.empty();
    if (!colliding) {
        chosen = selectedComponents();
    }
    std::vector<int> faces;
    if (!chosen.empty()) {
        for (std::size_t face = 0; face < m_faceComponent.size(); ++face) {
            if (std::find(chosen.begin(), chosen.end(), m_faceComponent[face]) != chosen.end()) {
                faces.push_back(static_cast<int>(face));
            }
        }
    }
    m_viewport->setMarkColor(colliding ? QColor(0xE0, 0x30, 0x30) : QColor());
    m_viewport->setMarkedFaces(std::move(faces));
}

void MainWindow::showCollisions(std::vector<ctrl3d::geom::CollisionPair> pairs) {
    if (pairs == m_collisionShown) {
        return;
    }
    const bool had = !m_collisionShown.empty();
    m_collisionShown = std::move(pairs);
    markFaces();
    if (m_collisionShown.empty()) {
        if (had) {
            statusBar()->showMessage(tr("No collision."), 3000);
        }
        return;
    }
    const auto nameOf = [&](ctrl3d::core::ComponentId id) {
        const ctrl3d::core::Component* component = m_document.findComponent(id);
        return component != nullptr ? QString::fromStdString(component->name) : tr("?");
    };
    const ctrl3d::geom::CollisionPair& first = m_collisionShown.front();
    statusBar()->showMessage(m_collisionShown.size() == 1
                                 ? tr("Collision: %1 – %2").arg(nameOf(first.a), nameOf(first.b))
                                 : tr("Collision: %1 – %2 and %3 more")
                                       .arg(nameOf(first.a), nameOf(first.b))
                                       .arg(m_collisionShown.size() - 1));
}

void MainWindow::checkCollisions(const std::vector<ctrl3d::core::Component>& now,
                                 const std::vector<ctrl3d::core::Component>& shown, bool everything) {
    (void)shown;  // the view has the components where 'm_jointShown' or the document says
    showCollisions(collisionsAt(now, everything));
}

// The joints between 'from' and 'to' that go as far towards 'to' as can be
// gone without hitting anything: 'to' itself when nothing is hit there, or
// when 'from' already stands in something (then stopping would only trap it).
std::vector<ctrl3d::core::Joint> MainWindow::clearOfCollision(const std::vector<ctrl3d::core::Joint>& from,
                                                              std::vector<ctrl3d::core::Joint> to) {
    if (!m_collisionStop || !m_collisionCheck || from.size() != to.size()) {
        return to;
    }
    const auto hits = [&](const std::vector<ctrl3d::core::Joint>& joints) {
        std::vector<ctrl3d::core::Component> components = m_document.components();
        ctrl3d::core::applyJoints(components, joints);
        return collisionsAt(components);
    };
    if (!hits(from).empty()) {
        return to;
    }
    const auto between = [&](double part) {
        std::vector<ctrl3d::core::Joint> joints = to;
        for (std::size_t i = 0; i < joints.size(); ++i) {
            joints[i].value = from[i].value + (to[i].value - from[i].value) * part;
        }
        return joints;
    };
    // The way there is walked in small steps (about 3 degrees or millimetres),
    // so that a quick move of the hand does not jump over what is in the way.
    double furthest = 0.0;
    for (std::size_t i = 0; i < to.size(); ++i) {
        furthest = std::max(furthest, std::abs(to[i].value - from[i].value));
    }
    const int steps = std::clamp(static_cast<int>(std::ceil(furthest / 3.0)), 1, 40);
    double clear = 0.0, blocked = 1.0;
    std::vector<ctrl3d::geom::CollisionPair> ahead;
    for (int step = 1; step <= steps && ahead.empty(); ++step) {
        ahead = hits(between(static_cast<double>(step) / steps));
        if (ahead.empty()) {
            clear = static_cast<double>(step) / steps;
        } else {
            blocked = static_cast<double>(step) / steps;
        }
    }
    if (ahead.empty()) {
        return to;
    }
    for (int step = 0; step < 6; ++step) {
        const double middle = (clear + blocked) / 2.0;
        (hits(between(middle)).empty() ? clear : blocked) = middle;
    }
    const auto nameOf = [&](ctrl3d::core::ComponentId id) {
        const ctrl3d::core::Component* component = m_document.findComponent(id);
        return component != nullptr ? QString::fromStdString(component->name) : tr("?");
    };
    statusBar()->showMessage(tr("Stopped at a collision: %1 – %2").arg(nameOf(ahead.front().a), nameOf(ahead.front().b)),
                             4000);
    return between(clear);
}

std::vector<ctrl3d::geom::CollisionPair> MainWindow::collisionsAt(const std::vector<ctrl3d::core::Component>& now,
                                                                  bool everything) {
    const std::vector<ctrl3d::core::Component>& shown = m_jointShown.empty() ? m_document.components() : m_jointShown;
    if (!isAssembly() || (!everything && (!m_collisionCheck || m_document.joints().empty()))) {
        return {};
    }
    // Another assembly, or other components in this one: start afresh.
    std::string key;
    for (const ctrl3d::core::Component& component : m_document.components()) {
        key += std::to_string(component.id) + ':' + component.path + (component.hidden ? "-;" : "+;");
    }
    if (key != m_collisionKey) {
        m_collisionKey = std::move(key);
        m_collisions.clear();
    }
    // What a joint moves is checked against everything but the component
    // it turns or slides on: those two are made to fit.
    std::vector<ctrl3d::core::ComponentId> movers;
    std::vector<ctrl3d::geom::CollisionPair> fitted;
    if (!everything) {
        for (const ctrl3d::core::Joint& joint : m_document.joints()) {
            movers.push_back(joint.moving);
            fitted.push_back({joint.base, joint.moving});
            // Coupled joints are gears, or a screw and its nut: they mesh.
            if (const ctrl3d::core::Joint* driver = m_document.findJoint(joint.driver)) {
                fitted.push_back({driver->moving, joint.moving});
            }
        }
        // A delta robot's rods and platform move without joints: in its ball joints they fit.
        for (const auto& robot : ctrl3d::io::robotsOf(m_document)) {
            if (robot.links.size() != 12 || robot.joints.size() != 4) continue;
            const auto& l = robot.links;
            for (std::size_t i = 4; i < 12; ++i) movers.push_back(l[i]);
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t s = 0; s < 2; ++s) {
                    fitted.push_back({l[1 + i], l[4 + 2 * i + s]});
                    fitted.push_back({l[4 + 2 * i + s], l[10]});
                }
            }
            fitted.push_back({l[10], l[11]});
        }
    }
    // The cell's collision map: pairs not to check.
    for (const auto& [a, b] : ctrl3d::io::skippedPairs(m_document)) fitted.push_back({a, b});
    return m_collisions.check(m_viewport->mesh(), m_assemblyParts, shown, now, movers, fitted,
                              m_settings.meshQuality().relativeDeflection);
}

// Evaluate > Interference: every pair of components that run into each other, as they stand.
void MainWindow::showInterference() {
    if (!isAssembly()) {
        statusBar()->showMessage(tr("Interference is checked in an assembly."), 5000);
        return;
    }
    stopJointPlay();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    checkCollisions(m_document.components(), m_document.components(), true);
    QApplication::restoreOverrideCursor();
    if (m_collisionShown.empty()) {
        QMessageBox::information(this, tr("Interference"), tr("No components run into each other."));
        return;
    }
    QStringList lines;
    for (const ctrl3d::geom::CollisionPair& pair : m_collisionShown) {
        const ctrl3d::core::Component* a = m_document.findComponent(pair.a);
        const ctrl3d::core::Component* b = m_document.findComponent(pair.b);
        if (a != nullptr && b != nullptr) {
            lines << tr("%1 – %2").arg(QString::fromStdString(a->name), QString::fromStdString(b->name));
        }
    }
    QMessageBox::information(this, tr("Interference"),
                             tr("Components that run into each other (shown red): %1.\n\n%2\n\nFaces that only touch "
                                "and round faces that fit are not counted.")
                                 .arg(lines.size())
                                 .arg(lines.join(QLatin1Char('\n'))));
}

const std::optional<ctrl3d::geom::FlatSheet>& MainWindow::flatSheet() {
    if (!m_flatSheetKnown) {
        m_flatSheetError.clear();
        m_flatSheet = isAssembly() ? std::nullopt
                                   : ctrl3d::geom::flatSheetOf(*m_kernel, m_document, &m_flatSheetError);
        m_flatSheetKnown = true;
    }
    return m_flatSheet;
}

void MainWindow::rebuildModel(bool fit) {
    m_flatSheetKnown = false;
    if (isAssembly()) {
        if (!m_assemblyBuilder) {
            m_assemblyBuilder = std::make_unique<ctrl3d::geom::AssemblyBuilder>(
                *m_kernel, [](const std::string& path, Document& out, std::string& error) {
                    return ctrl3d::io::load(path, out, error);
                });
            // Meshes of the parts stay on disk, so opening the assembly again is quick.
            const QString cache = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
            if (!cache.isEmpty()) {
                m_assemblyBuilder->setMeshCache(QDir(cache).filePath(QStringLiteral("meshes")).toStdString());
            }
        }
        ctrl3d::geom::AssemblyResult built =
            m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        m_shape = {};
        m_faceComponent = std::move(built.faceComponent);
        m_assemblyParts = std::move(built.parts);
        // The view shows the document again: a joint preview is over.
        m_jointShown.clear();
        m_jointPreview.clear();
        if (m_jointTimer != nullptr) {
            m_jointTimer->stop();
        }
        m_playedJoint = 0;
        if (m_motionTimer != nullptr) {
            m_motionTimer->stop();
        }
        m_motionTime = -1.0;
        m_assemblyVolume = built.volume;
        m_assemblyMass = built.massGrams;
        m_viewport->setMesh(std::move(built.mesh), fit);
        // What the joints carry may stand in something as the document has it.
        checkCollisions(m_document.components(), m_document.components());
        if (!built.errors.empty()) {
            statusBar()->showMessage(
                tr("Assembly: %1").arg(QString::fromStdString(built.errors.front())), 8000);
        }
        return;
    }
    m_faceComponent.clear();
    m_assemblyParts.clear();
    m_collisionShown.clear();
    m_viewport->setMarkColor(QColor());
    // The body after every feature is kept, so that a change builds only
    // from the feature it touched.
    const ctrl3d::geom::BuildResult built = ctrl3d::geom::buildModel(*m_kernel, m_document, 0, &m_buildCache);
    m_shape = built.shape;
    // Sketches tied to the body went with it; the document shows them where
    // the build used them.
    for (const auto& [id, sketch] : built.sketches) {
        m_document.setSketch(id, sketch);
    }
    ctrl3d::geom::Mesh mesh = m_shape.isNull() ? ctrl3d::geom::Mesh{}
                                               : m_kernel->tessellate(m_shape, m_settings.meshQuality());
    // The part's material or colour, on every face that has no colour of its
    // own (imported parts keep theirs).
    {
        // Colours of single faces go with their faces when a change renumbers them.
        std::map<int, std::uint32_t> colours = m_document.faceColors();
        if (ctrl3d::geom::followFaceColors(mesh, m_faceColours, colours)) {
            m_document.setFaceColors(colours);
        }
    }
    // Faces coloured one by one keep their colour over the part's.
    for (const auto& [face, color] : m_document.faceColors()) {
        if (face >= 0 && !mesh.triangleFace.empty() &&
            face <= static_cast<int>(*std::max_element(mesh.triangleFace.begin(), mesh.triangleFace.end()))) {
            if (mesh.faceColor.size() <= static_cast<std::size_t>(face)) {
                mesh.faceColor.resize(static_cast<std::size_t>(face) + 1, 0);
            }
            mesh.faceColor[static_cast<std::size_t>(face)] = color;
        }
    }
    const std::uint32_t partColor = ctrl3d::core::displayColor(m_document.appearance());
    if (partColor != 0 && !mesh.triangleFace.empty()) {
        const std::size_t faces =
            static_cast<std::size_t>(*std::max_element(mesh.triangleFace.begin(),
                                                       mesh.triangleFace.end())) + 1;
        if (mesh.faceColor.size() < faces) {
            mesh.faceColor.resize(faces, 0);
        }
        for (std::uint32_t& color : mesh.faceColor) {
            if (color == 0) {
                color = partColor;
            }
        }
    }
    m_viewport->setMesh(std::move(mesh), fit);
    if (!built.errors.empty()) {
        statusBar()->showMessage(
            tr("Rebuild: %1").arg(QString::fromStdString(built.errors.front())), 8000);
    }
}

void MainWindow::updateSketchView() {
    if (isAssembly()) {
        // No sketches here; the faces of the selected components are tinted.
        m_shownSketches.clear();
        m_viewport->setSketches({}, -1, {});
        m_viewport->setReferencePlanes({});
        m_viewport->setBasePlanesVisible(!m_settings.hidePlanes || m_document.components().empty());
        updateSketchState();
        markFaces();
        return;
    }
    const std::vector<FeatureId> selected = selectedFeatures();
    const auto isSelected = [&](FeatureId id) {
        return std::find(selected.begin(), selected.end(), id) != selected.end();
    };
    // Sketches already used by a feature, and those of the selected features.
    std::vector<FeatureId> consumed;
    std::vector<FeatureId> ofSelected;
    for (const Feature& feature : m_document.features()) {
        for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
            consumed.push_back(id);
            if (isSelected(feature.id)) {
                ofSelected.push_back(id);
            }
        }
    }
    const auto contains = [](const std::vector<FeatureId>& list, FeatureId id) {
        return std::find(list.begin(), list.end(), id) != list.end();
    };

    std::vector<Sketch> sketches;
    std::vector<int> highlighted;
    int active = -1;
    m_shownSketches.clear();
    for (const Feature& feature : m_document.features()) {
        if (!feature.sketch || feature.suppressed) {
            continue;
        }
        const bool isActive = feature.id == m_activeSketch;
        const bool highlight = isSelected(feature.id) || contains(ofSelected, feature.id);
        // Drawn on the flat sheet: not shown on the bent one, where it would hang in the air.
        if (!isActive && feature.params.count(ctrl3d::core::kParamOnFlat) != 0 && !sheetShownFlat()) {
            continue;
        }
        // A sketch that already made a feature stays out of the way until it
        // or its feature is chosen in the tree.
        if (!isActive && !highlight && contains(consumed, feature.id)) {
            continue;
        }
        const int index = static_cast<int>(sketches.size());
        if (isActive) {
            active = index;
        }
        if (highlight) {
            highlighted.push_back(index);
        }
        sketches.push_back(*feature.sketch);
        m_shownSketches.push_back(feature.id);
    }
    // On a sheet shown rolled out flat: the lines it is bent along.
    bool rolledOut = false;
    for (const Feature& feature : m_document.features()) {
        rolledOut = rolledOut || (feature.type == FeatureType::FlatPattern && m_document.isActive(feature.id));
    }
    if (rolledOut && m_activeSketch == 0) {
        const auto& sheet = flatSheet();
        const ctrl3d::core::FlatDrawing* drawing = sheet ? &sheet->drawing : nullptr;
        if (drawing != nullptr && (!drawing->bendLines.empty() || !drawing->forms.empty())) {
            ctrl3d::core::Sketch lines;
            lines.frame = sheet->frame;
            for (const auto& line : drawing->bendLines) {
                lines.lines.push_back({line[0], line[1], true});
            }
            for (const auto& rip : drawing->rips) {
                lines.lines.push_back({rip[0], rip[1], false});  // a cut, drawn solid
            }
            for (const auto& cut : drawing->formCuts) {
                lines.lines.push_back({cut[0], cut[1], false});
            }
            // Where shapes are pressed into the sheet.
            for (const ctrl3d::core::Loop& loop : drawing->forms) {
                const std::vector<ctrl3d::core::Point2> around = ctrl3d::core::outline(loop);
                for (std::size_t i = 0; i < around.size(); ++i) {
                    lines.lines.push_back({around[i], around[(i + 1) % around.size()], true});
                }
            }
            sketches.push_back(std::move(lines));  // not a feature: it cannot be picked
        }
    }
    m_viewport->setSketches(std::move(sketches), active, std::move(highlighted));
    std::vector<ctrl3d::core::SketchFrame> planes;
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::Plane && !feature.params.empty() && !feature.suppressed) {
            if (const auto frame = ctrl3d::core::planeFrameOf(feature)) {
                planes.push_back(*frame);
            }
        }
    }
    m_viewport->setReferencePlanes(std::move(planes));
    // The base planes step aside once there is something to look at, and
    // come back while one of them is chosen in the tree.
    bool started = !m_shape.isNull();
    bool planeChosen = false;
    for (const Feature& feature : m_document.features()) {
        started = started || (feature.sketch && !feature.sketch->empty());
        planeChosen = planeChosen || (feature.type == FeatureType::Plane && isSelected(feature.id));
    }
    m_viewport->setBasePlanesVisible(!m_settings.hidePlanes || !started || planeChosen);
    m_viewport->setMarkedFaces(facesOfSelection());
    updateSketchState();
}

// Faces of the body that the selected extrudes and cuts made: the faces that
// lie on the swept profile of their sketches.
std::vector<int> MainWindow::facesOfSelection() const {
    std::vector<int> faces;
    const ctrl3d::geom::Mesh& mesh = m_viewport->mesh();
    const std::size_t triangles = mesh.indices.size() / 3;
    if (m_activeSketch != 0 || triangles == 0 || triangles > 300000) {
        return faces;
    }
    const double tolerance = 0.02;
    for (const FeatureId id : selectedFeatures()) {
        const Feature* feature = m_document.find(id);
        if (feature == nullptr || feature->suppressed) {
            continue;
        }
        if (feature->type == FeatureType::Fillet || feature->type == FeatureType::Chamfer) {
            // The faces a fillet or chamfer made hug the edges it was put on.
            // Those edges are of the body as it was before the feature, so
            // that body is built once more, without it and what follows.
            const bool fillet = feature->type == FeatureType::Fillet;
            const double size = paramOr(*feature, fillet ? ctrl3d::geom::kParamRadius
                                                         : ctrl3d::geom::kParamDistance, 0.0);
            Document before = m_document;
            bool later = false;
            for (const Feature& each : m_document.features()) {
                later = later || each.id == id;
                if (later) {
                    before.setSuppressed(each.id, true);
                }
            }
            const ctrl3d::geom::BuildResult built = ctrl3d::geom::buildModel(*m_kernel, before);
            if (built.shape.isNull() || size <= 0.0) {
                continue;
            }
            const ctrl3d::geom::Mesh old = m_kernel->tessellate(built.shape);
            std::vector<std::array<double, 6>> segments;
            const auto addEdge = [&](std::size_t edge) {
                const std::vector<float>& line = old.edges[edge];
                for (std::size_t i = 0; i + 5 < line.size(); i += 3) {
                    segments.push_back({line[i], line[i + 1], line[i + 2], line[i + 3], line[i + 4],
                                        line[i + 5]});
                }
            };
            if (feature->edges.empty()) {
                for (std::size_t edge = 0; edge < old.edges.size(); ++edge) {
                    addEdge(edge);
                }
            } else {
                for (const int edge : feature->edges) {
                    if (edge >= 0 && edge < static_cast<int>(old.edges.size())) {
                        addEdge(static_cast<std::size_t>(edge));
                    }
                }
            }
            if (segments.empty() || segments.size() * mesh.positions.size() > 300000000) {
                continue;
            }
            // A rounded corner reaches about its radius from the edge; half
            // as much again covers corners that are not square.
            const double reach = size * 1.5 + tolerance;
            const auto nearEdge = [&](const double p[3]) {
                for (const std::array<double, 6>& s : segments) {
                    const double d[3] = {s[3] - s[0], s[4] - s[1], s[5] - s[2]};
                    const double w[3] = {p[0] - s[0], p[1] - s[1], p[2] - s[2]};
                    const double length2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                    const double t = length2 < 1e-18 ? 0.0
                                     : std::clamp((w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) / length2,
                                                  0.0, 1.0);
                    const double gap[3] = {w[0] - d[0] * t, w[1] - d[1] * t, w[2] - d[2] * t};
                    if (gap[0] * gap[0] + gap[1] * gap[1] + gap[2] * gap[2] <= reach * reach) {
                        return true;
                    }
                }
                return false;
            };
            std::vector<signed char> state;  // per face: 0 unseen, 1 fits, -1 does not
            for (std::size_t t = 0; t < triangles && t < mesh.triangleFace.size(); ++t) {
                const std::size_t face = mesh.triangleFace[t];
                if (face >= state.size()) {
                    state.resize(face + 1, 0);
                }
                if (state[face] < 0) {
                    continue;
                }
                bool fits = true;
                for (int corner = 0; corner < 3 && fits; ++corner) {
                    const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + corner]) * 3;
                    if (v + 2 >= mesh.positions.size()) {
                        fits = false;
                        break;
                    }
                    const double p[3] = {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
                    fits = nearEdge(p);
                }
                state[face] = fits ? 1 : -1;
            }
            for (std::size_t face = 0; face < state.size(); ++face) {
                if (state[face] > 0 &&
                    std::find(faces.begin(), faces.end(), static_cast<int>(face)) == faces.end()) {
                    faces.push_back(static_cast<int>(face));
                }
            }
            continue;
        }
        if (feature->type != FeatureType::Extrude && feature->type != FeatureType::Cut) {
            continue;
        }
        const bool isCut = feature->type == FeatureType::Cut;
        const auto value = [&](const char* key) {
            const auto it = feature->params.find(key);
            return it == feature->params.end() ? 0.0 : it->second;
        };
        const double depth = value(ctrl3d::geom::kParamDepth);
        const bool flip = value(ctrl3d::geom::kParamFlip) != 0.0;
        const bool through = isCut && value(ctrl3d::geom::kParamThrough) != 0.0;

        for (const FeatureId sketchId : ctrl3d::geom::sketchesOf(*feature)) {
            const Feature* sketchFeature = m_document.find(sketchId);
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                continue;
            }
            const Sketch& sketch = *sketchFeature->sketch;
            const std::vector<ctrl3d::core::Profile> profiles = ctrl3d::core::findProfiles(sketch);
            if (profiles.empty()) {
                continue;
            }
            const ctrl3d::core::SketchFrame frame = ctrl3d::core::frameOf(sketch);
            // Heights the feature spans above the sketch plane.
            double low = -depth, high = depth;
            if (!isCut) {
                const double outward = sketch.flipped ? -1.0 : 1.0;
                const double end = (flip ? -outward : outward) * depth;
                low = std::min(0.0, end);
                high = std::max(0.0, end);
            }

            // A face belongs when every one of its vertices lies on the swept
            // boundary, or on an end cap inside the profile.
            std::vector<signed char> state;  // per face: 0 unseen, 1 fits, -1 does not
            for (std::size_t t = 0; t < triangles && t < mesh.triangleFace.size(); ++t) {
                const std::size_t face = mesh.triangleFace[t];
                if (face >= state.size()) {
                    state.resize(face + 1, 0);
                }
                if (state[face] < 0) {
                    continue;
                }
                bool fits = true;
                for (int corner = 0; corner < 3 && fits; ++corner) {
                    const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + corner]) * 3;
                    if (v + 2 >= mesh.positions.size()) {
                        fits = false;
                        break;
                    }
                    const std::array<double, 3> p = {mesh.positions[v], mesh.positions[v + 1],
                                                     mesh.positions[v + 2]};
                    const ctrl3d::core::Point2 uv = frame.project(p);
                    const double height = frame.height(p);
                    if (!through && (height < low - tolerance || height > high + tolerance)) {
                        fits = false;
                        break;
                    }
                    const bool onCap = !through && (std::abs(height - low) <= tolerance ||
                                                    std::abs(height - high) <= tolerance);
                    bool onProfile = false;
                    for (const ctrl3d::core::Profile& profile : profiles) {
                        if (ctrl3d::core::boundaryDistance(profile, uv) <= tolerance ||
                            (onCap && ctrl3d::core::insideProfile(profile, uv))) {
                            onProfile = true;
                            break;
                        }
                    }
                    fits = onProfile;
                }
                state[face] = fits ? 1 : -1;
            }
            for (std::size_t face = 0; face < state.size(); ++face) {
                if (state[face] > 0 &&
                    std::find(faces.begin(), faces.end(), static_cast<int>(face)) == faces.end()) {
                    faces.push_back(static_cast<int>(face));
                }
            }
        }
    }
    return faces;
}

void MainWindow::updateActions() {
    const bool sketching = m_activeSketch != 0;
    m_sketchAction->setChecked(sketching);
    m_sketchAction->setText(sketching ? tr("Finish Sketch") : tr("Sketch"));
    const Viewport::SketchTool tool = m_viewport->sketchTool();
    m_selectAction->setChecked(sketching && tool == Viewport::SketchTool::None);
    m_lineAction->setChecked(sketching && tool == Viewport::SketchTool::Line);
    m_rectangleAction->setChecked(sketching && tool == Viewport::SketchTool::Rectangle);
    m_circleAction->setChecked(sketching && tool == Viewport::SketchTool::Circle);
    m_arcAction->setChecked(sketching && tool == Viewport::SketchTool::Arc);
    m_trimAction->setChecked(sketching && tool == Viewport::SketchTool::Trim);
    m_slotAction->setChecked(sketching && tool == Viewport::SketchTool::Slot);
    m_dimensionAction->setChecked((sketching && tool == Viewport::SketchTool::Dimension) ||
                                  (!sketching && m_viewport->measuring()));
    updateConfirm();
    m_undoAction->setEnabled(m_history.canUndo());
    m_redoAction->setEnabled(m_history.canRedo());

    // Part tools for parts, assembly tools for assemblies, the Drawing tab for drawings only.
    const bool assembly = isAssembly();
    if (m_drawingTab >= 0) {
        const bool drawing = isDrawing();
        if (drawing) {
            m_ribbon->setTabEnabled(m_drawingTab, true);
            m_ribbon->setCurrentIndex(m_drawingTab);
            for (QAction* action : m_drawingActions) {
                action->setEnabled(true);
            }
        }
        for (int tab = 0; tab < m_ribbon->count(); ++tab) {
            if (tab != m_drawingTab) {
                m_ribbon->setTabEnabled(tab, !drawing);
            }
        }
        if (drawing) {
            return;
        }
        for (QAction* action : m_drawingActions) {
            action->setEnabled(drawing);
        }
        m_ribbon->setTabEnabled(m_drawingTab, true);
    }
    if (m_assemblyTab >= 0) {
        // The tabs to go to are enabled first and the view moved there, and
        // only then are the others disabled: a tab widget whose current tab
        // is disabled picks the next enabled one by itself, which would be
        // the wrong one.
        const int current = m_ribbon->currentIndex();
        if (assembly) {
            m_ribbon->setTabEnabled(m_assemblyTab, true);
            if (current == m_featuresTab || current == m_sketchTab) {
                m_ribbon->setCurrentIndex(m_assemblyTab);
            }
        } else {
            m_ribbon->setTabEnabled(m_featuresTab, true);
            m_ribbon->setTabEnabled(m_sketchTab, true);
            if (current == m_assemblyTab) {
                m_ribbon->setCurrentIndex(m_featuresTab);
            }
        }
        m_ribbon->setTabEnabled(m_featuresTab, !assembly);
        m_ribbon->setTabEnabled(m_sketchTab, !assembly);
        m_ribbon->setTabEnabled(m_assemblyTab, assembly);
        if (!assembly && m_ribbon->currentIndex() == m_motionTab) {
            m_ribbon->setCurrentIndex(m_featuresTab);
        }
        m_ribbon->setTabEnabled(m_motionTab, assembly);
        for (const int tab : m_assemblyOnlyTabs) {
            if (!assembly && m_ribbon->currentIndex() == tab) m_ribbon->setCurrentIndex(m_featuresTab);
            m_ribbon->setTabEnabled(tab, assembly);
        }
    }
}

QString MainWindow::displayName(const Feature& feature) const {
    // The core keeps English names; they are translated for display here.
    if (feature.name == "Front Plane") return tr("Front Plane");
    if (feature.name == "Top Plane") return tr("Top Plane");
    if (feature.name == "Right Plane") return tr("Right Plane");
    if (feature.name == "Origin") return tr("Origin");

    const QString name = QString::fromStdString(feature.name);
    const struct {
        const char* english;
        QString local;
    } automatic[] = {{"Sketch", tr("Sketch")},     {"Extrude", tr("Extrude")},
                     {"Cut", tr("Cut")},    {"Revolve", tr("Revolve")},
                     {"Fillet", tr("Fillet")}, {"Chamfer", tr("Chamfer")},
                     {"Plane", tr("Plane")},     {"Import", tr("Import")},
                     {"LinearPattern", tr("Linear Pattern")},
                     {"CircularPattern", tr("Circular Pattern")},
                     {"Mirror", tr("Mirror")},
                     {"Shell", tr("Shell")},
                     {"Hole", tr("Hole")},
                     {"Sweep", tr("Sweep")},
                     {"Draft", tr("Draft")},
                     {"Rib", tr("Rib")},
                     {"BaseFlange", tr("Base Flange")},
                     {"EdgeFlange", tr("Edge Flange")},
                     {"Hem", tr("Hem")},
                     {"SketchedBend", tr("Sketched Bend")},
                     {"Form", tr("Form")},
                     {"Louver", tr("Louver")},
                     {"Bridge", tr("Bridge")},
                     {"FlatPattern", tr("Flat Pattern")},
                     {"StructuralMember", tr("Structural Member")},
                     {"EndCap", tr("End Cap")},
                     {"Gusset", tr("Gusset")},
                     {"Thread", tr("Thread")},
                     {"Loft", tr("Loft")}};
    for (const auto& item : automatic) {
        const QString prefix = QString::fromLatin1(item.english);
        bool isNumber = false;
        const int number = name.mid(prefix.size()).toInt(&isNumber);
        if (name.startsWith(prefix) && isNumber) {
            return item.local + QString::number(number);
        }
    }
    return name;
}

void MainWindow::refreshTree() {
    if (isAssembly()) {
        refreshComponentTree();
        return;
    }
    const std::vector<FeatureId> previous = selectedFeatures();
    m_refreshing = true;
    m_tree->clear();
    m_items.clear();

    auto* root = new QTreeWidgetItem(m_tree);
    root->setText(0, QString::fromStdString(m_document.name()));
    root->setIcon(0, Icons::get("cube"));
    root->setFlags(root->flags() & ~Qt::ItemIsSelectable);

    // A sketch used by a feature is shown under that feature, as its child.
    std::map<FeatureId, FeatureId> consumer;
    for (const Feature& feature : m_document.features()) {
        for (const FeatureId sketch : ctrl3d::geom::sketchesOf(feature)) {
            consumer.emplace(sketch, feature.id);
        }
    }

    const bool flatNow = sheetShownFlat();
    const auto fill = [&](QTreeWidgetItem* item, const Feature& feature) {
        QString text = displayName(feature);
        if (feature.id == m_activeSketch) {
            text += tr(" (being edited)");
        }
        item->setText(0, text);
        item->setData(0, Qt::UserRole, QVariant::fromValue<qulonglong>(feature.id));
        switch (feature.type) {
            case FeatureType::Plane:   item->setIcon(0, Icons::forTree("stack-2")); break;
            case FeatureType::Origin:  item->setIcon(0, Icons::forTree("focus-centered")); break;
            case FeatureType::Sketch:  item->setIcon(0, Icons::forTree("pencil")); break;
            case FeatureType::Extrude: item->setIcon(0, Icons::forTree("arrow-bar-up")); break;
            case FeatureType::Cut:     item->setIcon(0, Icons::forTree("cut")); break;
            case FeatureType::Revolve: item->setIcon(0, Icons::forTree("rotate-360")); break;
            case FeatureType::LinearPattern:   item->setIcon(0, Icons::forTree("layout-grid")); break;
            case FeatureType::CircularPattern: item->setIcon(0, Icons::forTree("circular-pattern")); break;
            case FeatureType::Mirror:  item->setIcon(0, Icons::forTree("flip-vertical")); break;
            case FeatureType::Shell:   item->setIcon(0, Icons::forTree("box")); break;
            case FeatureType::Hole:    item->setIcon(0, Icons::forTree("hole")); break;
            case FeatureType::Draft:   item->setIcon(0, Icons::forTree("draft")); break;
            case FeatureType::Rib:     item->setIcon(0, Icons::forTree("rib")); break;
            case FeatureType::BaseFlange:  item->setIcon(0, Icons::forTree("base-flange")); break;
            case FeatureType::EdgeFlange:  item->setIcon(0, Icons::forTree("edge-flange")); break;
            case FeatureType::SketchedBend: item->setIcon(0, Icons::forTree("sketched-bend")); break;
            case FeatureType::Form: item->setIcon(0, Icons::forTree("form")); break;
            case FeatureType::FlatPattern: item->setIcon(0, Icons::forTree("flat-pattern")); break;
            case FeatureType::StructuralMember: item->setIcon(0, Icons::forTree("structural-member")); break;
            case FeatureType::EndCap: item->setIcon(0, Icons::forTree("end-cap")); break;
            case FeatureType::Gusset: item->setIcon(0, Icons::forTree("gusset")); break;
            case FeatureType::Thread:  item->setIcon(0, Icons::forTree("thread")); break;
            case FeatureType::Gear:    item->setIcon(0, Icons::forTree("gear")); break;
            case FeatureType::Sweep:   item->setIcon(0, Icons::forTree("sweep")); break;
            case FeatureType::Loft:    item->setIcon(0, Icons::forTree("loft")); break;
            case FeatureType::Fillet:  item->setIcon(0, Icons::forTree("circle-dashed")); break;
            case FeatureType::Chamfer: item->setIcon(0, Icons::forTree("square-rounded")); break;
            case FeatureType::Import:  item->setIcon(0, Icons::forTree("file")); break;
            default:                   item->setIcon(0, Icons::forTree("box")); break;
        }
        if (feature.suppressed || !m_document.isActive(feature.id)) {
            QFont font = item->font(0);
            font.setStrikeOut(feature.suppressed);
            item->setFont(0, font);
            item->setForeground(0, Theme::disabled());
        } else if (feature.params.count(ctrl3d::core::kParamOnFlat) != 0 && feature.type != FeatureType::Cut &&
                   feature.type != FeatureType::LinearPattern && feature.type != FeatureType::CircularPattern &&
                   feature.type != FeatureType::Mirror) {
            // (A cut made on the flat sheet is made in the bent part too.)
            item->setToolTip(0, tr("Made on the flat sheet: it is there only while the sheet is shown flat."));
            if (!flatNow) {
                item->setForeground(0, Theme::disabled());
            }
        }
        m_items[feature.id] = item;
    };

    for (const Feature& feature : m_document.features()) {
        if (consumer.count(feature.id) != 0) {
            continue;  // added below, under its feature
        }
        auto* item = new QTreeWidgetItem(root);
        fill(item, feature);
        for (const FeatureId sketchId : ctrl3d::geom::sketchesOf(feature)) {
            const Feature* sketch = m_document.find(sketchId);
            if (sketch != nullptr && consumer[sketchId] == feature.id) {
                fill(new QTreeWidgetItem(item), *sketch);
            }
        }
        item->setExpanded(true);
    }
    root->setExpanded(true);

    for (const FeatureId id : previous) {
        const auto it = m_items.find(id);
        if (it != m_items.end()) {
            it->second->setSelected(true);
        }
    }
    m_refreshing = false;
}

void MainWindow::refreshIcons() {
    for (const IconAction& entry : m_iconActions) {
        entry.action->setIcon(Icons::get(entry.icon));
    }
    if (m_timelinePanel != nullptr) {
        for (QToolButton* button : m_timelinePanel->findChildren<QToolButton*>()) button->setIcon(Icons::get(button->property("iconName").toString()));
        if (m_motionTime >= 0.0) m_timelinePlay->setIcon(Icons::get("player-pause"));
    }
    m_viewport->refreshIcons();
    if (m_tree != nullptr && m_tree->topLevelItemCount() > 0) {
        refreshTree();
    }
}

void MainWindow::updateTitle() {
    const QString name = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                              : QFileInfo(m_filePath).fileName();
    const QString mark = m_document.modified() ? QStringLiteral(" *") : QString();
    setWindowTitle(QStringLiteral("%1%2 - ctrl3CAD").arg(name, mark));
    if (m_tabs != nullptr && m_current < m_tabs->count()) {
        m_tabs->setTabText(m_current, name + mark);
        m_tabs->setTabToolTip(m_current, m_filePath);
    }
}

std::vector<FeatureId> MainWindow::selectedFeatures() const {
    std::vector<FeatureId> ids;
    if (m_tree == nullptr) {
        return ids;
    }
    for (const QTreeWidgetItem* item : m_tree->selectedItems()) {
        if (item->data(0, Qt::UserRole).isValid()) {
            ids.push_back(static_cast<FeatureId>(item->data(0, Qt::UserRole).toULongLong()));
        }
    }
    return ids;
}

FeatureId MainWindow::selectedFeature() const {
    const std::vector<FeatureId> ids = selectedFeatures();
    return ids.size() == 1 ? ids.front() : 0;
}

void MainWindow::selectFeature(FeatureId id, bool add) {
    const auto it = m_items.find(id);
    if (it == m_items.end()) {
        return;
    }
    if (!add) {
        m_tree->clearSelection();
        it->second->setSelected(true);
    } else {
        it->second->setSelected(!it->second->isSelected());
    }
    m_tree->scrollToItem(it->second);
}

// ---------------------------------------------------------------------------
// Properties panel

void MainWindow::updateProperties() {
    // Once the rows are in: the panel is as tall as they need, up to two thirds of the column.
    QTimer::singleShot(0, this, [this] {
        if (m_leftSplitter == nullptr || m_properties == nullptr || m_properties->parentWidget() == nullptr) {
            return;
        }
        const QList<int> sizes = m_leftSplitter->sizes();
        if (sizes.size() != 2) {
            return;
        }
        const int total = sizes[0] + sizes[1];
        // A row is a label above its field in this narrow column: some thirty-six pixels each on average.
        const int wanted = 56 + m_properties->rowCount() * 36;
        const int panel = std::clamp(wanted, 110, std::max(110, total * 2 / 3));
        m_leftSplitter->setSizes({total - panel, panel});
    });
    // Old rows go away after the current event: one of them may be the
    // widget whose signal led here.
    while (QLayoutItem* item = m_properties->takeAt(0)) {
        if (QWidget* widget = item->widget()) {
            widget->hide();
            widget->deleteLater();
        }
        delete item;
    }
    QWidget* parent = m_properties->parentWidget();
    const auto note = [&](const QString& text) {
        auto* label = new QLabel(text, parent);
        label->setWordWrap(true);
        // A wrapped label in a form asks for the height of its text on one long line and is
        // then cut off: give it the height its text takes at the width of the panel.
        const int across = std::max(160, parent->width() - 12);
        label->setMinimumHeight(label->heightForWidth(across));
        m_properties->addRow(label);
    };
    // Applies a change after the signal that reported it has returned.
    const auto later = [this](std::function<void()> change) {
        QMetaObject::invokeMethod(this, std::move(change), Qt::QueuedConnection);
    };

    if (isAssembly()) {
        componentProperties();
        return;
    }

    // 1. Inside a sketch: the selected line, circle or dimension.
    if (m_activeSketch != 0) {
        const Feature* feature = m_document.find(m_activeSketch);
        const Viewport::Entity entity = m_viewport->selectedEntity();
        if (feature == nullptr || !feature->sketch) {
            return;
        }
        const Sketch& sketch = *feature->sketch;
        using Kind = Viewport::Entity::Kind;
        if (entity.kind == Kind::Line && entity.index < static_cast<int>(sketch.lines.size())) {
            SketchConstraint probe;
            probe.type = ConstraintType::Length;
            probe.entity = entity.index;
            QDoubleSpinBox* spin = makeSpin(ctrl3d::core::measure(sketch, probe), parent);
            m_properties->addRow(tr("Length:"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, entity](double value) {
                later([this, entity, value] { setEntitySize(entity, value); });
            });
        } else if (entity.kind == Kind::Circle &&
                   entity.index < static_cast<int>(sketch.circles.size())) {
            const auto& circle = sketch.circles[static_cast<std::size_t>(entity.index)];
            QDoubleSpinBox* spin = makeSpin(circle.radius * 2.0, parent);
            m_properties->addRow(tr("Diameter:"), spin);
            m_properties->addRow(tr("Centre X:"),
                                 new QLabel(Units::format(circle.center.x) + " " + Units::suffix(), parent));
            m_properties->addRow(tr("Centre Y:"),
                                 new QLabel(Units::format(circle.center.y) + " " + Units::suffix(), parent));
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, entity](double value) {
                later([this, entity, value] { setEntitySize(entity, value); });
            });
        } else if (entity.kind == Kind::Arc &&
                   entity.index < static_cast<int>(sketch.arcs.size())) {
            const auto& arc = sketch.arcs[static_cast<std::size_t>(entity.index)];
            QDoubleSpinBox* spin = makeSpin(ctrl3d::core::radiusOf(arc), parent);
            m_properties->addRow(tr("Radius:"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, entity](double value) {
                later([this, entity, value] { setEntitySize(entity, value); });
            });
        }
        // Relations of the selected line, circle or arc, each with a remove button.
        if (entity.kind == Kind::Line || entity.kind == Kind::Circle || entity.kind == Kind::Arc) {
            const auto kind = entity.kind == Kind::Line  ? ctrl3d::core::EntityKind::Line
                              : entity.kind == Kind::Arc ? ctrl3d::core::EntityKind::Arc
                                                         : ctrl3d::core::EntityKind::Circle;
            for (std::size_t c = 0; c < sketch.constraints.size(); ++c) {
                const SketchConstraint& constraint = sketch.constraints[c];
                if (constraint.isDimension()) {
                    continue;
                }
                const bool touches =
                    (ctrl3d::core::firstEntityKind(constraint.type) == kind &&
                     constraint.entity == entity.index) ||
                    (ctrl3d::core::secondEntityKind(constraint.type) == kind &&
                     constraint.entity2 == entity.index);
                if (!touches) {
                    continue;
                }
                QString name;
                switch (constraint.type) {
                    case ConstraintType::Horizontal:    name = tr("Horizontal"); break;
                    case ConstraintType::Vertical:      name = tr("Vertical"); break;
                    case ConstraintType::Parallel:      name = tr("Parallel"); break;
                    case ConstraintType::Perpendicular: name = tr("Perpendicular"); break;
                    case ConstraintType::Equal:
                    case ConstraintType::EqualRadius:   name = tr("Equal"); break;
                    case ConstraintType::Concentric:    name = tr("Concentric"); break;
                    case ConstraintType::Tangent:
                    case ConstraintType::TangentArc:    name = tr("Tangent"); break;
                    case ConstraintType::PointOnLine:   name = tr("End on line"); break;
                    default:                            name = tr("Relation"); break;
                }
                auto* remove = new QPushButton(tr("Remove"), parent);
                m_properties->addRow(name + ":", remove);
                const int index = static_cast<int>(c);
                connect(remove, &QPushButton::clicked, this, [this, later, index] {
                    later([this, index] {
                        const Feature* current = m_document.find(m_activeSketch);
                        if (current == nullptr || !current->sketch) {
                            return;
                        }
                        Sketch edited = *current->sketch;
                        ctrl3d::core::removeConstraint(edited, index);
                        execute(std::make_unique<ctrl3d::core::SetSketchCommand>(
                            m_activeSketch, std::move(edited)));
                    });
                });
            }
            if (m_viewport->secondEntity().kind != Kind::None) {
                note(tr("Two entities are selected: add a relation between them with a button on "
                        "the Sketch tab."));
            }
        } else if (entity.kind == Kind::Dimension &&
                   entity.index < static_cast<int>(sketch.constraints.size())) {
            const SketchConstraint& chosen = sketch.constraints[static_cast<std::size_t>(entity.index)];
            QDoubleSpinBox* spin = nullptr;
            if (chosen.type == ConstraintType::Angle || chosen.type == ConstraintType::EdgeAngle) {
                spin = new QDoubleSpinBox(parent);
                spin->setRange(0.01, 179.99);
                spin->setDecimals(2);
                spin->setSuffix(QStringLiteral("°"));
                spin->setKeyboardTracking(false);
                spin->setValue(chosen.value);
            } else {
                spin = makeSpin(chosen.value, parent);
            }
            m_properties->addRow(tr("Dimension:"), spin);
            const int index = entity.index;
            // Driven: it shows the size and holds nothing.
            spin->setEnabled(!chosen.driven);
            auto* drivenBox = new QCheckBox(tr("Driven (only shows the size)"), parent);
            drivenBox->setChecked(chosen.driven);
            m_properties->addRow(drivenBox);
            connect(drivenBox, &QCheckBox::toggled, this, [this, later, index](bool driven) {
                later([this, index, driven] {
                    const Feature* current = m_document.find(m_activeSketch);
                    if (current == nullptr || !current->sketch ||
                        index >= static_cast<int>(current->sketch->constraints.size())) {
                        return;
                    }
                    Sketch edited = *current->sketch;
                    SketchConstraint& dimension = edited.constraints[static_cast<std::size_t>(index)];
                    if (!driven) {
                        // It may drive only where something is still free.
                        Sketch without = edited;
                        ctrl3d::core::removeConstraint(without, index);
                        if (!ctrl3d::core::takesFreedom(without, dimension)) {
                            statusBar()->showMessage(
                                tr("Other dimensions and relations already settle this size, so the "
                                   "dimension stays driven. Remove one of them first."), 8000);
                            updateProperties();
                            return;
                        }
                        dimension.value = ctrl3d::core::measure(edited, dimension);
                    }
                    dimension.driven = driven;
                    commitSketch(std::move(edited));
                });
            });
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, index](double value) {
                later([this, index, value] {
                    const Feature* current = m_document.find(m_activeSketch);
                    if (current == nullptr || !current->sketch ||
                        index >= static_cast<int>(current->sketch->constraints.size())) {
                        return;
                    }
                    Sketch edited = *current->sketch;
                    edited.constraints[static_cast<std::size_t>(index)].value = value;
                    commitSketch(std::move(edited));
                });
            });
        } else {
            int dimensions = 0;
            for (const SketchConstraint& constraint : sketch.constraints) {
                dimensions += constraint.isDimension() ? 1 : 0;
            }
            note(tr("Sketch: %1 lines, %2 circles and arcs, %3 dimensions.\n\nWith the Select "
                    "tool click a line or a circle and change its size here, or use Smart "
                    "Dimension. Points, lines and circles can be dragged with the mouse. Select "
                    "the second entity for a relation with Shift.")
                     .arg(sketch.lines.size())
                     .arg(sketch.circles.size() + sketch.arcs.size())
                     .arg(dimensions));
        }
        return;
    }

    // 2. A feature selected in the tree.
    const std::vector<FeatureId> selected = selectedFeatures();
    if (selected.size() > 1) {
        note(tr("Selected features: %1").arg(selected.size()));
        return;
    }
    const Feature* feature = selected.empty() ? nullptr : m_document.find(selected.front());
    if (feature == nullptr) {
        note(tr("Select a feature in the tree or a sketch in the model."));
        return;
    }
    const FeatureId id = feature->id;
    const auto numberRow = [&](const QString& label, const char* key, double fallback,
                               bool length = true) {
        QDoubleSpinBox* spin = makeSpin(paramOr(*feature, key, fallback), parent, length);
        m_properties->addRow(label, spin);
        const std::string name = key;
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id, name](double value) {
            later([this, id, name, value] {
                execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, value));
            });
        });
    };
    // An angle from nothing up to a limit.
    const auto slantRow = [&](const QString& label, const char* key, double most) {
        QDoubleSpinBox* spin = makeSpin(paramOr(*feature, key, 0.0), parent, false);
        spin->setRange(0.0, most);
        spin->setValue(paramOr(*feature, key, 0.0));
        m_properties->addRow(label, spin);
        const std::string name = key;
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id, name](double value) {
            later([this, id, name, value] {
                execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, value));
            });
        });
    };
    // A length that may be zero.
    const auto gapRow = [&](const QString& label, const char* key) {
        QDoubleSpinBox* spin = makeSpin(paramOr(*feature, key, 0.0), parent, true);
        spin->setRange(-100000.0, 100000.0);
        spin->setValue(paramOr(*feature, key, 0.0));
        m_properties->addRow(label, spin);
        const std::string name = key;
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id, name](double value) {
            later([this, id, name, value] {
                execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, value));
            });
        });
    };
    const auto flagRow = [&](const QString& label, const char* key) {
        auto* box = new QCheckBox(label, parent);
        box->setChecked(paramOr(*feature, key, 0.0) != 0.0);
        m_properties->addRow(box);
        const std::string name = key;
        connect(box, &QCheckBox::toggled, this, [this, later, id, name](bool on) {
            later([this, id, name, on] {
                execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, on ? 1.0 : 0.0));
            });
        });
    };

    switch (feature->type) {
        case FeatureType::Extrude:
            numberRow(tr("Height:"), ctrl3d::geom::kParamDepth, 10.0);
            flagRow(tr("Reverse direction"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::Cut:
            numberRow(tr("Depth:"), ctrl3d::geom::kParamDepth, 10.0);
            flagRow(tr("Through all"), ctrl3d::geom::kParamThrough);
            flagRow(tr("Reverse direction"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::Revolve:
            numberRow(tr("Angle (°):"), ctrl3d::geom::kParamAngle, 360.0, false);
            flagRow(tr("Remove material"), ctrl3d::geom::kParamRevolveCut);
            flagRow(tr("Reverse direction"), ctrl3d::geom::kParamFlip);
            flagRow(tr("Symmetric"), ctrl3d::geom::kParamSymmetric);
            break;
        case FeatureType::LinearPattern:
            numberRow(tr("Count:"), ctrl3d::geom::kParamCount, 2.0, false);
            numberRow(tr("Spacing:"), ctrl3d::geom::kParamSpacing, 10.0);
            if (feature->params.count(ctrl3d::geom::kParamCount2) != 0) {
                numberRow(tr("Count in 2nd direction:"), ctrl3d::geom::kParamCount2, 1.0, false);
                numberRow(tr("Spacing in 2nd direction:"), ctrl3d::geom::kParamSpacing2, 10.0);
            }
            note(tr("Repeated features: %1").arg(feature->sources.size()));
            break;
        case FeatureType::CircularPattern:
            numberRow(tr("Count:"), ctrl3d::geom::kParamCount, 2.0, false);
            numberRow(tr("Angle (°):"), ctrl3d::geom::kParamAngle, 360.0, false);
            note(tr("Repeated features: %1").arg(feature->sources.size()));
            break;
        case FeatureType::Draft:
            numberRow(tr("Angle (°):"), ctrl3d::geom::kParamAngle, 3.0, false);
            note(feature->faces.empty() ? tr("Tilts every side face")
                                        : tr("Tilted faces: %1").arg(feature->faces.size()));
            break;
        case FeatureType::Sweep:
            flagRow(tr("Remove material"), ctrl3d::geom::kParamRevolveCut);
            break;
        case FeatureType::Loft:
            flagRow(tr("Straight faces between the sections"), ctrl3d::geom::kParamRuled);
            flagRow(tr("Remove material"), ctrl3d::geom::kParamRevolveCut);
            break;
        case FeatureType::Hole:
            numberRow(tr("Diameter:"), ctrl3d::geom::kParamDiameter, 6.0);
            if (paramOr(*feature, ctrl3d::geom::kParamThrough, 0.0) == 0.0) {
                numberRow(tr("Depth:"), ctrl3d::geom::kParamDepth, 10.0);
            }
            flagRow(tr("Through all"), ctrl3d::geom::kParamThrough);
            if (paramOr(*feature, ctrl3d::geom::kParamHoleType, 0.0) != 0.0) {
                numberRow(tr("Head diameter:"), ctrl3d::geom::kParamHeadDiameter, 11.0);
            }
            note(tr("Double click the feature in the tree to change the kind of hole."));
            break;
        case FeatureType::Rib:
            numberRow(tr("Wall thickness:"), ctrl3d::geom::kParamThickness, 5.0);
            flagRow(tr("Fill to the other side of the line"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::BaseFlange: {
            numberRow(tr("Sheet thickness:"), ctrl3d::geom::kParamThickness, 2.0);
            numberRow(tr("K-factor:"), ctrl3d::geom::kParamKFactor, 0.44, false);
            {
                // The same thing as shops quote it: how much shorter the flat sheet is than the two
                // outside lengths of a square bend whose inside radius is the thickness.
                const double t = paramOr(*feature, ctrl3d::geom::kParamThickness, 2.0);
                const double k = paramOr(*feature, ctrl3d::geom::kParamKFactor, 0.44);
                QDoubleSpinBox* deduction = makeSpin(4.0 * t - M_PI / 2.0 * (1.0 + k) * t, parent, true);
                deduction->setRange(0.0, 4.0 * t);
                deduction->setValue(4.0 * t - M_PI / 2.0 * (1.0 + k) * t);
                deduction->setToolTip(tr("Bend deduction of a 90° bend with an inside radius equal to the thickness. "
                                         "Changing it sets the K-factor."));
                m_properties->addRow(tr("Bend deduction (90°, R = t):"), deduction);
                connect(deduction, &QDoubleSpinBox::valueChanged, this, [this, later, id, t](double value) {
                    const double factor = std::clamp((4.0 * t - value) / (M_PI / 2.0 * t) - 1.0, 0.0, 1.0);
                    later([this, id, factor] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, ctrl3d::geom::kParamKFactor, factor));
                    });
                });
            }
            const auto drawing = ctrl3d::geom::flatPatternOf(m_document);
            if (feature->params.count(ctrl3d::geom::kParamDepth) != 0) {
                numberRow(tr("Bend radius:"), ctrl3d::geom::kParamRadius, 2.0);
                numberRow(tr("Depth:"), ctrl3d::geom::kParamDepth, 50.0);
                flagRow(tr("Material on the other side"), ctrl3d::geom::kParamFlip);
                if (drawing && !drawing->outlines.empty() && drawing->outlines[0].points.size() == 4) {
                    note(tr("Flat length: %1, bends: %2")
                             .arg(Units::format(drawing->outlines[0].points[1].x) + " " + Units::suffix())
                             .arg(drawing->bendLines.size()));
                }
            }
            break;
        }
        case FeatureType::EdgeFlange:
            if (paramOr(*feature, ctrl3d::geom::kParamAngle, 90.0) > 180.0 + 1e-6) {
                // A teardrop hem or a rolled edge: the sheet curls on round.
                flagRow(tr("Length by itself"), ctrl3d::geom::kParamToSheet);
                if (paramOr(*feature, ctrl3d::geom::kParamToSheet, 0.0) == 0.0) {
                    numberRow(tr("Length of the fold:"), ctrl3d::geom::kParamHeight, 10.0);
                }
                numberRow(tr("Inside radius:"), ctrl3d::geom::kParamRadius, 2.0);
                QDoubleSpinBox* curl = makeSpin(paramOr(*feature, ctrl3d::geom::kParamAngle, 270.0), parent, false);
                curl->setRange(1.0, ctrl3d::core::kMostWallAngle);
                curl->setValue(paramOr(*feature, ctrl3d::geom::kParamAngle, 270.0));
                m_properties->addRow(tr("Angle (°):"), curl);
                connect(curl, &QDoubleSpinBox::valueChanged, this, [this, later, id](double value) {
                    later([this, id, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, ctrl3d::geom::kParamAngle, value));
                    });
                });
            } else if (paramOr(*feature, ctrl3d::geom::kParamAngle, 90.0) >= 179.5) {
                numberRow(tr("Length of the fold:"), ctrl3d::geom::kParamHeight, 10.0);
                // Kept as the radius of the fold; shown as the gap it leaves, as in the dialog.
                QDoubleSpinBox* gap = makeSpin(2.0 * paramOr(*feature, ctrl3d::geom::kParamRadius, 0.25), parent, true);
                m_properties->addRow(tr("Gap between the layers:"), gap);
                connect(gap, &QDoubleSpinBox::valueChanged, this, [this, later, id](double value) {
                    later([this, id, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, ctrl3d::geom::kParamRadius, value / 2.0));
                    });
                });
            } else {
                numberRow(tr("Height:"), ctrl3d::geom::kParamHeight, 20.0);
                numberRow(tr("Angle (°):"), ctrl3d::geom::kParamAngle, 90.0, false);
                numberRow(tr("Bend radius:"), ctrl3d::geom::kParamRadius, 2.0);
            }
            flagRow(tr("To the other side"), ctrl3d::geom::kParamReverse);
            if (paramOr(*feature, ctrl3d::geom::kParamEdgeRound, 0.0) != 0.0 ||
                (paramOr(*feature, ctrl3d::geom::kParamParent, 0.0) == 0.0 &&
                 (paramOr(*feature, ctrl3d::geom::kParamChainEnd, 0.0) == 0.0 && paramOr(*feature, ctrl3d::geom::kParamChainPiece, 0.0) == 0.0) &&
                 feature->params.count(ctrl3d::geom::kParamEdgeAx) != 0 &&
                 std::abs(paramOr(*feature, ctrl3d::geom::kParamEdgeAx, 0.0) - paramOr(*feature, ctrl3d::geom::kParamEdgeBx, 1.0)) < 1e-9 &&
                 std::abs(paramOr(*feature, ctrl3d::geom::kParamEdgeAy, 0.0) - paramOr(*feature, ctrl3d::geom::kParamEdgeBy, 1.0)) < 1e-9)) {
                break;  // on a round edge: whole and plain, nothing more to set
            }
            if (((paramOr(*feature, ctrl3d::geom::kParamParent, 0.0) == 0.0 &&
                  (paramOr(*feature, ctrl3d::geom::kParamChainEnd, 0.0) == 0.0 && paramOr(*feature, ctrl3d::geom::kParamChainPiece, 0.0) == 0.0)) ||
                 (paramOr(*feature, ctrl3d::geom::kParamParent, 0.0) != 0.0 &&
                  paramOr(*feature, ctrl3d::geom::kParamWallSide, 0.0) == 0.0)) &&
                paramOr(*feature, ctrl3d::geom::kParamAngle, 90.0) >= 179.5) {
                flagRow(tr("Outside flush with the edge"), ctrl3d::geom::kParamPosition);
            } else if ((paramOr(*feature, ctrl3d::geom::kParamParent, 0.0) == 0.0 &&
                  (paramOr(*feature, ctrl3d::geom::kParamChainEnd, 0.0) == 0.0 && paramOr(*feature, ctrl3d::geom::kParamChainPiece, 0.0) == 0.0)) ||
                 (paramOr(*feature, ctrl3d::geom::kParamParent, 0.0) != 0.0 &&
                  paramOr(*feature, ctrl3d::geom::kParamWallSide, 0.0) == 0.0)) {
                auto* where = new QComboBox(parent);
                where->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
                where->setMinimumContentsLength(12);
                where->addItem(tr("Material inside: outer face flush with the edge"), 1);
                where->addItem(tr("Material outside: inner face flush with the edge"), 2);
                where->addItem(tr("Bend outside: the bend starts at the edge"), 0);
                where->setCurrentIndex(std::max(0, where->findData(static_cast<int>(
                                                       paramOr(*feature, ctrl3d::geom::kParamPosition, 0.0)))));
                m_properties->addRow(tr("Position:"), where);
                if (paramOr(*feature, ctrl3d::geom::kParamPosition, 0.0) != 0.0) {
                    gapRow(tr("Relief width:"), ctrl3d::geom::kParamRelief);
                }
                connect(where, &QComboBox::activated, this, [this, later, id, where] {
                    const double value = where->currentData().toInt();
                    later([this, id, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, ctrl3d::geom::kParamPosition, value));
                    });
                });
            }
            gapRow(tr("Gap at one end:"), ctrl3d::geom::kParamStart);
            gapRow(tr("Gap at the other end:"), ctrl3d::geom::kParamEnd);
            slantRow(tr("Mitre at one end (°):"), ctrl3d::geom::kParamMitreStart, 85.0);
            slantRow(tr("Mitre at the other end (°):"), ctrl3d::geom::kParamMitreEnd, 85.0);
            if (paramOr(*feature, ctrl3d::geom::kParamAngle, 90.0) < 179.5) {
                // Stiffening ribs pressed across the bend.
                auto* ribs = new QSpinBox(parent);
                ribs->setRange(0, 99);
                ribs->setValue(static_cast<int>(std::lround(paramOr(*feature, ctrl3d::geom::kParamGussets, 0.0))));
                ribs->setToolTip(tr("Stiffening ribs pressed across the bend, spread evenly along the wall."));
                m_properties->addRow(tr("Gussets:"), ribs);
                connect(ribs, &QSpinBox::editingFinished, this, [this, later, id, ribs] {
                    const double value = ribs->value();
                    const Feature* now = m_document.find(id);
                    if (now == nullptr || paramOr(*now, ctrl3d::geom::kParamGussets, 0.0) == value) {
                        return;
                    }
                    later([this, id, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, ctrl3d::geom::kParamGussets, value));
                    });
                });
                if (paramOr(*feature, ctrl3d::geom::kParamGussets, 0.0) >= 0.5) {
                    numberRow(tr("Gusset width:"), ctrl3d::geom::kParamGussetWidth, 4.0);
                    numberRow(tr("Gusset depth:"), ctrl3d::geom::kParamGussetDepth, 10.0);
                }
            }
            flagRow(tr("Close corners to neighbouring walls"), ctrl3d::geom::kParamCloseCorners);
            note(tr("A negative gap makes it longer than its edge."));
            if (paramOr(*feature, ctrl3d::geom::kParamCornerStart, 0.0) != 0.0 ||
                paramOr(*feature, ctrl3d::geom::kParamCornerEnd, 0.0) != 0.0) {
                note(tr("In an inner corner of the plate the gap is never less than the bend takes up."));
            }
            break;
        case FeatureType::Form:
            numberRow(tr("Depth:"), ctrl3d::geom::kParamDepth, 5.0);
            flagRow(tr("Towards the sketched face"), ctrl3d::geom::kParamFlip);
            if (paramOr(*feature, ctrl3d::geom::kParamLouver, 0.0) == 1.0) {
                flagRow(tr("Open the other long side"), ctrl3d::geom::kParamReverse);
            } else if (paramOr(*feature, ctrl3d::geom::kParamLouver, 0.0) == 0.0) {
                gapRow(tr("Edge radius:"), ctrl3d::geom::kParamRadius);
            }
            break;
        case FeatureType::SketchedBend:
            if (paramOr(*feature, ctrl3d::geom::kParamJog, 0.0) > 0.0) {
                numberRow(tr("Offset:"), ctrl3d::geom::kParamJog, 10.0);
            }
            numberRow(tr("Angle (°):"), ctrl3d::geom::kParamAngle, 90.0, false);
            numberRow(tr("Bend radius:"), ctrl3d::geom::kParamRadius, 2.0);
            flagRow(tr("Bend the other side of the line"), ctrl3d::geom::kParamFlip);
            flagRow(tr("Bend the other way"), ctrl3d::geom::kParamReverse);
            break;
        case FeatureType::FlatPattern: {
            note(tr("Shows the sheet rolled out flat. Suppress it to bend the sheet again."));
            const auto& sheet = flatSheet();
            if (sheet && sheet->fromBody && !sheet->ownSheet) {
                // A body without a base flange: the k-factor its bends are unrolled with.
                numberRow(tr("K-factor:"), ctrl3d::geom::kParamKFactor, 0.44, false);
            }
            if (const ctrl3d::core::FlatDrawing* drawing = sheet ? &sheet->drawing : nullptr;
                drawing != nullptr && !drawing->outlines.empty()) {
                double lowX = 1e300, highX = -1e300, lowY = 1e300, highY = -1e300;
                for (const ctrl3d::core::Point2& p : ctrl3d::core::outline(drawing->outlines.front())) {
                    lowX = std::min(lowX, p.x);
                    highX = std::max(highX, p.x);
                    lowY = std::min(lowY, p.y);
                    highY = std::max(highY, p.y);
                }
                note(tr("Flat size: %1 × %2 %3").arg(Units::format(highX - lowX), Units::format(highY - lowY),
                                                     Units::suffix()));
                note(tr("Bends: %1, openings: %2").arg(drawing->bendCount()).arg(drawing->outlines.size() - 1));
                if (!drawing->rips.empty()) {
                    note(tr("Slits at bend ends: %1").arg(drawing->rips.size()));
                }
                if (!drawing->forms.empty()) {
                    note(tr("Formed shapes: %1").arg(drawing->forms.size()));
                }
                // What the press brake needs for every bend, in the order of the bend lines.
                for (std::size_t i = 0, number = 0; i < drawing->bends.size() && number < 12; ++i) {
                    const auto& bend = drawing->bends[i];
                    if (bend.part) {
                        continue;
                    }
                    ++number;
                    note(tr("Bend %1: %2 %3°, R %4 %5")
                             .arg(number)
                             .arg(bend.up ? tr("up") : tr("down"))
                             .arg(QString::number(bend.angle, 'g', 6), Units::format(bend.radius), Units::suffix()));
                }
                if (drawing->missed > 0) {
                    note(tr("Cuts that could not be laid out flat: %1").arg(drawing->missed));
                }
                if (drawing->partial) {
                    note(tr("A part of the body is not sheet of this thickness and is not in the flat sheet."));
                }
                if (drawing->overlapping) {
                    note(tr("The flat sheet overlaps itself: it cannot be cut from one piece."));
                }
            }
            break;
        }
        case FeatureType::Gear: {
            // The gear's numbers, each with its own range (a shift and a helix may be negative).
            const auto gearRow = [&](const QString& label, const char* key, double fallback, double low, double high,
                                     int decimals) {
                auto* spin = new QDoubleSpinBox(parent);
                spin->setRange(low, high);
                spin->setDecimals(decimals);
                spin->setKeyboardTracking(false);
                spin->setValue(paramOr(*feature, key, fallback));
                m_properties->addRow(label, spin);
                const std::string name = key;
                connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id, name](double value) {
                    later([this, id, name, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, value));
                    });
                });
            };
            gearRow(tr("Module mn:"), "module", 2.0, 0.05, 100.0, 3);
            gearRow(tr("Teeth z:"), "teeth", 20.0, 1.0, 2000.0, 0);
            gearRow(tr("Pressure angle αn:"), "pressureAngle", 20.0, 10.0, 35.0, 2);
            gearRow(tr("Helix angle β:"), "helixAngle", 0.0, -45.0, 45.0, 3);
            gearRow(tr("Profile shift x:"), "shift", 0.0, -3.0, 3.0, 4);
            gearRow(tr("Face width b:"), "width", 20.0, 0.1, 5000.0, 2);
            gearRow(tr("Tooth thinning:"), "thinning", 0.0, -1.0, 5.0, 3);
            gearRow(tr("Ring outside / rack height:"), "rim", 0.0, 0.0, 10000.0, 2);
            // The body: each list keeps its choice's number in the parameter.
            const auto gearChoice = [&](const QString& label, const char* key, const QStringList& items,
                                        const std::vector<double>& values) {
                auto* box = new QComboBox(parent);
                box->addItems(items);
                const double now = paramOr(*feature, key, values.front());
                for (std::size_t i = 0; i < values.size(); ++i) {
                    if (std::fabs(values[i] - now) < 1e-9) box->setCurrentIndex(static_cast<int>(i));
                }
                m_properties->addRow(label, box);
                const std::string name = key;
                connect(box, &QComboBox::currentIndexChanged, this, [this, later, id, name, values](int index) {
                    if (index < 0 || index >= static_cast<int>(values.size())) return;
                    const double value = values[static_cast<std::size_t>(index)];
                    later([this, id, name, value] {
                        execute(std::make_unique<ctrl3d::core::SetParamCommand>(id, name, value));
                    });
                });
            };
            const ctrl3d::core::gear::Spec spec = ctrl3d::core::gear::specOf(feature->params);
            if (spec.kind == ctrl3d::core::gear::Kind::WormWheel) {
                gearRow(tr("Worm: starts:"), "mateTeeth", 1.0, 1.0, 8.0, 0);
                gearRow(tr("Worm: diameter quotient q:"), "diameterQuotient", 10.0, 5.0, 25.0, 2);
            }
            if (spec.kind == ctrl3d::core::gear::Kind::Worm) {
                gearRow(tr("Worm wheel's teeth:"), "mateTeeth", 40.0, 0.0, 2000.0, 0);
                gearRow(tr("Worm: diameter quotient q:"), "diameterQuotient", 10.0, 5.0, 25.0, 2);
                gearChoice(tr("Shaft:"), "shaft", gearShafts(), {0, 1, 2, 3, 4, 5, 6, 7, 8});
                gearRow(tr("Shaft size:"), "bore", 0.0, 0.0, 5000.0, 2);
                gearChoice(tr("Shaft stubs:"), "hub", {tr("None"), tr("On the front"), tr("On the back"), tr("On both sides")}, {0, 1, 2, 3});
                gearRow(tr("Stub diameter:"), "hubDiameter", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Stub length:"), "hubLength", 0.0, 0.0, 5000.0, 2);
            } else if (spec.kind == ctrl3d::core::gear::Kind::External || spec.kind == ctrl3d::core::gear::Kind::WormWheel) {
                gearChoice(tr("Direction:"), "direction", gearDirections(), {0, 1, 2});
                gearChoice(tr("Shaft:"), "shaft", gearShafts(), {0, 1, 2, 3, 4, 5, 6, 7, 8});
                gearRow(tr("Shaft size:"), "bore", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Across the flat(s):"), "flat", 0.0, 0.0, 5000.0, 2);
                gearChoice(tr("ISO 14 series:"), "splineSeries", {tr("Light"), tr("Medium")}, {0, 1});
                gearRow(tr("DIN 5480 module:"), "splineModule", 0.0, 0.0, 20.0, 2);
                gearChoice(tr("Hub:"), "hub", gearHubs(), {0, 1, 2, 3});
                gearRow(tr("Hub diameter:"), "hubDiameter", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Hub length:"), "hubLength", 0.0, 0.0, 5000.0, 2);
                gearChoice(tr("Set screw:"), "setScrew", gearScrews(true), {0, 3, 4, 5, 6, 8, 10, 12, 16});
                gearRow(tr("Set screw angle:"), "setScrewAngle", 0.0, -360.0, 360.0, 1);
                gearRow(tr("Tooth chamfer:"), "toothChamfer", 0.0, 0.0, 50.0, 2);
                gearRow(tr("Bore chamfer:"), "boreChamfer", 0.0, 0.0, 50.0, 2);
                gearRow(tr("Hub chamfer:"), "hubChamfer", 0.0, 0.0, 50.0, 2);
                gearChoice(tr("Web:"), "web", {tr("None"), tr("Recessed web")}, {0, 1});
                gearRow(tr("Web thickness:"), "webThickness", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Rim under the root:"), "rimThickness", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Lightening holes:"), "webHoles", 0.0, 0.0, 36.0, 0);
                gearRow(tr("Lightening hole diameter:"), "webHoleDiameter", 0.0, 0.0, 5000.0, 2);
            } else if (spec.kind == ctrl3d::core::gear::Kind::Bevel) {
                gearRow(tr("Bevel: mate's teeth:"), "mateTeeth", 40.0, 4.0, 2000.0, 0);
                gearRow(tr("Bevel: shaft angle Σ:"), "shaftAngle", 90.0, 10.0, 170.0, 2);
                gearChoice(tr("Shaft:"), "shaft", gearShafts(), {0, 1, 2, 3, 4, 5, 6, 7, 8});
                gearRow(tr("Shaft size:"), "bore", 0.0, 0.0, 5000.0, 2);
                gearChoice(tr("Hub:"), "hub", {tr("None"), tr("On the back")}, {0, 2});
                gearRow(tr("Hub diameter:"), "hubDiameter", 0.0, 0.0, 5000.0, 2);
                gearRow(tr("Hub length:"), "hubLength", 0.0, 0.0, 5000.0, 2);
                gearChoice(tr("Set screw:"), "setScrew", gearScrews(true), {0, 3, 4, 5, 6, 8, 10, 12, 16});
            } else if (spec.kind == ctrl3d::core::gear::Kind::Rack) {
                gearChoice(tr("Direction:"), "direction", gearDirections(), {0, 1, 2});
                gearRow(tr("Mounting holes:"), "rackHoles", 0.0, 0.0, 100.0, 0);
                gearChoice(tr("Their screws:"), "rackScrew", gearScrews(false), {0, 3, 4, 5, 6, 8, 10, 12, 16});
            }
            const std::string why = ctrl3d::core::gear::problem(spec);
            if (!why.empty()) {
                note(QString::fromStdString(why));
            } else {
                const auto geo = ctrl3d::core::gear::geometry(spec);
                if (spec.kind != ctrl3d::core::gear::Kind::Rack) {
                    note(tr("d %1, da %2, df %3 mm").arg(geo.reference, 0, 'f', 3).arg(geo.tip, 0, 'f', 3).arg(geo.root, 0, 'f', 3));
                }
                if (spec.kind == ctrl3d::core::gear::Kind::Worm || spec.kind == ctrl3d::core::gear::Kind::WormWheel) {
                    const auto w = ctrl3d::core::gear::worm(spec);
                    note(tr("γ %1°, a %2 mm, pz %3 mm").arg(w.leadAngle, 0, 'f', 4).arg(w.centreDistance, 0, 'f', 3).arg(w.lead, 0, 'f', 3));
                }
                if (spec.kind == ctrl3d::core::gear::Kind::Bevel) {
                    const auto bv = ctrl3d::core::gear::bevel(spec);
                    note(tr("δ %1°, Re %2 mm, δa %3°, δf %4°").arg(bv.pitchAngle, 0, 'f', 4).arg(bv.coneDistance, 0, 'f', 3)
                             .arg(bv.faceAngle, 0, 'f', 4).arg(bv.rootAngle, 0, 'f', 4));
                }
                if (geo.undercut) note(tr("Undercut: a larger shift avoids it."));
                const auto made = ctrl3d::core::gear::body(spec);
                if (!made.shaft.empty()) note(QString::fromStdString(made.shaft));
                if (made.hubDiameter > 0.0) {
                    note(tr("Hub Ø%1 x %2 mm").arg(made.hubDiameter, 0, 'f', 2).arg(std::max(made.frontHub, made.backHub), 0, 'f', 2));
                }
            }
            break;
        }
        case FeatureType::Thread:
            numberRow(tr("Diameter:"), ctrl3d::geom::kParamDiameter, 8.0);
            numberRow(tr("Thread pitch:"), ctrl3d::geom::kParamPitch, 1.25);
            numberRow(tr("Length:"), ctrl3d::geom::kParamDepth, 20.0);
            flagRow(tr("Inside a bore (nut thread)"), ctrl3d::geom::kParamInternal);
            flagRow(tr("Reverse direction"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::EndCap:
            numberRow(tr("Thickness:"), ctrl3d::geom::kParamThickness, 3.0);
            note(tr("Closed ends: %1").arg(feature->faces.size()));
            note(tr("Double click the feature in the tree to change it."));
            break;
        case FeatureType::Gusset:
            numberRow(tr("Thickness:"), ctrl3d::geom::kParamThickness, 5.0);
            numberRow(tr("Along the first face:"), ctrl3d::geom::kParamLeg1, 80.0);
            numberRow(tr("Along the second face:"), ctrl3d::geom::kParamLeg2, paramOr(*feature, ctrl3d::geom::kParamLeg1, 80.0));
            note(tr("Double click the feature in the tree to change it."));
            break;
        case FeatureType::StructuralMember: {
            const ctrl3d::core::MemberProfile profile = ctrl3d::geom::memberProfileOf(*feature);
            const bool round = profile.kind == ctrl3d::core::MemberKind::RoundTube ||
                               profile.kind == ctrl3d::core::MemberKind::RoundBar;
            const bool hollow = profile.kind != ctrl3d::core::MemberKind::FlatBar &&
                                profile.kind != ctrl3d::core::MemberKind::RoundBar;
            numberRow(round ? tr("Diameter:") : tr("Width:"), ctrl3d::geom::kParamWidth, 40.0);
            if (!round) {
                numberRow(tr("Height:"), ctrl3d::geom::kParamHeight, 40.0);
            }
            if (hollow) {
                numberRow(tr("Wall thickness:"), ctrl3d::geom::kParamWall, 3.0);
            }
            note(tr("Double click the feature in the tree to change the profile."));
            break;
        }
        case FeatureType::Shell:
            numberRow(tr("Wall thickness:"), ctrl3d::geom::kParamThickness, 2.0);
            flagRow(tr("Walls outside the body"), ctrl3d::geom::kParamOutward);
            note(tr("Open faces: %1").arg(feature->faces.size()));
            break;
        case FeatureType::Mirror:
            note(feature->sources.empty() ? tr("Mirrors the whole body")
                                          : tr("Mirrored features: %1").arg(feature->sources.size()));
            break;
        case FeatureType::Fillet:
            numberRow(tr("Radius:"), ctrl3d::geom::kParamRadius, 2.0);
            note(tr("Edges: %1").arg(feature->edges.size()));
            break;
        case FeatureType::Chamfer:
            numberRow(tr("Size:"), ctrl3d::geom::kParamDistance, 2.0);
            note(tr("Edges: %1").arg(feature->edges.size()));
            break;
        case FeatureType::Sketch: {
            if (feature->sketch) {
                note(tr("%1 lines, %2 circles")
                         .arg(feature->sketch->lines.size())
                         .arg(feature->sketch->circles.size()));
            }
            auto* edit = new QPushButton(tr("Edit Sketch"), parent);
            m_properties->addRow(edit);
            connect(edit, &QPushButton::clicked, this, [this, later, id] {
                later([this, id] { startSketch(id); });
            });
            break;
        }
        case FeatureType::Import:
            note(QString::fromStdString(feature->path));
            break;
        default:
            note(displayName(*feature));
            break;
    }
}

// ---------------------------------------------------------------------------
// File and edit commands

bool MainWindow::confirmDiscard() {
    if (!m_document.modified()) {
        return true;
    }
    const QMessageBox::StandardButton answer = QMessageBox::question(
        this, tr("Unsaved changes"), tr("The document has unsaved changes. Save them?"),
        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
    if (answer == QMessageBox::Save) {
        return saveDocument();
    }
    return answer == QMessageBox::Discard;
}

void MainWindow::closeEvent(QCloseEvent* event) {
    // Every document with unsaved changes gets its question.
    for (int i = 0; i < static_cast<int>(m_open.size()); ++i) {
        const bool modified = i == m_current ? m_document.modified()
                                             : m_open[static_cast<std::size_t>(i)].document.modified();
        if (!modified) {
            continue;
        }
        switchTo(i);
        if (!confirmDiscard()) {
            event->ignore();
            return;
        }
    }
    event->accept();
}

// ---------------------------------------------------------------------------
// Open documents

// Parks the current document in its slot.
void MainWindow::stashCurrent() {
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    m_pendingView.active = false;
    m_drawingWidget->stopPlacing();
    m_drawingView = 0;
    m_sheet = 0;
    OpenDocument& slot = m_open[static_cast<std::size_t>(m_current)];
    slot.document = std::move(m_document);
    slot.history = std::move(m_history);
    slot.path = m_filePath;
    slot.view = m_viewport->viewState();
    slot.hasView = true;
}

// Makes the document of a slot the current one.
void MainWindow::loadSlot(int index) {
    m_current = index;
    OpenDocument& slot = m_open[static_cast<std::size_t>(index)];
    m_document = std::move(slot.document);
    m_history = std::move(slot.history);
    m_filePath = slot.path;
    m_activeSketch = 0;
    m_viewport->endSketch();
    refreshAll(!slot.hasView);
    if (slot.hasView) {
        m_viewport->setViewState(slot.view);
    }
    m_switching = true;
    m_tabs->setCurrentIndex(index);
    m_switching = false;
    updateTitle();
}

void MainWindow::switchTo(int index) {
    if (index == m_current || index < 0 || index >= static_cast<int>(m_open.size())) {
        return;
    }
    stashCurrent();
    loadSlot(index);
}

// Opens a document in a new tab and shows it.
void MainWindow::addDocument(Document document, const QString& path) {
    stashCurrent();
    OpenDocument slot;
    slot.document = std::move(document);
    slot.path = path;
    m_open.push_back(std::move(slot));
    m_switching = true;
    m_tabs->addTab(QString());
    m_switching = false;
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    loadSlot(static_cast<int>(m_open.size()) - 1);
}

// An untouched new part: opening a file may take its place.
bool MainWindow::isPristine() const {
    return m_filePath.isEmpty() && !m_document.modified() && !m_history.canUndo() &&
           !m_history.canRedo() &&
           m_document.features().size() <= Document::kBaseFeatureCount;
}

bool MainWindow::closeDocument(int index) {
    if (index < 0 || index >= static_cast<int>(m_open.size())) {
        return false;
    }
    switchTo(index);
    if (!confirmDiscard()) {
        return false;
    }
    if (m_open.size() == 1) {
        // The last one: an empty part takes its place.
        m_filePath.clear();
        m_viewport->endSketch();
        m_activeSketch = 0;
        m_document = Document(DocumentType::Part, "Part1");
        m_history.clear();
        m_partCounter = 1;
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
        refreshAll(true);
        updateTitle();
        return true;
    }
    m_open.erase(m_open.begin() + index);
    m_switching = true;
    m_tabs->removeTab(index);
    m_switching = false;
    loadSlot(std::min(index, static_cast<int>(m_open.size()) - 1));
    return true;
}

bool MainWindow::openFile(const QString& path) {
    // A STEP file opened like a part: a new part with the file imported into it.
    const QString suffix = QFileInfo(path).suffix().toLower();
    if (suffix == QLatin1String("step") || suffix == QLatin1String("stp")) {
        if (!m_kernel->isExact()) {
            statusBar()->showMessage(tr("Importing STEP needs a build with Open CASCADE."), 5000);
            return false;
        }
        QString assembly;
        switch (takeApartStep(path, assembly)) {
            case StepChoice::Cancelled: return false;
            case StepChoice::Apart: return openFile(assembly);
            case StepChoice::OneBody: break;
        }
        if (!isPristine()) {
            addDocument(Document(DocumentType::Part, QFileInfo(path).completeBaseName().toStdString()), QString());
        }
        importStepFile(path, false);
        return !m_shape.isNull();
    }
    // Already open: just show it.
    const QString wanted = QFileInfo(path).canonicalFilePath();
    for (int i = 0; i < static_cast<int>(m_open.size()); ++i) {
        const QString& other = i == m_current ? m_filePath : m_open[static_cast<std::size_t>(i)].path;
        if (!other.isEmpty() && !wanted.isEmpty() && QFileInfo(other).canonicalFilePath() == wanted) {
            switchTo(i);
            return true;
        }
    }
    Document loaded;
    std::string error;
    if (!ctrl3d::io::load(path.toStdString(), loaded, error)) {
        QMessageBox::warning(this, tr("Open"),
                             tr("The file %1 could not be opened:\n%2")
                                 .arg(path, QString::fromStdString(error)));
        return false;
    }
    if (isPristine()) {
        // Take the place of the untouched empty part.
        m_viewport->endSketch();
        m_activeSketch = 0;
        m_document = std::move(loaded);
        m_history.clear();
        m_filePath = path;
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
        refreshAll(true);
        updateTitle();
    } else {
        addDocument(std::move(loaded), path);
    }
    return true;
}

void MainWindow::openDocument() {
    const QStringList paths = QFileDialog::getOpenFileNames(
        this, tr("Open"), {},
        tr("ctrl3CAD documents (*.ctrl3d *.ctrl3dasm *.ctrl3ddrw);;ctrl3CAD part (*.ctrl3d);;ctrl3CAD "
           "assembly (*.ctrl3dasm);;ctrl3CAD drawing (*.ctrl3ddrw);;STEP (*.step *.stp *.STEP *.STP)"));
    for (const QString& path : paths) {
        if (openFile(path)) {
            statusBar()->showMessage(tr("Opened: %1").arg(path), 5000);
        }
    }
}

bool MainWindow::saveDocument() {
    if (m_filePath.isEmpty()) {
        return saveDocumentAs();
    }
    std::string error;
    if (!ctrl3d::io::save(m_document, m_filePath.toStdString(), error)) {
        QMessageBox::warning(this, tr("Save"),
                             tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
        return false;
    }
    m_document.markSaved();
    updateTitle();
    statusBar()->showMessage(tr("Saved: %1").arg(m_filePath), 5000);
    return true;
}

bool MainWindow::saveDocumentAs() {
    const QString extension = isDrawing()    ? QStringLiteral(".ctrl3ddrw")
                              : isAssembly() ? QStringLiteral(".ctrl3dasm")
                                             : QStringLiteral(".ctrl3d");
    QString path = QFileDialog::getSaveFileName(
        this, tr("Save As"), m_filePath.isEmpty() ? QString::fromStdString(m_document.name()) + extension : m_filePath,
        isDrawing()    ? tr("ctrl3CAD drawing (*.ctrl3ddrw)")
        : isAssembly() ? tr("ctrl3CAD assembly (*.ctrl3dasm)")
                       : tr("ctrl3CAD part (*.ctrl3d)"));
    if (path.isEmpty()) {
        return false;
    }
    if (!path.endsWith(extension, Qt::CaseInsensitive)) {
        path += extension;
    }
    m_document.setName(QFileInfo(path).completeBaseName().toStdString());
    m_filePath = path;
    return saveDocument();
}

// ---------------------------------------------------------------------------
// Assemblies

void MainWindow::newAssembly() {
    ++m_assemblyCounter;
    addDocument(Document(DocumentType::Assembly, "Assembly" + std::to_string(m_assemblyCounter)),
                QString());
    statusBar()->showMessage(
        tr("New assembly. Insert Component adds parts, assemblies or STEP files."), 6000);
}

// A FreeCAD document becomes an assembly saved next to it: its solids as
// B-rep files in a ".parts" folder, placed where FreeCAD had them.
void MainWindow::importFreeCad() {
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Importing from FreeCAD needs a build with Open CASCADE."), 5000);
        return;
    }
    const QString source = QFileDialog::getOpenFileName(this, tr("Import FreeCAD"), {},
                                                        tr("FreeCAD (*.FCStd *.fcstd)"));
    if (source.isEmpty()) {
        return;
    }
    const QFileInfo info(source);
    QString target = QFileDialog::getSaveFileName(
        this, tr("Save Assembly As"),
        info.dir().filePath(info.completeBaseName() + QStringLiteral(".ctrl3dasm")),
        tr("ctrl3CAD assembly (*.ctrl3dasm)"));
    if (target.isEmpty()) {
        return;
    }
    if (!target.endsWith(QStringLiteral(".ctrl3dasm"), Qt::CaseInsensitive)) {
        target += QStringLiteral(".ctrl3dasm");
    }
    statusBar()->showMessage(tr("Importing %1…").arg(source));
    QApplication::setOverrideCursor(Qt::WaitCursor);
    QApplication::processEvents();
    Document imported;
    std::vector<std::string> warnings;
    std::string error;
    // Every converted feature is checked against the solid FreeCAD stored for it.
    ctrl3d::io::FreeCadImportStats stats;
    const ctrl3d::io::SolidCheck check = [this](const Document& part, const std::string& brep) {
        QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        return ctrl3d::geom::sameSolid(*m_kernel, part, brep);
    };
    const bool ok = ctrl3d::io::importFreeCad(source.toStdString(), target.toStdString(), imported,
                                              warnings, error, check, &stats);
    QApplication::restoreOverrideCursor();
    if (!ok) {
        QMessageBox::warning(this, tr("Import from FreeCAD"),
                             tr("The file could not be imported:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    const int count = static_cast<int>(imported.components().size());
    if (isPristine()) {
        m_viewport->endSketch();
        m_activeSketch = 0;
        m_document = std::move(imported);
        m_history.clear();
        m_filePath = target;
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
        refreshAll(true);
        updateTitle();
    } else {
        addDocument(std::move(imported), target);
    }
    const QString history =
        tr("Parts with history: %1 (editable features: %2, features kept as a solid: %3).")
            .arg(stats.partsWithHistory)
            .arg(stats.featuresConverted)
            .arg(stats.featuresAsSolid);
    if (warnings.empty()) {
        statusBar()->showMessage(tr("Imported components: %1. %2").arg(count).arg(history), 12000);
    } else {
        QString text = tr("Imported components: %1. %2\nSomething was skipped:").arg(count).arg(history);
        for (std::size_t i = 0; i < warnings.size() && i < 12; ++i) {
            text += QStringLiteral("\n• ") + QString::fromStdString(warnings[i]);
        }
        if (warnings.size() > 12) {
            text += tr("\n… and %1 more").arg(warnings.size() - 12);
        }
        QMessageBox::information(this, tr("Import from FreeCAD"), text);
    }
}

std::vector<ctrl3d::core::ComponentId> MainWindow::selectedComponents() const {
    std::vector<ctrl3d::core::ComponentId> ids;
    if (m_tree == nullptr) {
        return ids;
    }
    for (const QTreeWidgetItem* item : m_tree->selectedItems()) {
        const QVariant value = item->data(0, Qt::UserRole + 1);
        if (value.isValid()) {
            ids.push_back(static_cast<ctrl3d::core::ComponentId>(value.toULongLong()));
        }
    }
    return ids;
}

void MainWindow::selectComponent(ctrl3d::core::ComponentId id) {
    for (QTreeWidgetItemIterator it(m_tree); *it != nullptr; ++it) {
        const QVariant value = (*it)->data(0, Qt::UserRole + 1);
        if (value.isValid() && value.toULongLong() == id) {
            m_tree->setCurrentItem(*it);  // selects it and reports the change
            return;
        }
    }
}

void MainWindow::refreshComponentTree() {
    const std::vector<ctrl3d::core::ComponentId> previous = selectedComponents();
    const std::vector<ctrl3d::core::MateId> previousMates = selectedMates();
    const std::vector<ctrl3d::core::JointId> previousJoints = selectedJoints();
    const std::vector<ctrl3d::core::PoseId> previousPoses = selectedPoses();
    m_refreshing = true;
    m_tree->clear();
    m_items.clear();

    auto* root = new QTreeWidgetItem(m_tree);
    root->setText(0, QString::fromStdString(m_document.name()));
    root->setIcon(0, Icons::get("assembly"));
    root->setFlags(root->flags() & ~Qt::ItemIsSelectable);
    for (const ctrl3d::core::Component& component : m_document.components()) {
        auto* item = new QTreeWidgetItem(root);
        QString text = QString::fromStdString(component.name);
        if (component.fixed) {
            text += tr(" (fixed)");
        }
        if (component.hidden) {
            text += tr(" (hidden)");
            item->setForeground(0, Theme::disabled());
        }
        item->setText(0, text);
        item->setToolTip(0, QString::fromStdString(component.path));
        switch (ctrl3d::core::componentKind(component.path)) {
            case ctrl3d::core::ComponentKind::Assembly: item->setIcon(0, Icons::get("assembly")); break;
            case ctrl3d::core::ComponentKind::Part:     item->setIcon(0, Icons::get("cube")); break;
            case ctrl3d::core::ComponentKind::Mesh:     item->setIcon(0, Icons::get("mesh")); break;
            default:                                    item->setIcon(0, Icons::get("file")); break;
        }
        item->setData(0, Qt::UserRole + 1, QVariant::fromValue<qulonglong>(component.id));
        if (std::find(previous.begin(), previous.end(), component.id) != previous.end()) {
            item->setSelected(true);
        }
    }
    if (!m_document.mates().empty()) {
        const std::vector<ctrl3d::core::MateId> chosenMates = previousMates;
        auto* group = new QTreeWidgetItem(root);
        group->setText(0, tr("Mates"));
        group->setIcon(0, Icons::get("binary-tree"));
        group->setFlags(group->flags() & ~Qt::ItemIsSelectable);
        const auto nameOf = [&](ctrl3d::core::ComponentId id) {
            const ctrl3d::core::Component* component = m_document.findComponent(id);
            return component != nullptr ? QString::fromStdString(component->name) : tr("?");
        };
        for (const ctrl3d::core::Mate& mate : m_document.mates()) {
            auto* item = new QTreeWidgetItem(group);
            QString kind;
            switch (mate.type) {
                case ctrl3d::core::Mate::Type::Coincident: kind = tr("Coincident"); break;
                case ctrl3d::core::Mate::Type::Distance:
                    kind = tr("Distance %1").arg(mate.distance, 0, 'f', 2);
                    break;
                case ctrl3d::core::Mate::Type::Concentric: kind = tr("Concentric"); break;
                case ctrl3d::core::Mate::Type::Parallel: kind = tr("Parallel"); break;
                case ctrl3d::core::Mate::Type::Perpendicular: kind = tr("Perpendicular"); break;
                case ctrl3d::core::Mate::Type::Angle:
                    kind = tr("Angle %1°").arg(mate.angle, 0, 'f', 1);
                    break;
                case ctrl3d::core::Mate::Type::Tangent: kind = tr("Tangent"); break;
            }
            item->setText(0, tr("%1: %2 – %3").arg(kind, nameOf(mate.a.component), nameOf(mate.b.component)));
            const char* icon = "relation-equal";
            switch (mate.type) {
                case ctrl3d::core::Mate::Type::Coincident: break;
                case ctrl3d::core::Mate::Type::Distance: icon = "dimensions"; break;
                case ctrl3d::core::Mate::Type::Concentric: icon = "relation-concentric"; break;
                case ctrl3d::core::Mate::Type::Parallel: icon = "relation-parallel"; break;
                case ctrl3d::core::Mate::Type::Perpendicular: icon = "relation-perpendicular"; break;
                case ctrl3d::core::Mate::Type::Angle: icon = "angle"; break;
                case ctrl3d::core::Mate::Type::Tangent: icon = "relation-tangent"; break;
            }
            item->setIcon(0, Icons::get(icon));
            if (mate.suppressed) {
                item->setForeground(0, Theme::disabled());
            }
            item->setData(0, Qt::UserRole + 2, QVariant::fromValue<qulonglong>(mate.id));
            if (std::find(chosenMates.begin(), chosenMates.end(), mate.id) != chosenMates.end()) {
                item->setSelected(true);
            }
        }
        group->setExpanded(true);
    }
    if (!m_document.joints().empty()) {
        auto* group = new QTreeWidgetItem(root);
        group->setText(0, tr("Joints"));
        group->setIcon(0, Icons::get("joint-revolute"));
        group->setFlags(group->flags() & ~Qt::ItemIsSelectable);
        const auto nameOf = [&](ctrl3d::core::ComponentId id) {
            const ctrl3d::core::Component* component = m_document.findComponent(id);
            return component != nullptr ? QString::fromStdString(component->name) : tr("?");
        };
        for (const ctrl3d::core::Joint& joint : m_document.joints()) {
            auto* item = new QTreeWidgetItem(group);
            const bool turns = joint.type == ctrl3d::core::Joint::Type::Revolute;
            QString text = (turns ? tr("Revolute %1°: %2 – %3") : tr("Prismatic %1 mm: %2 – %3"))
                               .arg(joint.value, 0, 'f', 1)
                               .arg(nameOf(joint.base), nameOf(joint.moving));
            if (const ctrl3d::core::Joint* driver = m_document.findJoint(joint.driver)) {
                text += tr(" (driven by %1)").arg(QString::fromStdString(driver->name));
            }
            item->setText(0, text);
            item->setIcon(0, Icons::get(turns ? "joint-revolute" : "joint-prismatic"));
            item->setData(0, Qt::UserRole + 3, QVariant::fromValue<qulonglong>(joint.id));
            if (std::find(previousJoints.begin(), previousJoints.end(), joint.id) != previousJoints.end()) {
                item->setSelected(true);
            }
        }
        group->setExpanded(true);
    }
    if (!m_document.poses().empty()) {
        auto* group = new QTreeWidgetItem(root);
        group->setText(0, tr("Poses"));
        group->setIcon(0, Icons::get("keyframes-play"));
        group->setFlags(group->flags() & ~Qt::ItemIsSelectable);
        bool first = true;
        for (const ctrl3d::core::Pose& pose : m_document.poses()) {
            auto* item = new QTreeWidgetItem(group);
            item->setText(0, first ? QString::fromStdString(pose.name)
                                   : tr("%1 (%2 s)").arg(QString::fromStdString(pose.name)).arg(pose.seconds, 0, 'g', 3));
            first = false;
            item->setIcon(0, Icons::get("keyframe"));
            item->setData(0, Qt::UserRole + 4, QVariant::fromValue<qulonglong>(pose.id));
            if (std::find(previousPoses.begin(), previousPoses.end(), pose.id) != previousPoses.end()) {
                item->setSelected(true);
            }
        }
        group->setExpanded(true);
    }
    root->setExpanded(true);
    m_refreshing = false;
}

// ---------------------------------------------------------------------------
// Poses and the motion through them

std::vector<ctrl3d::core::PoseId> MainWindow::selectedPoses() const {
    std::vector<ctrl3d::core::PoseId> ids;
    if (m_tree == nullptr) {
        return ids;
    }
    for (const QTreeWidgetItem* item : m_tree->selectedItems()) {
        const QVariant value = item->data(0, Qt::UserRole + 4);
        if (value.isValid()) {
            ids.push_back(static_cast<ctrl3d::core::PoseId>(value.toULongLong()));
        }
    }
    return ids;
}

void MainWindow::savePose() {
    if (!isAssembly()) {
        return;
    }
    stopJointPlay();
    if (m_document.joints().empty()) {
        statusBar()->showMessage(tr("There are no joints yet. Add a revolute or a prismatic joint first."), 7000);
        return;
    }
    ctrl3d::core::Pose pose;
    for (const ctrl3d::core::Joint& joint : m_document.joints()) {
        pose.values.emplace_back(joint.id, joint.value);
    }
    std::vector<ctrl3d::core::Pose> poses = m_document.poses();
    poses.push_back(std::move(pose));
    if (execute(std::make_unique<ctrl3d::core::SetPosesCommand>(std::move(poses), "Save pose"))) {
        statusBar()->showMessage(m_document.poses().size() == 1
                                     ? tr("Pose saved. Move the joints and save the next one; Play "
                                          "Motion then goes through them.")
                                     : tr("Pose saved: %1 in the motion. Its time can be set in the "
                                          "Parameters panel.").arg(m_document.poses().size()),
                                 8000);
    }
}

void MainWindow::goToPose(ctrl3d::core::PoseId id) {
    const ctrl3d::core::Pose* pose = m_document.findPose(id);
    if (pose == nullptr) {
        return;
    }
    stopJointPlay();
    std::vector<ctrl3d::core::Joint> joints = ctrl3d::core::jointsInPose(m_document.joints(), *pose);
    if (!(joints == m_document.joints())) {
        execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Go to pose"));
    }
}

void MainWindow::playMotion() {
    if (!isAssembly()) {
        return;
    }
    if (m_motionTime >= 0.0) {
        stopJointPlay();
        return;
    }
    stopJointPlay();
    if (m_document.poses().size() < 2 || ctrl3d::core::motionSeconds(m_document.poses()) <= 0.0) {
        statusBar()->showMessage(tr("A motion needs at least two poses: set the joints, press Save "
                                    "Pose, move them and save another."), 8000);
        return;
    }
    if (m_motionTimer == nullptr) {
        m_motionTimer = new QTimer(this);
        m_motionTimer->setInterval(25);
        connect(m_motionTimer, &QTimer::timeout, this, [this] {
            const double length = ctrl3d::core::motionSeconds(m_document.poses());
            m_motionTime += static_cast<double>(m_motionClock.restart()) / 1000.0 * m_motionFactor;
            if (m_motionLoop && m_motionTime > length) m_motionTime = std::fmod(m_motionTime, std::max(length, 0.01));
            const double at = std::min(m_motionTime, length);
            previewJoints(ctrl3d::core::jointsAt(m_document.joints(), m_document.poses(), at, &m_document.components()));
            statusBar()->showMessage(tr("Motion: %1 of %2 s").arg(at, 0, 'f', 1).arg(length, 0, 'f', 1));
            if (!m_timelinePanel->isHidden()) {
                m_timeline->setTime(at);
                timelineText();
            }
            if (m_motionTime >= length + 0.5) {  // rest a moment in the last pose
                stopJointPlay();
                statusBar()->showMessage(tr("The motion is over; the joints are back where they were."), 5000);
            }
        });
    }
    // With the timeline open it goes on from the moment shown there.
    const double from = m_timelinePanel->isHidden() ? 0.0 : m_timeline->time();
    m_motionTime = from < ctrl3d::core::motionSeconds(m_document.poses()) - 0.02 ? from : 0.0;
    m_motionClock.start();
    m_motionTimer->start();
    m_timelinePlay->setIcon(Icons::get("player-pause"));
}

// ---------------------------------------------------------------------------
// Joints

std::vector<ctrl3d::core::JointId> MainWindow::selectedJoints() const {
    std::vector<ctrl3d::core::JointId> ids;
    if (m_tree == nullptr) {
        return ids;
    }
    for (const QTreeWidgetItem* item : m_tree->selectedItems()) {
        const QVariant value = item->data(0, Qt::UserRole + 3);
        if (value.isValid()) {
            ids.push_back(static_cast<ctrl3d::core::JointId>(value.toULongLong()));
        }
    }
    return ids;
}

void MainWindow::startJoint(ctrl3d::core::Joint::Type type) {
    if (!isAssembly()) {
        return;
    }
    stopJointPlay();
    m_pendingMate = {};
    if (m_pendingJoint.active && m_pendingJoint.type == type) {
        m_pendingJoint = {};
        statusBar()->showMessage(tr("Joint cancelled."), 3000);
        return;
    }
    m_pendingJoint = {};
    m_pendingJoint.active = true;
    m_pendingJoint.type = type;
    m_viewport->clearSelection();
    statusBar()->showMessage(type == ctrl3d::core::Joint::Type::Revolute
                                 ? tr("Revolute joint: click a round face (its axis) or a flat face "
                                      "(the line through its centre) of the component that stays.")
                                 : tr("Prismatic joint: click a flat or a round face of the "
                                      "component that stays; it gives the direction."));
}

void MainWindow::pickForJoint() {
    using ctrl3d::core::Joint;
    using ctrl3d::core::MateAnchor;
    const int face = m_viewport->selectedFace();
    if (face < 0 || face >= static_cast<int>(m_faceComponent.size())) {
        return;
    }
    if (!m_pendingJoint.axis) {
        std::optional<MateAnchor> anchor = anchorOfSelection();
        if (anchor && anchor->kind == MateAnchor::Kind::Point) {
            anchor.reset();              // a corner has no direction
        }
        const bool turns = m_pendingJoint.type == Joint::Type::Revolute;
        if (!anchor) {
            statusBar()->showMessage(tr("A joint needs a flat or a round face, or an edge."), 7000);
            return;
        }
        m_pendingJoint.axis = anchor;
        statusBar()->showMessage(turns ? tr("Now click the component that turns.")
                                       : tr("Now click the component that slides."));
        return;
    }
    const ctrl3d::core::ComponentId movingId = m_faceComponent[static_cast<std::size_t>(face)];
    const ctrl3d::core::Component* base = m_document.findComponent(m_pendingJoint.axis->component);
    const ctrl3d::core::Component* moving = m_document.findComponent(movingId);
    if (base == nullptr || moving == nullptr) {
        m_pendingJoint = {};
        return;
    }
    if (moving == base) {
        statusBar()->showMessage(tr("Click a different component: a joint connects two."), 6000);
        return;
    }
    if (moving->fixed) {
        statusBar()->showMessage(tr("This component is fixed. Free it first (Fixed / Free), or "
                                    "make it the one that stays."), 8000);
        return;
    }
    // One joint per moving component, and no circles: the base must not hang
    // on what it is to move.
    ctrl3d::core::ComponentId up = base->id;
    for (std::size_t guard = 0; guard <= m_document.joints().size(); ++guard) {
        const auto carrier = std::find_if(m_document.joints().begin(), m_document.joints().end(),
                                          [&](const Joint& each) { return each.moving == up; });
        if (carrier == m_document.joints().end()) {
            break;
        }
        up = carrier->base;
        if (up == moving->id) {
            statusBar()->showMessage(tr("These components are already connected the other way "
                                        "round; joints cannot go in a circle."), 8000);
            return;
        }
    }
    for (const Joint& each : m_document.joints()) {
        if (each.moving == moving->id) {
            statusBar()->showMessage(tr("This component is already moved by the joint %1.")
                                         .arg(QString::fromStdString(each.name)), 8000);
            return;
        }
    }
    Joint joint;
    joint.type = m_pendingJoint.type;
    joint.base = base->id;
    joint.moving = moving->id;
    joint.point = m_pendingJoint.axis->point;
    joint.direction = m_pendingJoint.axis->direction;
    joint.rest = base->placement.inverse() * moving->placement;
    if (joint.type == Joint::Type::Prismatic) {
        joint.low = 0.0;
        joint.high = 100.0;
    }
    m_pendingJoint = {};
    std::vector<Joint> joints = m_document.joints();
    joints.push_back(joint);
    if (execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Add joint"))) {
        // Select it, so its slider is at hand: once the click that made it
        // is over, or the view would take the selection back.
        const ctrl3d::core::JointId added = m_document.joints().back().id;
        QTimer::singleShot(0, this, [this, added] {
            m_viewport->clearSelection();
            for (QTreeWidgetItemIterator it(m_tree); *it != nullptr; ++it) {
                const QVariant value = (*it)->data(0, Qt::UserRole + 3);
                if (value.isValid() && value.toULongLong() == added) {
                    m_tree->setCurrentItem(*it);
                    break;
                }
            }
            statusBar()->showMessage(tr("Joint added. Move it with the slider in the Parameters "
                                        "panel, or press Play."), 8000);
        });
    }
}

void MainWindow::showComponents(const std::vector<ctrl3d::core::Component>& now,
                                std::vector<ctrl3d::core::Component>& shown) {
    for (std::size_t i = 0; i < now.size() && i < shown.size(); ++i) {
        if (now[i].id != shown[i].id || now[i].placement == shown[i].placement) {
            continue;
        }
        const ctrl3d::core::Transform step = now[i].placement * shown[i].placement.inverse();
        for (const ctrl3d::geom::AssemblyPart& part : m_assemblyParts) {
            if (part.component == now[i].id) {
                Viewport::MeshRange range;
                range.firstVertex = part.firstVertex;
                range.vertices = part.vertices;
                range.firstTriangle = part.firstTriangle;
                range.triangles = part.triangles;
                range.firstEdge = part.firstEdge;
                range.edges = part.edges;
                m_viewport->transformMeshRange(range, step.m);
            }
        }
    }
    shown = now;
}

void MainWindow::previewJoints(std::vector<ctrl3d::core::Joint> joints, bool held) {
    if (held) {
        joints = clearOfCollision(m_jointPreview.empty() ? m_document.joints() : m_jointPreview, std::move(joints));
    }
    if (m_jointShown.empty()) {
        m_jointShown = m_document.components();
    }
    std::vector<ctrl3d::core::Component> components = m_document.components();
    ctrl3d::core::applyJoints(components, joints);
    showComponents(components, m_jointShown);
    m_jointPreview = joints;
    checkCollisions(m_jointShown, m_jointShown);
}

std::function<double(ctrl3d::core::ComponentId, const std::vector<ctrl3d::core::Component>&)> MainWindow::gravity() {
    auto built = std::make_shared<std::optional<ctrl3d::geom::AssemblyResult>>();
    return [this, built](ctrl3d::core::ComponentId part, const std::vector<ctrl3d::core::Component>& now) {
        if (!*built) *built = m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        return ctrl3d::geom::fallDistance(**built, m_document.components(), now, part);
    };
}

void MainWindow::previewFrame(const ctrl3d::core::study::Frame& frame) {
    if (frame.carried.empty() && frame.hidden.empty()) {
        previewJoints(ctrl3d::core::study::jointsAt(m_document.joints(), frame));
        return;
    }
    if (m_jointShown.empty()) m_jointShown = m_document.components();
    auto components = ctrl3d::core::study::componentsAt(m_document.components(), m_document.joints(), frame);
    ctrl3d::core::study::putAwayHidden(components, m_document.components());
    showComponents(components, m_jointShown);
    m_jointPreview = ctrl3d::core::study::jointsAt(m_document.joints(), frame);
    checkCollisions(m_jointShown, m_jointShown);
}

void MainWindow::setJointValue(ctrl3d::core::JointId id, double value, bool commit) {
    std::vector<ctrl3d::core::Joint> joints = m_document.joints();
    if (m_document.findJoint(id) == nullptr) {
        return;
    }
    // A driven joint is moved by moving what drives it.
    ctrl3d::core::driveJoint(joints, id, value);
    if (!commit) {
        previewJoints(joints, true);
        // The field shows where the joint really is, which is short of the
        // slider when something stood in the way.
        if (m_jointSpin && m_jointSlider && m_jointSlider->property("joint").toULongLong() == id) {
            for (const ctrl3d::core::Joint& each : m_jointPreview) {
                if (each.id == id) {
                    const QSignalBlocker quiet(m_jointSpin);
                    m_jointSpin->setValue(each.value);
                }
            }
        }
        return;
    }
    joints = clearOfCollision(m_jointPreview.empty() ? m_document.joints() : m_jointPreview, std::move(joints));
    if (joints == m_document.joints()) {
        if (!m_jointShown.empty() && m_jointShown != m_document.components()) {
            previewJoints(joints);  // the view was moved and came back
        }
        return;
    }
    execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Move joint"));
}

void MainWindow::playJoint(ctrl3d::core::JointId id) {
    const ctrl3d::core::Joint* joint = m_document.findJoint(id);
    if (joint == nullptr) {
        return;
    }
    if (m_playedJoint == id) {
        stopJointPlay();
        return;
    }
    stopJointPlay();
    if (m_jointTimer == nullptr) {
        m_jointTimer = new QTimer(this);
        m_jointTimer->setInterval(30);
        connect(m_jointTimer, &QTimer::timeout, this, [this] {
            if (m_jointPreview.empty()) {
                m_jointPreview = m_document.joints();
            }
            for (std::size_t index = 0; index < m_jointPreview.size(); ++index) {
                if (m_jointPreview[index].id != m_playedJoint) {
                    continue;
                }
                const double low = std::min(m_jointPreview[index].low, m_jointPreview[index].high);
                const double high = std::max(m_jointPreview[index].low, m_jointPreview[index].high);
                const double before = m_jointPreview[index].value;
                ctrl3d::core::driveJoint(m_jointPreview, m_playedJoint, before + m_playStep);
                const double next = m_jointPreview[index].value;
                // Turn round at a limit, its own or one further up the coupling.
                if (std::abs(next - before) < std::abs(m_playStep) * 0.5) {
                    m_playStep = -m_playStep;
                }
                if (m_jointSlider) {
                    const QSignalBlocker quiet(m_jointSlider);
                    m_jointSlider->setValue(high > low ? static_cast<int>(std::lround((next - low) / (high - low) * 1000.0)) : 0);
                }
                if (m_jointSpin) {
                    const QSignalBlocker quiet(m_jointSpin);
                    m_jointSpin->setValue(next);
                }
            }
            previewJoints(std::vector<ctrl3d::core::Joint>(m_jointPreview));
        });
    }
    // From one limit to the other in two seconds.
    const double range = std::abs(joint->high - joint->low);
    if (range <= 0.0) {
        return;
    }
    m_playedJoint = id;
    m_playStep = range / (2000.0 / 30.0);
    m_jointPreview = m_document.joints();
    m_jointTimer->start();
    if (m_jointPlay) {
        m_jointPlay->setText(tr("Stop"));
    }
}

// Playing only shows the motion: when it stops, the joint is back where the
// document has it.
void MainWindow::stopJointPlay() {
    if (m_motionTime >= 0.0) {
        m_motionTime = -1.0;
        m_motionTimer->stop();
        m_timelinePlay->setIcon(Icons::get("player-play"));
        previewJoints(m_document.joints());
        statusBar()->clearMessage();
    }
    if (m_playedJoint == 0) {
        return;
    }
    m_playedJoint = 0;
    m_jointTimer->stop();
    previewJoints(m_document.joints());
    if (const ctrl3d::core::Joint* joint =
            m_jointSlider ? m_document.findJoint(m_jointSlider->property("joint").toULongLong()) : nullptr) {
        const double low = std::min(joint->low, joint->high);
        const double high = std::max(joint->low, joint->high);
        const QSignalBlocker quiet(m_jointSlider);
        m_jointSlider->setValue(high > low ? static_cast<int>(std::lround((joint->value - low) / (high - low) * 1000.0)) : 0);
        if (m_jointSpin) {
            const QSignalBlocker quietSpin(m_jointSpin);
            m_jointSpin->setValue(joint->value);
        }
    }
    if (m_jointPlay) {
        m_jointPlay->setText(tr("Play"));
    }
}

void MainWindow::jointRows(const ctrl3d::core::Joint& joint) {
    QWidget* parent = m_properties->parentWidget();
    const ctrl3d::core::JointId id = joint.id;
    const bool turns = joint.type == ctrl3d::core::Joint::Type::Revolute;
    const double low = std::min(joint.low, joint.high);
    const double high = std::max(joint.low, joint.high);
    const auto later = [this](std::function<void()> change) {
        QMetaObject::invokeMethod(this, std::move(change), Qt::QueuedConnection);
    };

    auto* slider = new QSlider(Qt::Horizontal, parent);
    slider->setRange(0, 1000);
    slider->setValue(high > low ? static_cast<int>(std::lround((joint.value - low) / (high - low) * 1000.0)) : 0);
    slider->setProperty("joint", QVariant::fromValue<qulonglong>(id));
    m_properties->addRow(slider);
    auto* spin = new QDoubleSpinBox(parent);
    spin->setDecimals(2);
    spin->setRange(low, high);
    spin->setSingleStep(turns ? 5.0 : 1.0);
    spin->setKeyboardTracking(false);
    spin->setValue(joint.value);
    m_properties->addRow(turns ? tr("Angle (°):") : tr("Travel (mm):"), spin);
    m_jointSlider = slider;
    m_jointSpin = spin;
    // Dragging the slider only moves the picture; letting go makes it the
    // document's (one undo step for the whole drag).
    connect(slider, &QSlider::valueChanged, this, [this, slider, spin, id, low, high](int position) {
        stopJointPlay();
        const double value = low + (high - low) * position / 1000.0;
        {
            const QSignalBlocker quiet(spin);
            spin->setValue(value);
        }
        if (slider->isSliderDown()) {
            setJointValue(id, value, false);
        } else {
            QMetaObject::invokeMethod(this, [this, id, value] { setJointValue(id, value, true); },
                                      Qt::QueuedConnection);
        }
    });
    connect(slider, &QSlider::sliderReleased, this, [this, slider, id, low, high] {
        const double value = low + (high - low) * slider->value() / 1000.0;
        QMetaObject::invokeMethod(this, [this, id, value] { setJointValue(id, value, true); },
                                  Qt::QueuedConnection);
    });
    connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id](double value) {
        stopJointPlay();
        later([this, id, value] { setJointValue(id, value, true); });
    });

    const auto limit = [&](const QString& label, double value, bool lower) {
        auto* field = new QDoubleSpinBox(parent);
        field->setDecimals(2);
        field->setRange(-1e6, 1e6);
        field->setKeyboardTracking(false);
        field->setValue(value);
        m_properties->addRow(label, field);
        connect(field, &QDoubleSpinBox::valueChanged, this, [this, later, id, lower](double edge) {
            stopJointPlay();
            later([this, id, lower, edge] {
                std::vector<ctrl3d::core::Joint> joints = m_document.joints();
                for (ctrl3d::core::Joint& each : joints) {
                    if (each.id == id) {
                        (lower ? each.low : each.high) = edge;
                    }
                }
                if (joints == m_document.joints() ||
                    !execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints),
                                                                              "Change joint limits"))) {
                    updateProperties();
                }
            });
        });
    };
    limit(turns ? tr("From (°):") : tr("From (mm):"), joint.low, true);
    limit(turns ? tr("To (°):") : tr("To (mm):"), joint.high, false);
    {
        auto* fastest = new QDoubleSpinBox(parent);
        fastest->setDecimals(1);
        fastest->setRange(0.0, 1e6);
        fastest->setSpecialValueText(tr("not said"));
        fastest->setKeyboardTracking(false);
        fastest->setValue(joint.speed);
        fastest->setToolTip(tr("The fastest the joint may move: the timeline shows red where it goes faster and can fit the times of the poses to it"));
        m_properties->addRow(turns ? tr("Fastest (°/s):") : tr("Fastest (mm/s):"), fastest);
        connect(fastest, &QDoubleSpinBox::valueChanged, this, [this, later, id](double value) {
            stopJointPlay();
            later([this, id, value] {
                std::vector<ctrl3d::core::Joint> joints = m_document.joints();
                for (ctrl3d::core::Joint& each : joints) {
                    if (each.id == id) each.speed = value;
                }
                if (joints == m_document.joints() ||
                    !execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Change joint speed"))) {
                    updateProperties();
                }
            });
        });
    }

    // A coupling: the joint follows another one in a ratio.
    auto* drivers = new QComboBox(parent);
    drivers->addItem(tr("Nothing (free)"), QVariant::fromValue<qulonglong>(0));
    for (const ctrl3d::core::Joint& other : m_document.joints()) {
        // Not itself, and not a joint that this one already drives (that would be a circle).
        bool below = other.id == id;
        ctrl3d::core::JointId up = other.driver;
        for (std::size_t guard = 0; up != 0 && guard <= m_document.joints().size() && !below; ++guard) {
            below = up == id;
            const ctrl3d::core::Joint* next = m_document.findJoint(up);
            up = next != nullptr ? next->driver : 0;
        }
        if (!below) {
            drivers->addItem(QString::fromStdString(other.name), QVariant::fromValue<qulonglong>(other.id));
        }
    }
    drivers->setCurrentIndex(std::max(0, drivers->findData(QVariant::fromValue<qulonglong>(joint.driver))));
    m_properties->addRow(tr("Driven by:"), drivers);
    const auto couple = [this, later, id](ctrl3d::core::JointId driver, double ratio) {
        later([this, id, driver, ratio] {
            std::vector<ctrl3d::core::Joint> joints = m_document.joints();
            for (ctrl3d::core::Joint& each : joints) {
                if (each.id != id) {
                    continue;
                }
                each.driver = driver;
                each.ratio = ratio;
                // From where both stand now, so nothing jumps.
                if (const ctrl3d::core::Joint* other = m_document.findJoint(driver)) {
                    each.offset = each.value - ratio * other->value;
                }
            }
            if (joints == m_document.joints() ||
                !execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Couple joints"))) {
                updateProperties();
            }
        });
    };
    const double ratioNow = joint.ratio;
    connect(drivers, &QComboBox::activated, this, [this, couple, drivers, ratioNow] {
        stopJointPlay();
        couple(drivers->currentData().toULongLong(), ratioNow);
    });
    if (const ctrl3d::core::Joint* driver = m_document.findJoint(joint.driver)) {
        const bool driverTurns = driver->type == ctrl3d::core::Joint::Type::Revolute;
        auto* ratio = new QDoubleSpinBox(parent);
        ratio->setDecimals(5);
        ratio->setRange(-1e6, 1e6);
        ratio->setSingleStep(0.1);
        ratio->setKeyboardTracking(false);
        ratio->setValue(joint.ratio);
        m_properties->addRow(turns ? (driverTurns ? tr("Ratio (° per °):") : tr("Ratio (° per mm):"))
                                   : (driverTurns ? tr("Ratio (mm per °):") : tr("Ratio (mm per mm):")),
                             ratio);
        const ctrl3d::core::JointId driverId = driver->id;
        connect(ratio, &QDoubleSpinBox::valueChanged, this, [this, couple, driverId](double value) {
            stopJointPlay();
            couple(driverId, value);
        });
        auto* hint = new QLabel(turns && driverTurns
                                    ? tr("Gears: minus the teeth of the driving wheel over the teeth of this one, "
                                         "for example -20/40 = -0.5.")
                                    : !turns && driverTurns
                                          ? tr("Screw: the lead over 360, for example 5 mm lead = 0.01389.")
                                          : turns ? tr("Rack and pinion: 360 over the pitch circumference, for "
                                                       "example a 40 mm pinion = 2.86479.")
                                                  : tr("For example 1 moves both alike, -1 against each other."),
                                parent);
        hint->setWordWrap(true);
        m_properties->addRow(hint);
    }

    auto* play = new QPushButton(Icons::get("player-play"), tr("Play"), parent);
    play->setToolTip(tr("Show the motion from one limit to the other and back. The joint returns "
                        "to its value when stopped."));
    m_properties->addRow(play);
    m_jointPlay = play;
    connect(play, &QPushButton::clicked, this, [this, id] { playJoint(id); });
}

// ---------------------------------------------------------------------------
// Mates

std::vector<ctrl3d::core::MateId> MainWindow::selectedMates() const {
    std::vector<ctrl3d::core::MateId> ids;
    if (m_tree == nullptr) {
        return ids;
    }
    for (const QTreeWidgetItem* item : m_tree->selectedItems()) {
        const QVariant value = item->data(0, Qt::UserRole + 2);
        if (value.isValid()) {
            ids.push_back(static_cast<ctrl3d::core::MateId>(value.toULongLong()));
        }
    }
    return ids;
}

bool MainWindow::applyAssembly(std::vector<ctrl3d::core::Component> components,
                               std::vector<ctrl3d::core::Mate> mates,
                               ctrl3d::core::ComponentId held, const char* name) {
    std::string error;
    if (!ctrl3d::core::solveMates(components, mates, held, &error)) {
        statusBar()->showMessage(
            tr("The mates do not allow it: the components cannot be placed so that every mate "
               "holds."), 8000);
        return false;
    }
    return execute(std::make_unique<ctrl3d::core::SetAssemblyCommand>(std::move(components),
                                                                      std::move(mates), name));
}

// The plane or axis of the face selected in the view, in the coordinates of
// the component it belongs to.
std::optional<ctrl3d::core::MateAnchor> MainWindow::anchorOfSelectedFace() {
    const int face = m_viewport->selectedFace();
    if (face < 0 || face >= static_cast<int>(m_faceComponent.size())) {
        return std::nullopt;
    }
    return anchorOn(ctrl3d::geom::faceAnchor(m_viewport->mesh(), face), m_faceComponent[static_cast<std::size_t>(face)]);
}

// From where it is in the view to the coordinates of the component it belongs to.
std::optional<ctrl3d::core::MateAnchor> MainWindow::anchorOn(std::optional<ctrl3d::core::MateAnchor> anchor,
                                                             ctrl3d::core::ComponentId id) const {
    const ctrl3d::core::Component* component = m_document.findComponent(id);
    if (!anchor || component == nullptr) {
        return std::nullopt;
    }
    const ctrl3d::core::Transform inverse = component->placement.inverse();
    const std::array<double, 3> tip = {anchor->point[0] + anchor->direction[0],
                                       anchor->point[1] + anchor->direction[1],
                                       anchor->point[2] + anchor->direction[2]};
    const std::array<double, 3> point = inverse.apply(anchor->point);
    const std::array<double, 3> end = inverse.apply(tip);
    anchor->component = component->id;
    anchor->point = point;
    anchor->direction = {end[0] - point[0], end[1] - point[1], end[2] - point[2]};
    return anchor;
}

std::optional<ctrl3d::core::MateAnchor> MainWindow::anchorOfSelection() {
    if (m_viewport->selectedEdges().empty()) {
        return anchorOfSelectedFace();
    }
    const int edge = m_viewport->selectedEdges().back();
    const ctrl3d::geom::Mesh& mesh = m_viewport->mesh();
    for (const ctrl3d::geom::AssemblyPart& part : m_assemblyParts) {
        const std::size_t at = static_cast<std::size_t>(edge);
        if (at < part.firstEdge || at >= part.firstEdge + part.edges || part.triangles == 0) {
            continue;
        }
        // The component on top: of a part in a sub-assembly it is the sub-assembly.
        const std::size_t face = mesh.triangleFace[part.firstTriangle];
        if (face >= m_faceComponent.size()) {
            return std::nullopt;
        }
        std::optional<ctrl3d::core::MateAnchor> anchor;
        if (const std::optional<QVector3D> corner = m_viewport->selectedCorner()) {
            anchor.emplace();
            anchor->kind = ctrl3d::core::MateAnchor::Kind::Point;
            anchor->point = {corner->x(), corner->y(), corner->z()};
        } else {
            anchor = ctrl3d::geom::edgeAnchor(mesh, edge);
        }
        return anchorOn(anchor, m_faceComponent[face]);
    }
    return std::nullopt;
}

void MainWindow::startMate(ctrl3d::core::Mate::Type type) {
    if (!isAssembly()) {
        return;
    }
    m_pendingJoint = {};
    stopJointPlay();
    if (m_pendingMate.active && m_pendingMate.type == type) {
        m_pendingMate = {};
        statusBar()->showMessage(tr("Mate cancelled."), 3000);
        return;
    }
    m_pendingMate = {};
    m_pendingMate.active = true;
    m_pendingMate.type = type;
    // What is already selected is the first one.
    if (m_viewport->hasSelectedFace() || !m_viewport->selectedEdges().empty()) {
        pickForMate();
        if (!m_pendingMate.active || m_pendingMate.first) {
            return;
        }
    }
    const bool turning = type == ctrl3d::core::Mate::Type::Parallel ||
                         type == ctrl3d::core::Mate::Type::Perpendicular ||
                         type == ctrl3d::core::Mate::Type::Angle;
    if (type == ctrl3d::core::Mate::Type::Tangent) {
        statusBar()->showMessage(tr("Tangent: click a round face (a roller, a pin, a hole) or the "
                                    "flat face it should touch."));
        return;
    }
    statusBar()->showMessage(type == ctrl3d::core::Mate::Type::Concentric
                                 ? tr("Concentric: click a round face or a round edge of the first component.")
                                 : turning ? tr("Click a face or an edge of the first component.")
                                           : tr("Click a face, an edge or a corner of the first component."));
}

void MainWindow::pickForMate() {
    using ctrl3d::core::Mate;
    using ctrl3d::core::MateAnchor;
    std::optional<MateAnchor> anchor = anchorOfSelection();
    // Mates that place: a round edge is its centre, a round face its axis. Mates that only turn
    // measure a line against a face as one sees it.
    const Mate::Type type = m_pendingMate.type;
    const bool placing = type == Mate::Type::Coincident || type == Mate::Type::Distance;
    if (anchor && anchor->kind == MateAnchor::Kind::Axis && type != Mate::Type::Concentric && type != Mate::Type::Tangent) {
        const bool edge = !m_viewport->selectedEdges().empty();
        anchor->kind = placing && edge ? MateAnchor::Kind::Point : MateAnchor::Kind::Line;
    }
    if (!anchor) {
        if (m_viewport->hasSelectedFace() || !m_viewport->selectedEdges().empty()) {
            statusBar()->showMessage(tr("A mate can hold on to a flat or a round face, a straight or a round edge or a corner."), 7000);
        }
        return;
    }
    // What will not do whatever comes second, or with what was clicked first.
    MateAnchor any = *anchor;
    any.kind = type == Mate::Type::Concentric || type == Mate::Type::Tangent ? MateAnchor::Kind::Axis : MateAnchor::Kind::Line;
    any.radius = 1.0;
    if (ctrl3d::core::mateProblem(type, m_pendingMate.first ? *m_pendingMate.first : any, *anchor) != nullptr) {
        statusBar()->showMessage(type == Mate::Type::Concentric ? tr("Concentric needs a round face or edge (a hole or a pin), or an axis and a corner.")
                                 : type == Mate::Type::Tangent
                                     ? tr("Tangent needs at least one round face. Two flat faces are "
                                          "mated with Coincident.")
                                     : tr("This mate needs a face or an edge: a corner has no direction."),
                                 7000);
        return;
    }
    if (!m_pendingMate.first) {
        m_pendingMate.first = anchor;
        statusBar()->showMessage(tr("Now click the second component where they should meet."));
        return;
    }
    if (anchor->component == m_pendingMate.first->component) {
        statusBar()->showMessage(tr("The second one must be on another component."), 6000);
        return;
    }
    Mate mate;
    mate.type = m_pendingMate.type;
    mate.a = *m_pendingMate.first;
    mate.b = *anchor;
    if (mate.type == Mate::Type::Distance) {
        bool accepted = false;
        mate.distance = askLength(this, tr("Distance"), tr("Distance (mm):"),
                                                10.0, 0.0, 1000000.0, &accepted);
        if (!accepted) {
            m_pendingMate = {};
            return;
        }
    }
    if (mate.type == Mate::Type::Coincident && mate.a.kind == MateAnchor::Kind::Plane && mate.b.kind == MateAnchor::Kind::Plane) {
        // Faces can sit on each other or a gap apart: zero keeps them together.
        bool accepted = false;
        mate.distance = askLength(this, tr("Coincident"), tr("Gap between the faces (mm, 0 = touching):"),
                                  0.0, 0.0, 1000000.0, &accepted);
        if (!accepted) {
            m_pendingMate = {};
            return;
        }
        if (mate.distance > 0.0) {
            mate.type = Mate::Type::Distance;
        }
    }
    if (mate.type == Mate::Type::Angle) {
        bool accepted = false;
        mate.angle = QInputDialog::getDouble(this, tr("Angle"), tr("Angle between the directions "
                                                                  "(°):"), 45.0, 0.0,
                                             180.0, 2, &accepted);
        if (!accepted) {
            m_pendingMate = {};
            return;
        }
    }
    m_pendingMate = {};
    std::vector<Mate> mates = m_document.mates();
    mates.push_back(mate);
    // The component clicked second comes to the first one.
    if (applyAssembly(m_document.components(), std::move(mates), mate.a.component, "Add mate")) {
        statusBar()->showMessage(tr("Mate added. It can be flipped or changed in the Parameters "
                                    "panel."), 6000);
    }
}

// Dragging a component with the mouse: it follows the cursor across the
// screen as far as its mates allow, and what is mated to it follows.
void MainWindow::dragComponent(const QVector3D& offset) {
    if (!isAssembly() || m_pendingMate.active || m_pendingJoint.active) {
        return;
    }
    if (m_reachTip != 0) {
        const QVector3D target = m_dragGrab + offset;
        const std::array<double, 3> to = {static_cast<double>(target.x()), static_cast<double>(target.y()), static_cast<double>(target.z())};
        if (m_keepDirection) {
            ctrl3d::core::Transform frame = m_reachStart;
            for (std::size_t k = 0; k < 3; ++k) frame.m[3 + 4 * k] = to[k];
            ctrl3d::core::ReachOptions options;
            options.elsewhere = false;
            options.rounds = 40;
            ctrl3d::core::reachFrame(m_reachJoints, m_document.components(), m_reachTip,
                                     ctrl3d::core::Transform::translation(m_reachLocal[0], m_reachLocal[1], m_reachLocal[2]), frame, options);
        } else {
            ctrl3d::core::reachPoint(m_reachJoints, m_document.components(), m_reachTip, m_reachLocal, to, 0.02, 40);
        }
        previewJoints(std::vector<ctrl3d::core::Joint>(m_reachJoints), true);
        m_reachJoints = m_jointPreview;  // go on from where it was let through
        // The slider on show follows its joint.
        if (m_jointSlider) {
            for (const ctrl3d::core::Joint& joint : m_reachJoints) {
                const double low = std::min(joint.low, joint.high), high = std::max(joint.low, joint.high);
                if (joint.id == m_jointSlider->property("joint").toULongLong() && high > low) {
                    const QSignalBlocker quiet(m_jointSlider);
                    m_jointSlider->setValue(static_cast<int>(std::lround((joint.value - low) / (high - low) * 1000.0)));
                    if (m_jointSpin) {
                        const QSignalBlocker quietSpin(m_jointSpin);
                        m_jointSpin->setValue(joint.value);
                    }
                }
            }
        }
        return;
    }
    if (m_draggedJoint != 0) {
        dragJoint(offset);
        return;
    }
    if (m_dragged == 0) {
        const int face = m_viewport->selectedFace();
        if (face < 0 || face >= static_cast<int>(m_faceComponent.size())) {
            return;
        }
        const ctrl3d::core::Component* component =
            m_document.findComponent(m_faceComponent[static_cast<std::size_t>(face)]);
        if (component == nullptr) {
            return;
        }
        // A link of an arm takes the whole arm along: the joints above it are
        // solved so that the grabbed point follows the cursor. With Ctrl
        // held, only the link's own joint moves.
        if (m_reachTip == 0 && ctrl3d::core::jointChainLength(m_document.joints(), component->id) >= 2 &&
            !QApplication::keyboardModifiers().testFlag(Qt::ControlModifier)) {
            stopJointPlay();
            m_reachTip = component->id;
            m_dragGrab = m_viewport->pickedPoint();
            m_reachLocal = component->placement.inverse().apply(
                {static_cast<double>(m_dragGrab.x()), static_cast<double>(m_dragGrab.y()),
                 static_cast<double>(m_dragGrab.z())});
            m_reachStart = component->placement * ctrl3d::core::Transform::translation(m_reachLocal[0], m_reachLocal[1], m_reachLocal[2]);
            m_reachJoints = m_document.joints();
        }
        if (m_reachTip != 0) {
            dragComponent(offset);
            return;
        }
        // A component on a joint is moved by moving the joint.
        if (m_draggedJoint == 0) {
            for (const ctrl3d::core::Joint& joint : m_document.joints()) {
                if (joint.moving == component->id) {
                    stopJointPlay();
                    m_draggedJoint = joint.id;
                    m_dragJointStart = joint.value;
                    m_dragJointValue = joint.value;
                    m_dragJointTurn = 0.0;
                    m_dragGrab = m_viewport->pickedPoint();
                }
            }
        }
        if (m_draggedJoint != 0) {
            dragJoint(offset);
            return;
        }
        if (component->fixed) {
            return;
        }
        m_dragged = component->id;
        m_dragStart = m_document.components();
        m_dragNow = m_dragStart;
        m_dragShown = m_dragStart;
        stopJointPlay();
    }
    std::vector<ctrl3d::core::Component> moved = m_dragStart;
    for (ctrl3d::core::Component& component : moved) {
        if (component.id == m_dragged) {
            component.placement.m[3] += offset.x();
            component.placement.m[7] += offset.y();
            component.placement.m[11] += offset.z();
        }
    }
    if (!ctrl3d::core::solveMates(moved, m_document.mates(), m_dragged)) {
        return;  // stay at the last place that held
    }
    // What hangs on a joint follows its base; what a joint moves stays with it.
    ctrl3d::core::applyJoints(moved, m_document.joints());
    m_dragNow = std::move(moved);
    // Show it without touching the document yet: every component that
    // moved (the dragged one and what its mates took along) has its own run
    // of the mesh moved from where the view has it to where it is now. The
    // assembly is not put together again, so this costs what those
    // components cost, however large the assembly.
    showComponents(m_dragNow, m_dragShown);
}

// The joint value that puts the grabbed point under the cursor: for a
// revolute joint the cursor is followed in the plane square to the axis
// through the grabbed point (or, seen edge-on, along the way the point
// would go); for a prismatic one along its direction.
bool MainWindow::dragJoint(const QVector3D& offset) {
    const ctrl3d::core::Joint* joint = m_document.findJoint(m_draggedJoint);
    const ctrl3d::core::Component* base = joint != nullptr ? m_document.findComponent(joint->base) : nullptr;
    if (base == nullptr) {
        return false;
    }
    const std::array<double, 3> a = base->placement.apply(joint->point);
    const std::array<double, 3> tip = base->placement.apply({joint->point[0] + joint->direction[0],
                                                             joint->point[1] + joint->direction[1],
                                                             joint->point[2] + joint->direction[2]});
    const QVector3D axisPoint(static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2]));
    const QVector3D axis = QVector3D(static_cast<float>(tip[0] - a[0]), static_cast<float>(tip[1] - a[1]),
                                     static_cast<float>(tip[2] - a[2])).normalized();
    if (axis.isNull()) {
        return false;
    }
    double value = m_dragJointStart;
    if (joint->type == ctrl3d::core::Joint::Type::Prismatic) {
        value += QVector3D::dotProduct(offset, axis);
    } else {
        const QVector3D eye = m_viewport->viewDirection();
        const QVector3D from = m_dragGrab - axisPoint;
        const QVector3D arm = from - axis * QVector3D::dotProduct(from, axis);
        if (arm.length() < 1e-4f) {
            return false;  // grabbed on the axis itself: nothing to turn by
        }
        double turned = 0.0;
        const float facing = QVector3D::dotProduct(eye, axis);
        if (std::abs(facing) > 0.25f) {
            // Where the line of sight through the cursor meets that plane.
            const QVector3D cursor = m_dragGrab + offset;
            const QVector3D hit = cursor + eye * (QVector3D::dotProduct(m_dragGrab - cursor, axis) / facing);
            const QVector3D to = hit - axisPoint;
            const QVector3D reach = to - axis * QVector3D::dotProduct(to, axis);
            if (reach.length() < 1e-4f) {
                return false;
            }
            turned = std::atan2(QVector3D::dotProduct(axis, QVector3D::crossProduct(arm, reach)),
                                QVector3D::dotProduct(arm, reach)) * 180.0 / 3.14159265358979323846;
            // Count on through half a turn instead of jumping back.
            while (turned - m_dragJointTurn > 180.0) {
                turned -= 360.0;
            }
            while (turned - m_dragJointTurn < -180.0) {
                turned += 360.0;
            }
        } else {
            const QVector3D along = QVector3D::crossProduct(axis, arm).normalized();
            turned = QVector3D::dotProduct(offset, along) / arm.length() * 180.0 / 3.14159265358979323846;
        }
        m_dragJointTurn = turned;
        value += turned;
    }
    m_dragJointValue = std::clamp(value, std::min(joint->low, joint->high), std::max(joint->low, joint->high));
    setJointValue(m_draggedJoint, m_dragJointValue, false);
    const double low = std::min(joint->low, joint->high), high = std::max(joint->low, joint->high);
    if (m_jointSlider && m_jointSlider->property("joint").toULongLong() == m_draggedJoint && high > low) {
        const QSignalBlocker quiet(m_jointSlider);
        m_jointSlider->setValue(static_cast<int>(std::lround((m_dragJointValue - low) / (high - low) * 1000.0)));
    }
    if (m_jointSpin && m_jointSlider && m_jointSlider->property("joint").toULongLong() == m_draggedJoint) {
        const QSignalBlocker quiet(m_jointSpin);
        m_jointSpin->setValue(m_dragJointValue);
    }
    return true;
}

void MainWindow::finishComponentDrag() {
    if (m_reachTip != 0) {
        m_reachTip = 0;
        std::vector<ctrl3d::core::Joint> joints = std::move(m_reachJoints);
        m_reachJoints.clear();
        if (!(joints == m_document.joints())) {
            execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Move arm"));
        }
        return;
    }
    if (m_draggedJoint != 0) {
        const ctrl3d::core::JointId id = m_draggedJoint;
        m_draggedJoint = 0;
        setJointValue(id, m_dragJointValue, true);
        return;
    }
    if (m_dragged == 0) {
        return;
    }
    m_dragged = 0;
    std::vector<ctrl3d::core::Component> result = std::move(m_dragNow);
    m_dragStart.clear();
    m_dragNow.clear();
    const bool previewed = m_dragShown != m_document.components();
    m_dragShown.clear();
    if (result == m_document.components()) {
        if (previewed) {
            // The view was moved but nothing came of it: back to the document.
            rebuildModel(false);
            updateSketchView();
        }
        return;
    }
    execute(std::make_unique<ctrl3d::core::SetAssemblyCommand>(std::move(result), m_document.mates(),
                                                               "Drag component"));
}

void MainWindow::insertComponents() {
    if (!isAssembly()) {
        return;
    }
    const QStringList paths = QFileDialog::getOpenFileNames(
        this, tr("Insert Component"), {},
        tr("Parts, assemblies and geometry (*.ctrl3d *.ctrl3dasm *.step *.stp *.brep "
           "*.brp);;ctrl3CAD part (*.ctrl3d);;ctrl3CAD assembly (*.ctrl3dasm);;STEP (*.step "
           "*.stp);;B-rep (*.brep *.brp)"));
    insertComponentFiles(paths);
}

void MainWindow::insertComponentFiles(const QStringList& paths) {
    ctrl3d::core::ComponentId last = 0;
    for (const QString& path : paths) {
        if (!m_filePath.isEmpty() &&
            QFileInfo(path).canonicalFilePath() == QFileInfo(m_filePath).canonicalFilePath()) {
            statusBar()->showMessage(tr("An assembly cannot contain itself."), 6000);
            continue;
        }
        QString file = path;
        const QString suffix = QFileInfo(path).suffix().toLower();
        if (suffix == QLatin1String("step") || suffix == QLatin1String("stp")) {
            QString assembly;
            const StepChoice choice = takeApartStep(path, assembly);
            if (choice == StepChoice::Cancelled) {
                continue;
            }
            if (choice == StepChoice::Apart) {
                file = assembly;
            }
        }
        ctrl3d::core::Component component;
        component.path = QFileInfo(file).absoluteFilePath().toStdString();
        // The first component is the base of the assembly: it stays put.
        component.fixed = m_document.components().empty();
        auto command = std::make_unique<ctrl3d::core::AddComponentCommand>(std::move(component));
        ctrl3d::core::AddComponentCommand* added = command.get();
        if (m_history.execute(m_document, std::move(command))) {
            last = added->id();
        }
    }
    if (last == 0) {
        return;
    }
    refreshAll(true);
    selectComponent(last);
    statusBar()->showMessage(
        tr("Inserted at the origin of the assembly. Change the position in the Parameters panel "
           "or with Move and Rotate."),
        8000);
}

void MainWindow::moveComponent() {
    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    const ctrl3d::core::Component* component =
        chosen.size() == 1 ? m_document.findComponent(chosen.front()) : nullptr;
    if (component == nullptr) {
        statusBar()->showMessage(tr("Select one component."), 4000);
        return;
    }
    if (component->fixed) {
        statusBar()->showMessage(tr("The component is fixed. Free it first (Fixed / Free)."), 6000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Move Component"));
    auto* form = new QFormLayout(&dialog);
    QDoubleSpinBox* offsets[3];
    const QString labels[3] = {tr("By X (mm):"), tr("By Y (mm):"), tr("By Z (mm):")};
    for (int axis = 0; axis < 3; ++axis) {
        offsets[axis] = new LengthSpin(&dialog);
        offsets[axis]->setRange(-1e6, 1e6);
        offsets[axis]->setValue(0.0);
        // The field shows the unit, so the label need not.
        form->addRow(QString(labels[axis]).replace(QStringLiteral(" (mm)"), QString()), offsets[axis]);
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    ctrl3d::core::Component moved = *component;
    moved.placement.m[3] += offsets[0]->value();
    moved.placement.m[7] += offsets[1]->value();
    moved.placement.m[11] += offsets[2]->value();
    std::vector<ctrl3d::core::Component> components = m_document.components();
    for (ctrl3d::core::Component& each : components) {
        if (each.id == moved.id) {
            each = moved;
        }
    }
    applyAssembly(std::move(components), m_document.mates(), moved.id, "Move component");
}

void MainWindow::rotateComponent() {
    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    const ctrl3d::core::Component* component =
        chosen.size() == 1 ? m_document.findComponent(chosen.front()) : nullptr;
    if (component == nullptr) {
        statusBar()->showMessage(tr("Select one component."), 4000);
        return;
    }
    if (component->fixed) {
        statusBar()->showMessage(tr("The component is fixed. Free it first (Fixed / Free)."), 6000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Rotate Component"));
    auto* form = new QFormLayout(&dialog);
    auto* axis = new QComboBox(&dialog);
    axis->addItems({tr("Assembly X"), tr("Assembly Y"), tr("Assembly Z")});
    axis->setCurrentIndex(2);
    form->addRow(tr("About axis:"), axis);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(-360.0, 360.0);
    angle->setDecimals(2);
    angle->setValue(90.0);
    angle->setSuffix(QStringLiteral("°"));
    form->addRow(tr("Angle:"), angle);
    auto* note = new QLabel(tr("It turns in place, about the origin of the component."), &dialog);
    form->addRow(note);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const double radians = angle->value() * 3.14159265358979323846 / 180.0;
    const ctrl3d::core::Transform turn = ctrl3d::core::Transform::rotation(
        axis->currentIndex() == 0 ? 1.0 : 0.0, axis->currentIndex() == 1 ? 1.0 : 0.0,
        axis->currentIndex() == 2 ? 1.0 : 0.0, radians);
    ctrl3d::core::Component turned = *component;
    // Turn the orientation, keep the position of the component's origin.
    const double x = turned.placement.m[3], y = turned.placement.m[7], z = turned.placement.m[11];
    turned.placement = turn * turned.placement;
    turned.placement.m[3] = x;
    turned.placement.m[7] = y;
    turned.placement.m[11] = z;
    std::vector<ctrl3d::core::Component> components = m_document.components();
    for (ctrl3d::core::Component& each : components) {
        if (each.id == turned.id) {
            each = turned;
        }
    }
    applyAssembly(std::move(components), m_document.mates(), turned.id, "Rotate component");
}

void MainWindow::toggleComponentFlag(bool hidden) {
    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    if (chosen.empty()) {
        statusBar()->showMessage(tr("Select a component in the tree."), 4000);
        return;
    }
    for (const ctrl3d::core::ComponentId id : chosen) {
        const ctrl3d::core::Component* component = m_document.findComponent(id);
        if (component == nullptr) {
            continue;
        }
        ctrl3d::core::Component changed = *component;
        if (hidden) {
            changed.hidden = !changed.hidden;
        } else {
            changed.fixed = !changed.fixed;
        }
        m_history.execute(m_document,
                          std::make_unique<ctrl3d::core::SetComponentCommand>(id, std::move(changed)));
    }
    refreshAll();
}

void MainWindow::openComponent() {
    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    const ctrl3d::core::Component* component =
        chosen.size() == 1 ? m_document.findComponent(chosen.front()) : nullptr;
    if (component == nullptr) {
        statusBar()->showMessage(tr("Select one component."), 4000);
        return;
    }
    const ctrl3d::core::ComponentKind kind = ctrl3d::core::componentKind(component->path);
    if (kind != ctrl3d::core::ComponentKind::Part && kind != ctrl3d::core::ComponentKind::Assembly) {
        statusBar()->showMessage(tr("This component is finished geometry and cannot be edited."), 6000);
        return;
    }
    openFile(QString::fromStdString(component->path));
}

// The properties panel for the selected component: where it is and how it is shown.
void MainWindow::componentProperties() {
    QWidget* parent = m_properties->parentWidget();
    const auto note = [&](const QString& text) {
        auto* label = new QLabel(text, parent);
        label->setWordWrap(true);
        // A wrapped label in a form asks for the height of its text on one long line and is
        // then cut off: give it the height its text takes at the width of the panel.
        const int across = std::max(160, parent->width() - 12);
        label->setMinimumHeight(label->heightForWidth(across));
        m_properties->addRow(label);
    };
    const auto later = [this](std::function<void()> change) {
        QMetaObject::invokeMethod(this, std::move(change), Qt::QueuedConnection);
    };
    // A selected mate: its kind, distance, facing and whether it is in force.
    stopJointPlay();  // the rows that showed it are gone
    m_jointSlider = nullptr;
    m_jointSpin = nullptr;
    m_jointPlay = nullptr;
    // A selected pose: its name, the time to reach it, and a way to go there.
    const std::vector<ctrl3d::core::PoseId> chosenPoses = selectedPoses();
    if (chosenPoses.size() == 1 && selectedComponents().empty() && selectedMates().empty() &&
        selectedJoints().empty()) {
        const ctrl3d::core::Pose* pose = m_document.findPose(chosenPoses.front());
        if (pose == nullptr) {
            return;
        }
        const ctrl3d::core::PoseId poseId = pose->id;
        const auto change = [this, later, poseId](std::function<void(ctrl3d::core::Pose&)> edit, const char* name) {
            later([this, poseId, edit, name] {
                std::vector<ctrl3d::core::Pose> poses = m_document.poses();
                for (ctrl3d::core::Pose& each : poses) {
                    if (each.id == poseId) {
                        edit(each);
                    }
                }
                if (poses == m_document.poses() || !changePoses(std::move(poses), name)) {
                    updateProperties();
                }
            });
        };
        auto* name = new QLineEdit(QString::fromStdString(pose->name), parent);
        m_properties->addRow(tr("Name:"), name);
        connect(name, &QLineEdit::editingFinished, this, [change, name] {
            const std::string text = name->text().trimmed().toStdString();
            if (!text.empty()) {
                change([text](ctrl3d::core::Pose& each) { each.name = text; }, "Rename pose");
            }
        });
        if (poseId != m_document.poses().front().id) {
            auto* seconds = new QDoubleSpinBox(parent);
            seconds->setDecimals(2);
            seconds->setRange(0.05, 3600.0);
            seconds->setSingleStep(0.5);
            seconds->setKeyboardTracking(false);
            seconds->setValue(pose->seconds);
            m_properties->addRow(tr("Time to reach (s):"), seconds);
            connect(seconds, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Pose& each) { each.seconds = value; }, "Change pose time");
            });
            auto* arrive = new QComboBox(parent);
            arrive->addItem(tr("stops gently"), static_cast<int>(ctrl3d::core::Pose::Arrive::Stop));
            arrive->addItem(tr("runs through"), static_cast<int>(ctrl3d::core::Pose::Arrive::Through));
            arrive->addItem(tr("even speed"), static_cast<int>(ctrl3d::core::Pose::Arrive::Even));
            arrive->setCurrentIndex(arrive->findData(static_cast<int>(pose->arrive)));
            arrive->setToolTip(tr("How the motion comes here: it stops, goes on without stopping, or comes at one speed all the way"));
            m_properties->addRow(tr("Arrives:"), arrive);
            connect(arrive, &QComboBox::activated, this, [change, arrive] {
                const auto wanted = static_cast<ctrl3d::core::Pose::Arrive>(arrive->currentData().toInt());
                change([wanted](ctrl3d::core::Pose& each) { each.arrive = wanted; }, "Change pose");
            });
            auto* straight = new QCheckBox(tr("Tool in a straight line"), parent);
            straight->setChecked(pose->straight);
            straight->setToolTip(tr("The tool goes to the pose in a straight line, turning evenly, not each joint by itself"));
            m_properties->addRow(straight);
            connect(straight, &QCheckBox::toggled, this, [change, tool = toolPoint()](bool on) {
                change([on, tool](ctrl3d::core::Pose& each) {
                    each.straight = on && tool.tip != 0;
                    if (each.straight) each.tip = tool.tip, each.tool = tool.frame;
                }, "Change pose");
            });
        } else {
            note(tr("The motion starts in this pose."));
        }
        {
            auto* hold = new QDoubleSpinBox(parent);
            hold->setDecimals(2);
            hold->setRange(0.0, 3600.0);
            hold->setSingleStep(0.5);
            hold->setKeyboardTracking(false);
            hold->setValue(pose->hold);
            m_properties->addRow(tr("Stands here (s):"), hold);
            connect(hold, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Pose& each) { each.hold = value; }, "Change pose hold");
            });
        }
        for (const auto& [jointId, value] : pose->values) {
            if (const ctrl3d::core::Joint* joint = m_document.findJoint(jointId)) {
                note(tr("%1: %2 %3").arg(QString::fromStdString(joint->name)).arg(value, 0, 'f', 1)
                         .arg(joint->type == ctrl3d::core::Joint::Type::Revolute ? tr("°") : tr("mm")));
            }
        }
        {
            // Earlier or later in the motion.
            auto* row = new QWidget(parent);
            auto* box = new QHBoxLayout(row);
            box->setContentsMargins(0, 0, 0, 0);
            auto* earlier = new QPushButton(tr("Earlier"), row);
            auto* later2 = new QPushButton(tr("Later"), row);
            earlier->setEnabled(poseId != m_document.poses().front().id);
            later2->setEnabled(poseId != m_document.poses().back().id);
            box->addWidget(earlier);
            box->addWidget(later2);
            m_properties->addRow(row);
            const auto shift = [this, later, poseId](int by) {
                later([this, poseId, by] {
                    std::vector<ctrl3d::core::Pose> poses = m_document.poses();
                    for (std::size_t i = 0; i < poses.size(); ++i) {
                        const std::size_t other = i + static_cast<std::size_t>(by);  // wraps below zero, then out of range
                        if (poses[i].id == poseId && other < poses.size()) {
                            std::swap(poses[i], poses[other]);
                            execute(std::make_unique<ctrl3d::core::SetPosesCommand>(std::move(poses), "Reorder poses"));
                            return;
                        }
                    }
                });
            };
            connect(earlier, &QPushButton::clicked, this, [shift] { shift(-1); });
            connect(later2, &QPushButton::clicked, this, [shift] { shift(1); });
        }
        auto* go = new QPushButton(tr("Go to this pose"), parent);
        m_properties->addRow(go);
        connect(go, &QPushButton::clicked, this, [this, later, poseId] { later([this, poseId] { goToPose(poseId); }); });
        auto* take = new QPushButton(tr("Take the joints as they are"), parent);
        take->setToolTip(tr("Replace the values of this pose with where the joints stand now."));
        m_properties->addRow(take);
        connect(take, &QPushButton::clicked, this, [this, change] {
            std::vector<std::pair<ctrl3d::core::JointId, double>> values;
            for (const ctrl3d::core::Joint& joint : m_document.joints()) {
                values.emplace_back(joint.id, joint.value);
            }
            change([values](ctrl3d::core::Pose& each) { each.values = values; }, "Update pose");
        });
        return;
    }
    // A selected joint: where it stands, how far it may go, and Play.
    const std::vector<ctrl3d::core::JointId> chosenJoints = selectedJoints();
    if (chosenJoints.size() == 1 && selectedComponents().empty() && selectedMates().empty()) {
        if (const ctrl3d::core::Joint* joint = m_document.findJoint(chosenJoints.front())) {
            const ctrl3d::core::Component* base = m_document.findComponent(joint->base);
            const ctrl3d::core::Component* moving = m_document.findComponent(joint->moving);
            note(QString::fromStdString(joint->name));
            if (base != nullptr && moving != nullptr) {
                note((joint->type == ctrl3d::core::Joint::Type::Revolute
                          ? tr("%1 turns about an axis of %2.")
                          : tr("%1 slides along a direction of %2."))
                         .arg(QString::fromStdString(moving->name), QString::fromStdString(base->name)));
            }
            jointRows(*joint);
        }
        return;
    }
    const std::vector<ctrl3d::core::MateId> chosenMates = selectedMates();
    if (chosenMates.size() == 1 && selectedComponents().empty()) {
        const ctrl3d::core::Mate* mate = m_document.findMate(chosenMates.front());
        if (mate == nullptr) {
            return;
        }
        const ctrl3d::core::MateId mateId = mate->id;
        note(QString::fromStdString(mate->name));
        const auto change = [this, later, mateId](std::function<void(ctrl3d::core::Mate&)> edit) {
            later([this, mateId, edit] {
                std::vector<ctrl3d::core::Mate> mates = m_document.mates();
                for (ctrl3d::core::Mate& each : mates) {
                    if (each.id == mateId) {
                        edit(each);
                    }
                }
                if (mates == m_document.mates() ||
                    !applyAssembly(m_document.components(), std::move(mates), 0, "Change mate")) {
                    updateProperties();
                }
            });
        };
        if (mate->type == ctrl3d::core::Mate::Type::Distance ||
            mate->type == ctrl3d::core::Mate::Type::Coincident) {
            // One field for both: faces that touch are a gap of zero.
            const bool apart = mate->type == ctrl3d::core::Mate::Type::Distance;
            QDoubleSpinBox* spin = makeSpin(1.0, parent);
            spin->setRange(0.0, 1e6);
            spin->setValue(apart ? mate->distance : 0.0);
            m_properties->addRow(tr("Distance:"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Mate& each) {
                    each.distance = value;
                    each.type = value > 0.0 ? ctrl3d::core::Mate::Type::Distance
                                            : ctrl3d::core::Mate::Type::Coincident;
                });
            });
        }
        if (mate->type == ctrl3d::core::Mate::Type::Angle) {
            QDoubleSpinBox* spin = makeSpin(std::max(mate->angle, 0.001), parent, false);
            spin->setRange(0.0, 180.0);
            spin->setValue(mate->angle);
            m_properties->addRow(tr("Angle (°):"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Mate& each) { each.angle = value; });
            });
        }
        const bool flatA = mate->a.kind == ctrl3d::core::MateAnchor::Kind::Plane, flatB = mate->b.kind == ctrl3d::core::MateAnchor::Kind::Plane;
        const bool apart = mate->type == ctrl3d::core::Mate::Type::Distance;
        if ((apart || mate->type == ctrl3d::core::Mate::Type::Coincident) && ((flatA && flatB) || (apart && (flatA || flatB)))) {
            auto* aligned = new QCheckBox(flatA && flatB ? tr("Flip (faces look the same way)") : tr("On the other side of the face"), parent);
            aligned->setChecked(mate->aligned);
            m_properties->addRow(aligned);
            connect(aligned, &QCheckBox::toggled, this, [change](bool on) {
                change([on](ctrl3d::core::Mate& each) { each.aligned = on; });
            });
        }
        if (mate->type == ctrl3d::core::Mate::Type::Tangent &&
            mate->a.kind == ctrl3d::core::MateAnchor::Kind::Axis &&
            mate->b.kind == ctrl3d::core::MateAnchor::Kind::Axis) {
            auto* within = new QCheckBox(tr("Touch from within (one inside the other)"), parent);
            within->setChecked(mate->aligned);
            m_properties->addRow(within);
            connect(within, &QCheckBox::toggled, this, [change](bool on) {
                change([on](ctrl3d::core::Mate& each) { each.aligned = on; });
            });
        }
        auto* suppressed = new QCheckBox(tr("Suppress mate"), parent);
        suppressed->setChecked(mate->suppressed);
        m_properties->addRow(suppressed);
        connect(suppressed, &QCheckBox::toggled, this, [change](bool on) {
            change([on](ctrl3d::core::Mate& each) { each.suppressed = on; });
        });
        return;
    }

    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    const ctrl3d::core::Component* component =
        chosen.size() == 1 ? m_document.findComponent(chosen.front()) : nullptr;
    if (component == nullptr) {
        note(chosen.size() > 1
                 ? tr("Components selected: %1.").arg(chosen.size())
                 : tr("Assembly: %1 components. Click a component in the tree or on the model.")
                       .arg(m_document.components().size()));
        return;
    }
    const ctrl3d::core::ComponentId id = component->id;
    note(QString::fromStdString(component->name));
    note(QString::fromStdString(component->path));
    // A component moved by a joint is placed by it: its slider comes first.
    const ctrl3d::core::Joint* carrier = nullptr;
    for (const ctrl3d::core::Joint& joint : m_document.joints()) {
        if (joint.moving == id) {
            carrier = &joint;
        }
    }
    if (carrier != nullptr) {
        note(tr("Moved by the joint %1:").arg(QString::fromStdString(carrier->name)));
        jointRows(*carrier);
    }

    const QString labels[3] = {tr("X:"), tr("Y:"), tr("Z:")};
    const std::size_t cells[3] = {3, 7, 11};
    for (int axis = 0; axis < 3; ++axis) {
        QDoubleSpinBox* spin = makeSpin(component->placement.m[cells[axis]], parent);
        spin->setRange(-1e6, 1e6);
        spin->setValue(component->placement.m[cells[axis]]);
        spin->setEnabled(!component->fixed && carrier == nullptr);
        m_properties->addRow(labels[axis], spin);
        const std::size_t slot = cells[axis];
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, id, slot](double value) {
            later([this, id, slot, value] {
                const ctrl3d::core::Component* current = m_document.findComponent(id);
                if (current == nullptr || current->placement.m[slot] == value) {
                    return;
                }
                std::vector<ctrl3d::core::Component> components = m_document.components();
                for (ctrl3d::core::Component& each : components) {
                    if (each.id == id) {
                        each.placement.m[slot] = value;
                    }
                }
                if (!applyAssembly(std::move(components), m_document.mates(), id, "Move component")) {
                    updateProperties();  // back to the value that holds
                }
            });
        });
    }
    if (component->fixed) {
        note(tr("The component is fixed; its position does not change."));
    }
    if (carrier != nullptr) {
        note(tr("Its position follows from the joint."));
    }
}

void MainWindow::newPart() {
    ++m_partCounter;
    addDocument(Document(DocumentType::Part, "Part" + std::to_string(m_partCounter)), QString());
    statusBar()->showMessage(tr("New part"), 3000);
}

void MainWindow::importStep() {
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Importing STEP needs a build with Open CASCADE."), 5000);
        return;
    }
    const QString path = QFileDialog::getOpenFileName(this, tr("Import STEP"), {},
                                                      tr("STEP (*.step *.stp *.STEP *.STP)"));
    if (path.isEmpty()) {
        return;
    }
    importStepFile(path);
}

MainWindow::StepChoice MainWindow::takeApartStep(const QString& path, QString& assembly) {
    if (!m_kernel->isExact() || !ctrl3d::geom::isStepAssembly(path.toStdString())) {
        return StepChoice::OneBody;
    }
    QMessageBox ask(QMessageBox::Question, tr("Import STEP"),
                    tr("%1 is an assembly of several parts. How should it be opened?").arg(QFileInfo(path).fileName()),
                    QMessageBox::Cancel, this);
    ask.setInformativeText(tr("Taken apart, every part is a file of its own with its name and colour and can be edited, moved and listed in a bill."));
    QPushButton* apart = ask.addButton(tr("Take apart"), QMessageBox::AcceptRole);
    QPushButton* whole = ask.addButton(tr("As one body"), QMessageBox::ActionRole);
    ask.setDefaultButton(apart);
    ask.exec();
    if (ask.clickedButton() == whole) {
        return StepChoice::OneBody;
    }
    if (ask.clickedButton() != apart) {
        return StepChoice::Cancelled;
    }
    // Beside the assembly it goes into, else beside the file.
    const QFileInfo info(path);
    const QDir folder = isAssembly() && !m_filePath.isEmpty() ? QFileInfo(m_filePath).dir() : info.dir();
    QString target = QFileDialog::getSaveFileName(this, tr("Save Assembly As"), folder.filePath(info.completeBaseName() + QStringLiteral(".ctrl3dasm")),
                                                  tr("ctrl3CAD assembly (*.ctrl3dasm)"));
    if (target.isEmpty()) {
        return StepChoice::Cancelled;
    }
    if (!target.endsWith(QStringLiteral(".ctrl3dasm"), Qt::CaseInsensitive)) {
        target += QStringLiteral(".ctrl3dasm");
    }
    statusBar()->showMessage(tr("Importing %1…").arg(path));
    QApplication::setOverrideCursor(Qt::WaitCursor);
    QApplication::processEvents();
    Document made;
    ctrl3d::geom::StepImportStats stats;
    std::string error;
    const bool ok = ctrl3d::geom::importStepAssembly(
        *m_kernel, path.toStdString(), target.toStdString(),
        [](const Document& each, const std::string& to, std::string& why) { return ctrl3d::io::save(each, to, why); }, made, stats, error);
    QApplication::restoreOverrideCursor();
    if (!ok) {
        QMessageBox::warning(this, tr("Import STEP"), tr("The file could not be imported:\n%1").arg(QString::fromStdString(error)));
        return StepChoice::Cancelled;
    }
    assembly = target;
    // After the window has shown it: that says something of its own.
    const QString said = tr("Taken apart: %1 different parts, %2 sub-assemblies, %3 placed.").arg(stats.parts).arg(stats.assemblies).arg(stats.components);
    QTimer::singleShot(0, this, [this, said] { statusBar()->showMessage(said, 12000); });
    return StepChoice::Apart;
}

void MainWindow::importStepFile(const QString& path, bool ask) {
    if (isAssembly()) {
        insertComponentFiles({path});  // in an assembly a STEP file is a component
        return;
    }
    if (ask) {
        QString assembly;
        switch (takeApartStep(path, assembly)) {
            case StepChoice::Cancelled: return;
            case StepChoice::Apart: openFile(assembly); return;
            case StepChoice::OneBody: break;
        }
    }
    if (m_activeSketch != 0) {
        finishSketch();
    }
    statusBar()->showMessage(tr("Loading %1…").arg(path));
    QApplication::setOverrideCursor(Qt::WaitCursor);
    QApplication::processEvents();

    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Import);
    command->setPath(path.toStdString());
    m_history.execute(m_document, std::move(command));
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    refreshAll(true);

    QApplication::restoreOverrideCursor();
    if (!m_shape.isNull()) {
        statusBar()->showMessage(tr("Imported: %1").arg(path), 5000);
    }
}

void MainWindow::exportStep() {
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Exporting STEP needs a build with Open CASCADE."), 5000);
        return;
    }
    if (isAssembly()) {
        // Every visible component in its place, with its name and colour, sub-assemblies as such.
        std::vector<std::string> errors;
        const auto& all = m_document.components();
        if (!m_assemblyBuilder || std::all_of(all.begin(), all.end(), [](const ctrl3d::core::Component& each) { return each.hidden; })) {
            statusBar()->showMessage(tr("Nothing to export: the assembly has no visible solids."), 5000);
            return;
        }
        const QString file = QFileDialog::getSaveFileName(this, tr("Export Assembly to STEP"), {},
                                                          tr("STEP (*.step *.stp)"));
        if (file.isEmpty()) {
            return;
        }
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const bool written = m_assemblyBuilder->exportStep(m_document, file.toStdString(), errors);
        QApplication::restoreOverrideCursor();
        statusBar()->showMessage(
            !written          ? tr("Export failed: %1").arg(file)
            : errors.empty()  ? tr("Saved: %1").arg(file)
                              : tr("Saved: %1 (some components are missing: %2)")
                                    .arg(file, QString::fromStdString(errors.front())),
            8000);
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Nothing to export: the model has no body."), 5000);
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, tr("Export STEP"), {},
                                                      tr("STEP (*.step *.stp)"));
    if (path.isEmpty()) {
        return;
    }
    // With the colour of the part and of the faces coloured one by one.
    const bool ok = m_kernel->exportStep(m_shape, path.toStdString(), ctrl3d::core::displayColor(m_document.appearance()),
                                         m_document.faceColors());
    statusBar()->showMessage(ok ? tr("Saved: %1").arg(path) : tr("Export failed: %1").arg(path),
                             5000);
}

void MainWindow::undo() {
    if (m_history.undo(m_document)) {
        refreshAll();
    }
}

void MainWindow::redo() {
    if (m_history.redo(m_document)) {
        refreshAll();
    }
}

void MainWindow::deleteSelected() {
    // Inside a sketch, Delete removes the selected line, circle or dimension.
    if (m_activeSketch != 0) {
        const Feature* feature = m_document.find(m_activeSketch);
        const Viewport::Entity entity = m_viewport->selectedEntity();
        if (feature == nullptr || !feature->sketch || entity.kind == Viewport::Entity::Kind::None) {
            statusBar()->showMessage(tr("With the Select tool click what you want to delete."), 4000);
            return;
        }
        Sketch sketch = *feature->sketch;
        switch (entity.kind) {
            case Viewport::Entity::Kind::Line:      ctrl3d::core::removeLine(sketch, entity.index); break;
            case Viewport::Entity::Kind::Circle:    ctrl3d::core::removeCircle(sketch, entity.index); break;
            case Viewport::Entity::Kind::Arc:       ctrl3d::core::removeArc(sketch, entity.index); break;
            case Viewport::Entity::Kind::Dimension: ctrl3d::core::removeConstraint(sketch, entity.index); break;
            case Viewport::Entity::Kind::None:      break;
        }
        m_viewport->clearEntity();
        execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
        return;
    }

    if (isAssembly()) {
        const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
        const std::vector<ctrl3d::core::MateId> chosenMates = selectedMates();
        const std::vector<ctrl3d::core::JointId> chosenJoints = selectedJoints();
        const std::vector<ctrl3d::core::PoseId> chosenPoses = selectedPoses();
        if (!chosenPoses.empty()) {
            std::vector<ctrl3d::core::Pose> poses = m_document.poses();
            std::erase_if(poses, [&](const ctrl3d::core::Pose& pose) {
                return std::find(chosenPoses.begin(), chosenPoses.end(), pose.id) != chosenPoses.end();
            });
            execute(std::make_unique<ctrl3d::core::SetPosesCommand>(std::move(poses), "Remove pose"));
            if (chosen.empty() && chosenMates.empty() && chosenJoints.empty()) {
                return;
            }
        }
        if (chosen.empty() && chosenMates.empty() && chosenJoints.empty()) {
            statusBar()->showMessage(tr("Select a component, a mate or a joint in the tree."), 4000);
            return;
        }
        if (!chosenJoints.empty()) {
            std::vector<ctrl3d::core::Joint> joints = m_document.joints();
            std::erase_if(joints, [&](const ctrl3d::core::Joint& joint) {
                return std::find(chosenJoints.begin(), chosenJoints.end(), joint.id) != chosenJoints.end();
            });
            execute(std::make_unique<ctrl3d::core::SetJointsCommand>(std::move(joints), "Remove joint"));
            if (chosen.empty() && chosenMates.empty()) {
                return;
            }
        }
        // A removed component takes its mates with it.
        const auto gone = [&](ctrl3d::core::ComponentId id) {
            return std::find(chosen.begin(), chosen.end(), id) != chosen.end();
        };
        std::vector<ctrl3d::core::Component> components;
        for (const ctrl3d::core::Component& component : m_document.components()) {
            if (!gone(component.id)) {
                components.push_back(component);
            }
        }
        std::vector<ctrl3d::core::Mate> mates;
        for (const ctrl3d::core::Mate& mate : m_document.mates()) {
            const bool chosenMate =
                std::find(chosenMates.begin(), chosenMates.end(), mate.id) != chosenMates.end();
            if (!chosenMate && !gone(mate.a.component) && !gone(mate.b.component)) {
                mates.push_back(mate);
            }
        }
        execute(std::make_unique<ctrl3d::core::SetAssemblyCommand>(std::move(components),
                                                                   std::move(mates), "Remove"));
        return;
    }
    const std::vector<FeatureId> ids = selectedFeatures();
    if (ids.empty()) {
        statusBar()->showMessage(tr("Select a feature in the tree."), 4000);
        return;
    }
    bool refused = false;
    for (const FeatureId id : ids) {
        if (!m_history.execute(m_document, std::make_unique<ctrl3d::core::RemoveFeatureCommand>(id))) {
            refused = true;
        }
    }
    refreshAll();
    if (refused) {
        statusBar()->showMessage(tr("The base planes and the origin cannot be deleted."), 4000);
    }
}

void MainWindow::exportStl() {
    // A printer shows every facet, so the body is split more finely than
    // for the screen.
    ctrl3d::geom::Mesh mesh;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    if (isAssembly()) {
        if (m_assemblyBuilder) {
            mesh = m_assemblyBuilder->build(m_document, ctrl3d::geom::printQuality()).mesh;
        }
    } else if (!m_shape.isNull()) {
        mesh = m_kernel->tessellate(m_shape, ctrl3d::geom::printQuality());
    }
    QApplication::restoreOverrideCursor();
    if (mesh.empty()) {
        statusBar()->showMessage(isAssembly() ? tr("Nothing to export: the assembly has no visible solids.")
                                              : tr("Nothing to export: the model has no body."),
                                 5000);
        return;
    }
    QString suggested = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                             : QFileInfo(m_filePath).completeBaseName();
    if (!m_filePath.isEmpty()) {
        suggested = QFileInfo(m_filePath).dir().filePath(suggested);
    }
    QString path = QFileDialog::getSaveFileName(this, tr("Export STL"), suggested + QStringLiteral(".stl"),
                                                tr("STL (*.stl)"));
    if (path.isEmpty()) {
        return;
    }
    if (QFileInfo(path).suffix().isEmpty()) {
        path += QStringLiteral(".stl");
    }
    const bool ok = ctrl3d::geom::writeStl(mesh, path.toStdString());
    statusBar()->showMessage(ok ? tr("Saved: %1 (%2 triangles, millimetres)")
                                      .arg(path)
                                      .arg(mesh.triangleCount())
                                : tr("Export failed: %1").arg(path),
                             8000);
}

// ---------------------------------------------------------------------------
// Confirming, measuring, the tree menu

void MainWindow::updateSketchState() {
    const auto state = m_viewport->sketchState();
    m_sketchStateLabel->setVisible(state.has_value());
    if (!state) {
        return;
    }
    QString text;
    QString colour;
    if (!state->valid) {
        text = tr("Sketch: a dimension or relation is broken");
        colour = QStringLiteral("#C62828");
    } else if (state->freedom == 0) {
        text = tr("Sketch fully defined");
        colour = QStringLiteral("#2E9E44");
    } else {
        text = tr("Sketch under defined: %1 free").arg(state->freedom);
        colour = QStringLiteral("#1565C0");
    }
    m_sketchStateLabel->setText(text);
    m_sketchStateLabel->setStyleSheet(QStringLiteral("QLabel { color: %1; font-weight: 600; }").arg(colour));
    m_sketchStateLabel->setToolTip(
        tr("Geometry that dimensions and relations hold in place is drawn dark; what can still "
           "move is blue. Dimension it from the origin or from the model until nothing is blue."));
}

void MainWindow::clearTreeSelection() {
    if (m_tree->selectedItems().isEmpty()) {
        return;
    }
    m_tree->clearSelection();
    m_tree->setCurrentItem(nullptr);
}

void MainWindow::updateConfirm() {
    const bool busy = m_activeSketch != 0 || m_viewport->measuring() ||
                      !m_tree->selectedItems().isEmpty() || m_viewport->hasSelectedFace() ||
                      !m_viewport->selectedEdges().empty();
    m_viewport->setConfirmVisible(busy);
}

void MainWindow::confirmAll() {
    hideContextBar();
    m_sheetPick = 0;
    showSheetHint(QString());
    m_pendingMate = {};
    m_pendingJoint = {};
    m_viewport->setMeasuring(false);
    if (m_activeSketch != 0) {
        finishSketch();
    }
    clearTreeSelection();
    m_viewport->clearSelection();
    updateSketchView();
    updateProperties();
    updateActions();
    statusBar()->clearMessage();
}

void MainWindow::toggleMeasuring() {
    const bool on = !m_viewport->measuring();
    if (on) {
        // The plain model, with nothing marked on it.
        hideContextBar();
        clearTreeSelection();
        m_viewport->clearSelection();
    }
    m_viewport->setMeasuring(on);
    if (on) {
        statusBar()->showMessage(
            tr("Measure: click an edge, a face or a corner; a second click gives the distance or "
               "the angle. Esc ends."));
    } else {
        statusBar()->clearMessage();
    }
}

void MainWindow::duplicateSelected() {
    if (isAssembly()) {
        // A copy of each chosen component, set a little aside so it can be seen.
        const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
        if (chosen.empty()) {
            return;
        }
        for (const ctrl3d::core::ComponentId id : chosen) {
            if (const ctrl3d::core::Component* source = m_document.findComponent(id)) {
                ctrl3d::core::Component copy = *source;
                copy.id = 0;
                copy.name.clear();  // named after its file again
                copy.fixed = false;
                m_history.execute(m_document,
                                  std::make_unique<ctrl3d::core::AddComponentCommand>(std::move(copy)));
            }
        }
        refreshAll();
        statusBar()->showMessage(tr("Copy added in the same place. Drag it or mate it."), 6000);
        return;
    }
    FeatureId last = 0;
    for (const FeatureId id : selectedFeatures()) {
        auto command = std::make_unique<ctrl3d::core::DuplicateFeatureCommand>(id);
        ctrl3d::core::DuplicateFeatureCommand* raw = command.get();
        if (m_history.execute(m_document, std::move(command))) {
            last = raw->featureId();
        }
    }
    refreshAll();
    if (last != 0) {
        selectFeature(last, false);
        statusBar()->showMessage(tr("Copy added at the end of the tree."), 5000);
    } else {
        statusBar()->showMessage(
            tr("Only sketches, reference planes and features made from sketches can be duplicated."),
            6000);
    }
}

void MainWindow::renameSelected() {
    const Feature* feature = m_document.find(selectedFeature());
    if (feature == nullptr) {
        return;
    }
    bool accepted = false;
    const QString name = QInputDialog::getText(this, tr("Rename"), tr("Name:"), QLineEdit::Normal,
                                               displayName(*feature), &accepted)
                             .trimmed();
    if (accepted && !name.isEmpty() && name != displayName(*feature)) {
        if (!execute(std::make_unique<ctrl3d::core::RenameFeatureCommand>(feature->id,
                                                                          name.toStdString()))) {
            statusBar()->showMessage(tr("This feature cannot be renamed."), 4000);
        }
    }
}

void MainWindow::suppressSelected(bool suppressed) {
    bool changed = false;
    for (const FeatureId id : selectedFeatures()) {
        changed = m_history.execute(m_document, std::make_unique<ctrl3d::core::SuppressFeatureCommand>(
                                                    id, suppressed)) || changed;
    }
    if (changed) {
        refreshAll();
    }
}

void MainWindow::showTreeMenu(const QPoint& position) {
    QTreeWidgetItem* item = m_tree->itemAt(position);
    if (isDrawing()) {
        if (item != nullptr && item->flags().testFlag(Qt::ItemIsSelectable)) {
            m_tree->clearSelection();
            item->setSelected(true);
            showDrawingMenu(item->data(0, Qt::UserRole).isValid() ? item->data(0, Qt::UserRole).toInt() : 0,
                            m_tree->viewport()->mapToGlobal(position));
        }
        return;
    }
    if (item == nullptr || !item->flags().testFlag(Qt::ItemIsSelectable)) {
        return;
    }
    // The menu is for the selection; a click outside it selects the item.
    if (!item->isSelected()) {
        m_tree->clearSelection();
        item->setSelected(true);
        m_tree->setCurrentItem(item);
    }
    QMenu menu(this);
    const auto add = [&](const QString& icon, const QString& text, std::function<void()> run,
                         bool enabled = true) {
        QAction* action = menu.addAction(icon.isEmpty() ? QIcon() : Icons::get(icon), text);
        action->setEnabled(enabled);
        // Run once the menu has closed, so that it may rebuild the tree.
        connect(action, &QAction::triggered, this, [this, run = std::move(run)] {
            QMetaObject::invokeMethod(this, run, Qt::QueuedConnection);
        });
    };

    if (isAssembly()) {
        if (selectedComponents().empty()) {
            if (selectedMates().empty()) {
                return;
            }
            add("x", tr("Delete"), [this] { deleteSelected(); });
            menu.exec(m_tree->viewport()->mapToGlobal(position));
            return;
        }
        add("folder-open", tr("Open Component"), [this] { openComponent(); });
        add("eye", tr("Hide / Show"), [this] { toggleComponentFlag(true); });
        add(QString(), tr("Fixed / Free"), [this] { toggleComponentFlag(false); });
        menu.addSeparator();
        add("copy", tr("Duplicate"), [this] { duplicateSelected(); });
        add("x", tr("Delete"), [this] { deleteSelected(); });
        menu.exec(m_tree->viewport()->mapToGlobal(position));
        return;
    }

    const std::vector<FeatureId> ids = selectedFeatures();
    const Feature* feature = ids.empty() ? nullptr : m_document.find(ids.front());
    if (feature == nullptr) {
        return;
    }
    const auto index = m_document.indexOf(feature->id);
    const bool base = index && *index < Document::kBaseFeatureCount;
    const bool single = ids.size() == 1;
    if (m_activeSketch != 0) {
        add("check", tr("Finish Sketch"), [this] { finishSketch(); });
        menu.addSeparator();
    }
    if (feature->sketch) {
        add("pencil", tr("Edit Sketch"), [this, id = feature->id] { startSketch(id); },
            single && feature->id != m_activeSketch);
    } else if (feature->type == FeatureType::Plane) {
        add("pencil", tr("Sketch on This Plane"), [this] { toggleSketch(); },
            single && m_activeSketch == 0);
    } else if (!base) {
        const bool editable =
            feature->type == FeatureType::Extrude || feature->type == FeatureType::Cut ||
            feature->type == FeatureType::Revolve || feature->type == FeatureType::Hole ||
            feature->type == FeatureType::Rib || feature->type == FeatureType::BaseFlange ||
            feature->type == FeatureType::StructuralMember || feature->type == FeatureType::Gear ||
            feature->type == FeatureType::EndCap || feature->type == FeatureType::Gusset ||
            feature->type == FeatureType::LinearPattern ||
            feature->type == FeatureType::CircularPattern || feature->type == FeatureType::Mirror;
        add("settings", tr("Edit Feature…"), [this, id = feature->id] {
            const auto found = m_items.find(id);
            if (found != m_items.end()) {
                editFeature(found->second);
            }
        }, single && editable && m_activeSketch == 0);
    }
    if (!base) {
        bool anySuppressed = false, canDuplicate = false;
        for (const FeatureId id : ids) {
            const Feature* each = m_document.find(id);
            anySuppressed = anySuppressed || (each != nullptr && each->suppressed);
            canDuplicate = canDuplicate || ctrl3d::core::DuplicateFeatureCommand::canDuplicate(m_document, id);
        }
        const bool idle = m_activeSketch == 0;
        add(QString(), tr("Rename…"), [this] { renameSelected(); }, single && idle);
        add("copy", tr("Duplicate"), [this] { duplicateSelected(); }, canDuplicate && idle);
        add(anySuppressed ? "eye" : QString(), anySuppressed ? tr("Unsuppress") : tr("Suppress"),
            [this, anySuppressed] { suppressSelected(!anySuppressed); }, idle);
        menu.addSeparator();
        add("x", tr("Delete"), [this] { deleteSelected(); }, idle);
    }
    if (menu.isEmpty()) {
        return;
    }
    menu.exec(m_tree->viewport()->mapToGlobal(position));
}

// ---------------------------------------------------------------------------
// Sketching

void MainWindow::toggleSketch() {
    if (m_activeSketch != 0) {
        finishSketch();
        return;
    }

    // Where to sketch: a selected face of the body, else a plane or sketch
    // selected in the tree, else the front plane.
    Sketch plane;
    if (const auto face = m_viewport->selectedFacePlane()) {
        plane = *face;
        // The sketch remembers its face and goes with it when the body changes.
        plane.supportFace = m_viewport->selectedFace();
    } else if (m_viewport->hasSelectedFace()) {
        statusBar()->showMessage(
            tr("A sketch needs a flat face."), 6000);
        updateActions();
        return;
    } else if (const Feature* feature = m_document.find(selectedFeature())) {
        if (feature->sketch) {
            startSketch(feature->id);  // edit the sketch selected in the tree
            return;
        }
        if (feature->name == "Top Plane") {
            plane.plane = SketchPlane::Top;
        } else if (feature->name == "Right Plane") {
            plane.plane = SketchPlane::Right;
        } else if (feature->type == FeatureType::Plane && !feature->params.empty()) {
            plane.frame = ctrl3d::core::planeFrameOf(*feature);  // a reference plane
        }
    }

    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        FeatureType::Sketch, "", std::map<std::string, double>{}, plane);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (!m_history.execute(m_document, std::move(command))) {
        updateActions();
        return;
    }
    startSketch(added->featureId());
}

void MainWindow::startSketch(FeatureId existing) {
    const Feature* feature = m_document.find(existing);
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    if (m_activeSketch != 0 && m_activeSketch != existing) {
        m_viewport->endSketch();
    }
    m_viewport->setMeasuring(false);
    m_activeSketch = existing;
    // What the sketch snaps to and is dimensioned from is the body it was
    // drawn on. When later features have changed the body since, that one
    // is built for the purpose.
    bool changedSince = false;
    bool past = false;
    for (const Feature& other : m_document.features()) {
        if (other.id == existing) {
            past = true;
        } else if (past && !other.sketch && m_document.isActive(other.id) && !other.suppressed) {
            changedSince = true;
        }
    }
    ctrl3d::geom::Mesh drawnOn;
    if (changedSince) {
        const ctrl3d::geom::Shape before =
            ctrl3d::geom::buildModel(*m_kernel, m_document, existing, &m_buildCache).shape;
        if (!before.isNull()) {
            drawnOn = m_kernel->tessellate(before, m_settings.meshQuality());
        }
    }
    m_viewport->setSketchBody(std::move(drawnOn));
    m_viewport->beginSketch(*feature->sketch);
    m_viewport->setSketchTool(feature->sketch->empty() ? Viewport::SketchTool::Line
                                                       : Viewport::SketchTool::None);
    refreshAll();
    m_viewport->zoomToFit();
    m_ribbon->setCurrentIndex(1);  // the Sketch tab
    statusBar()->showMessage(
        tr("Sketch: draw with Line, Rectangle or Circle. Enter sizes with Smart Dimension."));
}

void MainWindow::finishSketch() {
    if (m_activeSketch == 0) {
        return;
    }
    const FeatureId finished = m_activeSketch;
    const Feature* feature = m_document.find(finished);
    const bool closed = feature != nullptr && feature->sketch &&
                        !ctrl3d::core::findProfiles(*feature->sketch).empty();
    // Drawn for a sketched bend or a jog that is waiting for it: that goes on once the sketch is put away.
    const bool drawn = feature != nullptr && feature->sketch &&
                       (!feature->sketch->lines.empty() || !feature->sketch->circles.empty() || !feature->sketch->arcs.empty());
    const int bendNext = drawn ? m_bendAfterSketch : 0;
    m_bendAfterSketch = 0;
    showSheetHint(QString());
    if (bendNext == 3 && closed) {
        QTimer::singleShot(0, this, [this] { addForm(); });  // the outline of a form
    } else if (bendNext == 4) {
        QTimer::singleShot(0, this, [this] { addBaseFlange(); });  // the outline of the sheet itself
    } else if ((bendNext == 1 || bendNext == 2) && !feature->sketch->lines.empty()) {
        QTimer::singleShot(0, this, [this, bendNext] { addSketchedBend(bendNext == 2); });
    }
    m_activeSketch = 0;
    m_viewport->endSketch();
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    m_ribbon->setCurrentIndex(0);  // back to Features
    refreshAll();
    selectFeature(finished, false);  // ready for Extrude or Cut
    m_viewport->zoomToFit();
    statusBar()->showMessage(closed ? tr("The sketch is selected. Continue with Extrude or Cut.")
                                    : tr("The sketch has no closed profile and cannot be "
                                         "extruded yet."),
                             6000);
}

void MainWindow::chooseTool(Viewport::SketchTool tool) {
    // Outside a sketch the dimension tool measures the model.
    if (m_activeSketch == 0 && tool == Viewport::SketchTool::Dimension &&
        (m_viewport->measuring() || !m_viewport->mesh().empty())) {
        toggleMeasuring();
        return;
    }
    if (m_activeSketch == 0) {
        toggleSketch();
        if (m_activeSketch == 0) {
            updateActions();
            return;
        }
    }
    m_viewport->clearEntity();
    m_viewport->setSketchTool(tool);
    updateActions();
}

bool MainWindow::commitSketch(Sketch sketch) {
    if (m_activeSketch == 0) {
        return false;
    }
    if (!ctrl3d::core::solve(sketch)) {
        statusBar()->showMessage(
            tr("The change contradicts other dimensions or relations and was not applied."), 6000);
        updateProperties();
        return false;
    }
    return execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
}

void MainWindow::addRelation(ConstraintType type) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        statusBar()->showMessage(tr("Relations are added while a sketch is being edited."), 4000);
        return;
    }
    using Kind = Viewport::Entity::Kind;
    Viewport::Entity first = m_viewport->selectedEntity();
    Viewport::Entity second = m_viewport->secondEntity();
    const auto count = [&](Kind kind) {
        return (first.kind == kind ? 1 : 0) + (second.kind == kind ? 1 : 0);
    };
    const int lines = count(Kind::Line);
    const int circles = count(Kind::Circle);
    const int arcs = count(Kind::Arc);

    Sketch sketch = *feature->sketch;
    const auto add = [&](ConstraintType kind, int entity, int entity2) {
        for (const SketchConstraint& existing : sketch.constraints) {
            if (existing.type == kind && existing.entity == entity && existing.entity2 == entity2) {
                return;
            }
        }
        SketchConstraint constraint;
        constraint.type = kind;
        constraint.entity = entity;
        constraint.entity2 = entity2;
        sketch.constraints.push_back(constraint);
    };
    const std::size_t before = sketch.constraints.size();
    QString hint;
    switch (type) {
        case ConstraintType::Horizontal:
        case ConstraintType::Vertical:
            if (lines == 0) {
                hint = tr("With the Select tool click a line first.");
                break;
            }
            for (const Viewport::Entity& entity : {first, second}) {
                if (entity.kind != Kind::Line) {
                    continue;
                }
                // Horizontal replaces vertical on the same line and the other way round.
                const ConstraintType opposite = type == ConstraintType::Horizontal
                                                    ? ConstraintType::Vertical
                                                    : ConstraintType::Horizontal;
                std::erase_if(sketch.constraints, [&](const SketchConstraint& c) {
                    return c.type == opposite && c.entity == entity.index;
                });
                add(type, entity.index, -1);
            }
            break;
        case ConstraintType::Parallel:
        case ConstraintType::Perpendicular:
            if (lines != 2) {
                hint = tr("Select two lines: click the first, click the second with Shift.");
                break;
            }
            add(type, first.index, second.index);
            break;
        case ConstraintType::Equal:
            if (lines == 2) {
                add(ConstraintType::Equal, first.index, second.index);
            } else if (circles == 2) {
                add(ConstraintType::EqualRadius, first.index, second.index);
            } else {
                hint = tr("Select two lines or two circles (the second with Shift).");
            }
            break;
        case ConstraintType::Concentric:
            if (circles != 2) {
                hint = tr("Select two circles: click the first, click the second with Shift.");
                break;
            }
            add(type, first.index, second.index);
            break;
        case ConstraintType::PointOnLine: {
            if (lines != 2) {
                hint = tr("Select two lines: the first, whose end should be pulled in, and with "
                          "Shift the second, on which it should lie.");
                break;
            }
            // The end of the first line that is nearer to the second one.
            const ctrl3d::core::SketchLine& moved = sketch.lines[static_cast<std::size_t>(first.index)];
            const ctrl3d::core::SketchLine& target = sketch.lines[static_cast<std::size_t>(second.index)];
            const double ux = target.b.x - target.a.x, uy = target.b.y - target.a.y;
            const double length = std::max(std::hypot(ux, uy), 1e-12);
            const auto away = [&](const ctrl3d::core::Point2& p) {
                return std::abs((p.x - target.a.x) * -uy + (p.y - target.a.y) * ux) / length;
            };
            SketchConstraint onLine;
            onLine.type = ConstraintType::PointOnLine;
            onLine.entity = second.index;
            onLine.a.kind = away(moved.a) <= away(moved.b) ? ctrl3d::core::PointKind::LineStart
                                                           : ctrl3d::core::PointKind::LineEnd;
            onLine.a.index = first.index;
            sketch.constraints.push_back(onLine);
            break;
        }
        case ConstraintType::Tangent:
            if (lines != 1 || circles + arcs != 1) {
                hint = tr("Select a line and a circle or an arc (the second entity with Shift).");
                break;
            }
            if (first.kind != Kind::Line) {
                std::swap(first, second);
            }
            add(arcs == 1 ? ConstraintType::TangentArc : ConstraintType::Tangent, first.index,
                second.index);
            break;
        default:
            break;
    }
    if (!hint.isEmpty()) {
        statusBar()->showMessage(hint, 6000);
        return;
    }
    if (sketch.constraints.size() == before && type != ConstraintType::Horizontal &&
        type != ConstraintType::Vertical) {
        statusBar()->showMessage(tr("The sketch already has this relation."), 4000);
        return;
    }
    if (commitSketch(std::move(sketch))) {
        updateProperties();
    }
}

void MainWindow::filletSketchCorner() {
    const Feature* feature = m_document.find(m_activeSketch);
    using Kind = Viewport::Entity::Kind;
    const Viewport::Entity first = m_viewport->selectedEntity();
    const Viewport::Entity second = m_viewport->secondEntity();
    if (feature == nullptr || !feature->sketch || first.kind != Kind::Line ||
        second.kind != Kind::Line) {
        statusBar()->showMessage(
            tr("Corner fillet: with the Select tool click one line and, with Shift, the other."), 6000);
        return;
    }
    bool accepted = false;
    const double radius = askLength(this, tr("Corner Fillet"), tr("Radius (mm):"),
                                                  5.0, 0.001, 1000000.0, &accepted);
    if (!accepted) {
        return;
    }
    Sketch sketch = *feature->sketch;
    if (!ctrl3d::core::filletCorner(sketch, first.index, second.index, radius)) {
        statusBar()->showMessage(
            tr("The corner cannot be rounded: the lines must meet in one point and the radius "
               "must fit."),
            6000);
        return;
    }
    m_viewport->clearEntity();
    commitSketch(std::move(sketch));
}

// Construction lines help to draw and are left out of profiles.
void MainWindow::toggleConstruction() {
    const Feature* feature = m_document.find(m_activeSketch);
    using Kind = Viewport::Entity::Kind;
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    Sketch sketch = *feature->sketch;
    bool any = false;
    for (const Viewport::Entity& entity : {m_viewport->selectedEntity(), m_viewport->secondEntity()}) {
        if (entity.kind == Kind::Line && entity.index >= 0 &&
            entity.index < static_cast<int>(sketch.lines.size())) {
            ctrl3d::core::SketchLine& line = sketch.lines[static_cast<std::size_t>(entity.index)];
            line.construction = !line.construction;
            any = true;
        }
    }
    if (!any) {
        statusBar()->showMessage(tr("With the Select tool click a line first."), 6000);
        return;
    }
    commitSketch(std::move(sketch));
}

void MainWindow::mirrorSketch() {
    const Feature* feature = m_document.find(m_activeSketch);
    const Viewport::Entity axis = m_viewport->selectedEntity();
    if (feature == nullptr || !feature->sketch || axis.kind != Viewport::Entity::Kind::Line) {
        statusBar()->showMessage(
            tr("Mirror: with the Select tool click the line to mirror about, usually a construction line."),
            7000);
        return;
    }
    Sketch sketch = *feature->sketch;
    if (!ctrl3d::core::mirrorAbout(sketch, axis.index)) {
        return;
    }
    m_viewport->clearEntity();
    // The images carry no dimensions or relations of their own.
    execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
}

void MainWindow::offsetSketch() {
    const Feature* feature = m_document.find(m_activeSketch);
    using Kind = Viewport::Entity::Kind;
    const Viewport::Entity picked = m_viewport->selectedEntity();
    if (feature == nullptr || !feature->sketch || picked.kind == Kind::None ||
        picked.kind == Kind::Dimension) {
        statusBar()->showMessage(
            tr("Offset: with the Select tool click a line, arc or circle of a closed outline."), 7000);
        return;
    }
    const ctrl3d::core::EntityKind kind = picked.kind == Kind::Line     ? ctrl3d::core::EntityKind::Line
                                          : picked.kind == Kind::Circle ? ctrl3d::core::EntityKind::Circle
                                                                        : ctrl3d::core::EntityKind::Arc;
    const std::optional<ctrl3d::core::Loop> loop =
        ctrl3d::core::loopThrough(*feature->sketch, kind, picked.index);
    if (!loop) {
        statusBar()->showMessage(tr("What is selected is not part of a closed outline."), 7000);
        return;
    }
    bool accepted = false;
    const double distance = askLength(
        this, tr("Offset"), tr("Distance (mm, negative = inwards):"), 2.0, -100000.0, 100000.0, &accepted);
    if (!accepted || distance == 0.0) {
        return;
    }
    const std::optional<Sketch> copy = ctrl3d::core::offsetLoop(*loop, distance);
    if (!copy) {
        statusBar()->showMessage(
            tr("The outline cannot be offset that far, or it has a sharp corner at an arc."), 7000);
        return;
    }
    m_viewport->clearEntity();
    appendToSketch(*copy);
}

void MainWindow::appendToSketch(const Sketch& fragment) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    Sketch sketch = *feature->sketch;
    const int lineBase = static_cast<int>(sketch.lines.size());
    const int circleBase = static_cast<int>(sketch.circles.size());
    sketch.lines.insert(sketch.lines.end(), fragment.lines.begin(), fragment.lines.end());
    sketch.circles.insert(sketch.circles.end(), fragment.circles.begin(), fragment.circles.end());
    sketch.arcs.insert(sketch.arcs.end(), fragment.arcs.begin(), fragment.arcs.end());
    for (SketchConstraint constraint : fragment.constraints) {
        constraint.entity += constraint.type == ConstraintType::Diameter ? circleBase : lineBase;
        sketch.constraints.push_back(constraint);
    }
    // New geometry already satisfies its own constraints; no solve needed.
    execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
}

void MainWindow::placeDimension(SketchConstraint dimension) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    const double measured = dimension.value;
    // A dimension of something the others already settle would contradict
    // them or only repeat them: it goes in as a driven one, which shows the
    // size and holds nothing, without asking for a value.
    if (!ctrl3d::core::takesFreedom(*feature->sketch, dimension)) {
        dimension.driven = true;
        Sketch sketch = *feature->sketch;
        sketch.constraints.push_back(dimension);
        if (commitSketch(std::move(sketch))) {
            statusBar()->showMessage(
                tr("This is already settled by other dimensions and relations: the dimension was "
                   "added as a driven one (in brackets), which only shows the size."), 9000);
        }
        return;
    }
    bool accepted = false;
    double value = 0.0;
    const bool isAngle =
        dimension.type == ConstraintType::Angle || dimension.type == ConstraintType::EdgeAngle;
    if (isAngle) {
        value = QInputDialog::getDouble(this, tr("Dimension"), tr("Angle (°):"), measured, 0.01,
                                        179.99, 2, &accepted);
    } else {
        const QString label = dimension.type == ConstraintType::Diameter ? tr("Diameter (mm):")
                              : dimension.type == ConstraintType::Radius ? tr("Radius (mm):")
                              : dimension.type == ConstraintType::Length ? tr("Length (mm):")
                                                                         : tr("Distance (mm):");
        value = askLength(this, tr("Dimension"), label, measured, 0.001, 1000000.0, &accepted);
    }
    if (!accepted) {
        return;
    }
    dimension.value = value;
    Sketch sketch = *feature->sketch;

    // The first dimension of a new part: whatever size the shape was drawn
    // at, the whole sketch takes the size of this dimension, and fills the view.
    bool first = m_settings.fitFirstDimension && m_shape.isNull();
    for (const SketchConstraint& constraint : sketch.constraints) {
        first = first && !constraint.isDimension();
    }
    for (const Feature& other : m_document.features()) {
        first = first && (other.id == m_activeSketch || !other.sketch || other.sketch->empty());
    }
    if (first && !isAngle && measured > 1e-9) {
        const double factor = value / measured;
        ctrl3d::core::scaleSketch(sketch, factor);
        dimension.label.x *= factor;
        dimension.label.y *= factor;
    }
    sketch.constraints.push_back(dimension);
    if (commitSketch(std::move(sketch)) && first) {
        m_viewport->zoomToFit();
    }
}

void MainWindow::editDimension(int constraintIndex) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch || constraintIndex < 0 ||
        constraintIndex >= static_cast<int>(feature->sketch->constraints.size())) {
        return;
    }
    Sketch sketch = *feature->sketch;
    SketchConstraint& dimension = sketch.constraints[static_cast<std::size_t>(constraintIndex)];
    if (dimension.driven) {
        statusBar()->showMessage(
            tr("A driven dimension only shows the size. Change the dimensions that drive it, or "
               "untick Driven in the Parameters panel."), 8000);
        return;
    }
    bool accepted = false;
    const double value =
        dimension.type == ConstraintType::Angle || dimension.type == ConstraintType::EdgeAngle
            ? QInputDialog::getDouble(this, tr("Dimension"), tr("Angle (°):"), dimension.value, 0.01,
                                      179.99, 2, &accepted)
            : askLength(this, tr("Dimension"), tr("Value (mm):"), dimension.value, 0.001, 1000000.0,
                        &accepted);
    if (accepted) {
        dimension.value = value;
        commitSketch(std::move(sketch));
    }
}

void MainWindow::setEntitySize(Viewport::Entity entity, double value) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    const bool isLine = entity.kind == Viewport::Entity::Kind::Line;
    const bool isCircle = entity.kind == Viewport::Entity::Kind::Circle;
    const bool isArc = entity.kind == Viewport::Entity::Kind::Arc;
    if (!isLine && !isCircle && !isArc) {
        return;
    }
    Sketch sketch = *feature->sketch;
    const ConstraintType type = isLine ? ConstraintType::Length
                                : isArc ? ConstraintType::Radius : ConstraintType::Diameter;

    // Reuse the driving dimension of this entity when it has one.
    for (SketchConstraint& constraint : sketch.constraints) {
        if (constraint.type == type && constraint.entity == entity.index) {
            if (constraint.value == value) {
                return;
            }
            constraint.value = value;
            commitSketch(std::move(sketch));
            return;
        }
    }

    SketchConstraint dimension;
    dimension.type = type;
    dimension.entity = entity.index;
    dimension.value = value;
    if (isLine && entity.index < static_cast<int>(sketch.lines.size())) {
        const auto& line = sketch.lines[static_cast<std::size_t>(entity.index)];
        if (ctrl3d::core::measure(sketch, dimension) == value) {
            return;  // nothing changed
        }
        // Text beside the middle of the line, a little off it.
        const double dx = line.b.x - line.a.x, dy = line.b.y - line.a.y;
        const double length = std::max(std::hypot(dx, dy), 1e-9);
        dimension.label = {(line.a.x + line.b.x) / 2.0 + dy / length * 0.15 * length,
                           (line.a.y + line.b.y) / 2.0 - dx / length * 0.15 * length};
    } else if (isCircle && entity.index < static_cast<int>(sketch.circles.size())) {
        const auto& circle = sketch.circles[static_cast<std::size_t>(entity.index)];
        if (circle.radius * 2.0 == value) {
            return;
        }
        dimension.label = {circle.center.x + circle.radius * 1.5, circle.center.y + circle.radius * 1.2};
    } else if (isArc && entity.index < static_cast<int>(sketch.arcs.size())) {
        const auto& arc = sketch.arcs[static_cast<std::size_t>(entity.index)];
        if (ctrl3d::core::radiusOf(arc) == value) {
            return;
        }
        // Text beyond the middle of the arc.
        const double mx = (arc.a.x + arc.b.x) / 2.0 - arc.center.x;
        const double my = (arc.a.y + arc.b.y) / 2.0 - arc.center.y;
        dimension.label = {arc.center.x + mx * 1.6, arc.center.y + my * 1.6};
    } else {
        return;
    }
    sketch.constraints.push_back(dimension);
    commitSketch(std::move(sketch));
}

// ---------------------------------------------------------------------------
// Features

bool MainWindow::askSweep(bool cut, double& depth, bool& through, bool& flip) {
    QDialog dialog(this);
    dialog.setWindowTitle(cut ? tr("Cut") : tr("Extrude"));
    auto* form = new QFormLayout(&dialog);

    QDoubleSpinBox* spin = makeSpin(depth, &dialog);
    form->addRow(cut ? tr("Depth:") : tr("Height:"), spin);
    auto* throughBox = new QCheckBox(tr("Through all"), &dialog);
    throughBox->setChecked(through);
    if (cut) {
        form->addRow(throughBox);
        connect(throughBox, &QCheckBox::toggled, spin, &QWidget::setDisabled);
        spin->setDisabled(through);
    } else {
        throughBox->hide();
    }
    auto* flipBox = new QCheckBox(tr("Reverse direction"), &dialog);
    flipBox->setChecked(flip);
    form->addRow(flipBox);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    spin->setFocus();
    spin->selectAll();

    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    depth = spin->value();
    through = cut && throughBox->isChecked();
    flip = flipBox->isChecked();
    return true;
}

// The sketches a new feature is made from: the one being edited, else those
// selected, else the last sketch no feature uses yet. False, with a message,
// when there is none or one has no closed profile.
bool MainWindow::sketchesForFeature(std::vector<FeatureId>& sketchIds) {
    // Which sketches: the one being edited, else those selected in the tree
    // or in the view, else the last sketch that no feature uses yet.
    if (m_activeSketch != 0) {
        sketchIds.push_back(m_activeSketch);
    } else {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchIds.push_back(id);
            }
        }
    }
    if (sketchIds.empty()) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchIds.assign(1, feature.id);
            }
        }
    }
    if (sketchIds.empty()) {
        statusBar()->showMessage(tr("Draw a sketch first, or select one in the tree."), 5000);
        return false;
    }
    for (const FeatureId id : sketchIds) {
        const Feature* sketch = m_document.find(id);
        if (sketch == nullptr || !sketch->sketch ||
            ctrl3d::core::findProfiles(*sketch->sketch).empty()) {
            statusBar()->showMessage(
                tr("The sketch has no closed profile. The lines must follow one another back to "
                   "the start."),
                6000);
            return false;
        }
    }
    return true;
}

void MainWindow::sweep(bool cut) {
    std::vector<FeatureId> sketchIds;
    if (!sketchesForFeature(sketchIds)) {
        return;
    }
    if (cut && m_shape.isNull()) {
        statusBar()->showMessage(tr("Cut needs a body. Extrude something first."), 5000);
        return;
    }

    double depth = 10.0;
    bool through = false, flip = false;
    if (!askSweep(cut, depth, through, flip)) {
        return;
    }

    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    m_viewport->setStandardView(Viewport::StandardView::Isometric);

    std::map<std::string, double> params = {{ctrl3d::geom::kParamDepth, depth}};
    if (flip) {
        params[ctrl3d::geom::kParamFlip] = 1.0;
    }
    if (through) {
        params[ctrl3d::geom::kParamThrough] = 1.0;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        cut ? FeatureType::Cut : FeatureType::Extrude, "", std::move(params));
    command->setSketches(sketchIds);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// Measure: what is selected in the view, or the whole body when nothing is.
void MainWindow::measureSelection() {
    // Numbers in the unit of the settings: a length, an area (power 2), a volume (power 3).
    const auto number = [](double value, int decimals = 3, int power = 1) {
        return Units::format(value, power, Units::system() == Units::System::Imperial ? decimals + 1
                                                                                       : decimals);
    };
    QStringList lines;
    const ctrl3d::geom::Measurement measured = ctrl3d::geom::measure(
        m_viewport->mesh(), m_viewport->selectedFace(), m_viewport->selectedEdges());
    if (measured.edges == 1) {
        lines << tr("Edge length: %1 mm").arg(number(measured.edgeLength));
    } else if (measured.edges > 1) {
        lines << tr("Total length of %1 edges: %2 mm").arg(measured.edges).arg(number(measured.edgeLength));
    }
    const std::vector<int> faces = m_viewport->selectedFaces();
    if (faces.size() > 1) {
        // Several faces, selected with Shift: their areas added up.
        double total = 0.0;
        for (const int face : faces) {
            total += ctrl3d::geom::measure(m_viewport->mesh(), face, {}).faceArea;
        }
        lines << tr("Total area of %1 faces: %2 mm²").arg(faces.size()).arg(number(total, 2, 2));
    } else if (measured.hasFace) {
        lines << tr("Area: %1 mm²").arg(number(measured.faceArea, 2, 2));
    }
    if (measured.distance) {
        lines << (measured.hasFace ? tr("Smallest distance of the edge from the face: %1 mm")
                                   : tr("Smallest distance of the edges: %1 mm"))
                     .arg(number(*measured.distance));
    }
    if (lines.isEmpty()) {
        if (isAssembly() || m_shape.isNull()) {
            statusBar()->showMessage(
                tr("Select an edge or a face of the model. Shift adds more edges."), 6000);
            return;
        }
        const ctrl3d::geom::ShapeProperties body = m_kernel->properties(m_shape);
        lines << tr("Volume: %1 mm³").arg(number(body.volume, 2, 3))
              << tr("Surface: %1 mm²").arg(number(body.area, 2, 2))
              << tr("Centre of mass: X %1  Y %2  Z %3 mm")
                     .arg(number(body.center[0]), number(body.center[1]), number(body.center[2]))
              << tr("Mass: %1")
                     .arg(formatMass(ctrl3d::core::massGrams(m_document.appearance(), body.volume)));
    } else {
        lines << tr("Curved edges and faces are measured on the displayed mesh and come out "
                    "slightly short.");
    }
    for (QString& line : lines) {
        line = Units::retag(line);
    }
    statusBar()->showMessage(lines.front(), 10000);
    QMessageBox::information(this, tr("Measurement"), lines.join(QLatin1Char('\n')));
}

// The dialog of a hole. 'params' holds the present values and receives the
// chosen ones.
bool MainWindow::askHole(std::map<std::string, double>& params) {
    const auto value = [&](const char* key, double fallback) {
        const auto found = params.find(key);
        return found != params.end() ? found->second : fallback;
    };
    // Clearance holes for metric screws (medium fit), with the counterbore of
    // a socket head cap screw and the head of a 90 degree countersunk screw.
    struct Screw {
        const char* name;
        double bore, counterbore, counterboreDepth, countersink;
    };
    static const Screw screws[] = {
        {"M3", 3.4, 6.5, 3.4, 6.72},    {"M4", 4.5, 8.0, 4.6, 8.96},     {"M5", 5.5, 10.0, 5.7, 11.2},
        {"M6", 6.6, 11.0, 6.8, 13.44},  {"M8", 9.0, 15.0, 9.0, 17.92},   {"M10", 11.0, 18.0, 11.0, 22.4},
        {"M12", 13.5, 20.0, 13.0, 26.88}, {"M16", 17.5, 26.0, 17.5, 33.6}, {"M20", 22.0, 33.0, 21.5, 40.32},
    };

    QDialog dialog(this);
    dialog.setWindowTitle(tr("Hole"));
    auto* form = new QFormLayout(&dialog);
    auto* kind = new QComboBox(&dialog);
    kind->addItems({tr("Plain hole"), tr("Counterbore"), tr("Countersink")});
    kind->setCurrentIndex(std::clamp(static_cast<int>(std::lround(value(ctrl3d::geom::kParamHoleType, 0.0))), 0, 2));
    form->addRow(tr("Kind:"), kind);
    auto* screw = new QComboBox(&dialog);
    screw->addItem(tr("Own sizes"));
    for (const Screw& each : screws) {
        screw->addItem(QString::fromLatin1(each.name));
    }
    form->addRow(tr("For screw:"), screw);
    const auto spin = [&](double shown, double high) {
        auto* box = new LengthSpin(&dialog);
        box->setRange(0.01, high);
        box->setValue(shown);
        return box;
    };
    auto* diameter = spin(value(ctrl3d::geom::kParamDiameter, 6.6), 10000.0);
    form->addRow(tr("Diameter:"), diameter);
    // A tapped hole: the diameter is the size of the thread.
    auto* tapped = new QCheckBox(tr("Thread (tapped hole)"), &dialog);
    tapped->setChecked(value(ctrl3d::geom::kParamPitch, 0.0) > 0.0);
    form->addRow(tapped);
    auto* pitch = new LengthSpin(&dialog);
    pitch->setRange(0.05, 20.0);
    pitch->setValue(value(ctrl3d::geom::kParamPitch, 1.0));
    form->addRow(tr("Thread pitch:"), pitch);
    auto* through = new QCheckBox(tr("Through all"), &dialog);
    through->setChecked(value(ctrl3d::geom::kParamThrough, params.empty() ? 1.0 : 0.0) != 0.0);
    form->addRow(through);
    auto* depth = spin(value(ctrl3d::geom::kParamDepth, 10.0), 100000.0);
    form->addRow(tr("Depth:"), depth);
    auto* headDiameter = spin(value(ctrl3d::geom::kParamHeadDiameter, 11.0), 10000.0);
    form->addRow(tr("Head diameter:"), headDiameter);
    auto* headDepth = spin(value(ctrl3d::geom::kParamHeadDepth, 6.8), 10000.0);
    form->addRow(tr("Head depth:"), headDepth);
    auto* headAngle = new QDoubleSpinBox(&dialog);
    headAngle->setRange(1.0, 179.0);
    headAngle->setDecimals(1);
    headAngle->setSuffix(QStringLiteral("°"));
    headAngle->setValue(value(ctrl3d::geom::kParamHeadAngle, 90.0));
    form->addRow(tr("Countersink angle:"), headAngle);
    auto* flip = new QCheckBox(tr("Reverse direction"), &dialog);
    flip->setChecked(value(ctrl3d::geom::kParamFlip, 0.0) != 0.0);
    form->addRow(flip);

    // Only the fields the kind of hole uses can be edited.
    const auto refresh = [=] {
        depth->setEnabled(!through->isChecked());
        pitch->setEnabled(tapped->isChecked());
        headDiameter->setEnabled(kind->currentIndex() != 0);
        headDepth->setEnabled(kind->currentIndex() == 1);
        headAngle->setEnabled(kind->currentIndex() == 2);
    };
    const auto fill = [=] {
        const int chosen = screw->currentIndex() - 1;
        if (chosen < 0) {
            return;
        }
        const Screw& each = screws[chosen];
        const double nominal = std::atof(each.name + 1);
        diameter->setValue(tapped->isChecked() ? nominal : each.bore);
        if (tapped->isChecked()) {
            pitch->setValue(ctrl3d::core::coarsePitch(nominal));
        }
        if (kind->currentIndex() == 1) {
            headDiameter->setValue(each.counterbore);
            headDepth->setValue(each.counterboreDepth);
        } else if (kind->currentIndex() == 2) {
            headDiameter->setValue(each.countersink);
            headAngle->setValue(90.0);
        }
    };
    connect(kind, &QComboBox::currentIndexChanged, &dialog, [=] {
        fill();
        refresh();
    });
    connect(screw, &QComboBox::currentIndexChanged, &dialog, fill);
    connect(through, &QCheckBox::toggled, &dialog, refresh);
    connect(tapped, &QCheckBox::toggled, &dialog, [=] {
        fill();
        // A size the user typed: its coarse pitch, when it is a standard one.
        const double coarse = ctrl3d::core::coarsePitch(diameter->value());
        if (tapped->isChecked() && screw->currentIndex() == 0 && coarse > 0.0) {
            pitch->setValue(coarse);
        }
        refresh();
    });
    refresh();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }

    std::map<std::string, double> chosen = params;
    for (const char* key : {ctrl3d::geom::kParamThrough, ctrl3d::geom::kParamFlip,
                            ctrl3d::geom::kParamHeadDiameter, ctrl3d::geom::kParamHeadDepth,
                            ctrl3d::geom::kParamHeadAngle, ctrl3d::geom::kParamPitch}) {
        chosen.erase(key);
    }
    if (tapped->isChecked()) {
        chosen[ctrl3d::geom::kParamPitch] = pitch->value();
    }
    chosen[ctrl3d::geom::kParamHoleType] = kind->currentIndex();
    chosen[ctrl3d::geom::kParamDiameter] = diameter->value();
    chosen[ctrl3d::geom::kParamDepth] = depth->value();
    if (through->isChecked()) {
        chosen[ctrl3d::geom::kParamThrough] = 1.0;
    }
    if (flip->isChecked()) {
        chosen[ctrl3d::geom::kParamFlip] = 1.0;
    }
    if (kind->currentIndex() != 0) {
        chosen[ctrl3d::geom::kParamHeadDiameter] = headDiameter->value();
    }
    if (kind->currentIndex() == 1) {
        chosen[ctrl3d::geom::kParamHeadDepth] = headDepth->value();
    } else if (kind->currentIndex() == 2) {
        chosen[ctrl3d::geom::kParamHeadAngle] = headAngle->value();
    }
    Feature probe;
    probe.type = FeatureType::Hole;
    probe.params = chosen;
    std::string error;
    if (ctrl3d::geom::holeSection(probe, error).empty()) {
        statusBar()->showMessage(tr("The hole cannot be made: %1").arg(QString::fromStdString(error)), 7000);
        return false;
    }
    params = std::move(chosen);
    return true;
}

// Sweep: a profile sketch run along a path sketch. Loft: the profiles of
// several sketches joined into one solid. Both take the sketches selected in
// the tree.
void MainWindow::addSweepOrLoft(bool loft) {
    if (isAssembly()) {
        return;
    }
    std::vector<FeatureId> sketchIds;
    for (const FeatureId id : selectedFeatures()) {
        const Feature* feature = m_document.find(id);
        if (feature != nullptr && feature->sketch) {
            sketchIds.push_back(id);
        }
    }
    const auto closed = [&](FeatureId id) {
        return !ctrl3d::core::findProfiles(*m_document.find(id)->sketch).empty();
    };
    if (loft) {
        if (sketchIds.size() < 2 || !std::all_of(sketchIds.begin(), sketchIds.end(), closed)) {
            statusBar()->showMessage(
                tr("Loft: select in the tree two or more sketches with a closed profile, in the "
                   "order they follow one another (Shift adds more)."),
                8000);
            return;
        }
    } else {
        if (sketchIds.size() != 2 || (!closed(sketchIds[0]) && !closed(sketchIds[1]))) {
            statusBar()->showMessage(
                tr("Sweep: select in the tree the sketch with the closed profile and the sketch "
                   "with the path (the second with Shift)."),
                8000);
            return;
        }
        // The profile first; when both are closed, the one selected first.
        if (!closed(sketchIds[0])) {
            std::swap(sketchIds[0], sketchIds[1]);
        }
        if (!ctrl3d::core::findPath(*m_document.find(sketchIds[1])->sketch)) {
            statusBar()->showMessage(
                tr("The path must be one chain of lines and arcs that follow one another."), 8000);
            return;
        }
    }

    QDialog dialog(this);
    dialog.setWindowTitle(loft ? tr("Loft") : tr("Sweep"));
    auto* form = new QFormLayout(&dialog);
    QCheckBox* ruled = nullptr;
    if (loft) {
        ruled = new QCheckBox(tr("Straight faces between the sections"), &dialog);
        form->addRow(ruled);
    }
    auto* remove = new QCheckBox(tr("Remove material"), &dialog);
    remove->setEnabled(!m_shape.isNull());
    form->addRow(remove);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    std::map<std::string, double> params;
    if (remove->isChecked()) {
        params[ctrl3d::geom::kParamRevolveCut] = 1.0;
    }
    if (ruled != nullptr && ruled->isChecked()) {
        params[ctrl3d::geom::kParamRuled] = 1.0;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        loft ? FeatureType::Loft : FeatureType::Sweep, "", std::move(params));
    command->setSketches(sketchIds);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// Hole: drilled at the centre of every circle of the selected sketch.
void MainWindow::addHole() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    std::vector<FeatureId> sketchIds;
    if (!sketchesForFeature(sketchIds)) {
        return;
    }
    for (const FeatureId id : sketchIds) {
        const Feature* sketch = m_document.find(id);
        if (sketch == nullptr || !sketch->sketch || sketch->sketch->circles.empty()) {
            statusBar()->showMessage(
                tr("Draw a circle in the sketch wherever a hole should be; its size does not matter."), 8000);
            return;
        }
    }
    std::map<std::string, double> params;
    if (!askHole(params)) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Hole, "",
                                                                      std::move(params));
    command->setSketches(sketchIds);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// The dialog of a thread: the size, the pitch, the length and which way.
bool MainWindow::askThread(std::map<std::string, double>& params) {
    static const double sizes[] = {3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0};
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Thread"));
    auto* form = new QFormLayout(&dialog);
    auto* size = new QComboBox(&dialog);
    size->addItem(tr("Own sizes"));
    for (const double each : sizes) {
        size->addItem(QStringLiteral("M%1").arg(each));
    }
    form->addRow(tr("Size:"), size);
    auto* diameter = new LengthSpin(&dialog);
    diameter->setRange(0.5, 1000.0);
    diameter->setValue(8.0);
    form->addRow(tr("Diameter:"), diameter);
    auto* pitch = new LengthSpin(&dialog);
    pitch->setRange(0.05, 20.0);
    pitch->setValue(1.25);
    form->addRow(tr("Thread pitch:"), pitch);
    auto* length = new LengthSpin(&dialog);
    length->setRange(0.1, 100000.0);
    length->setValue(20.0);
    form->addRow(tr("Length:"), length);
    auto* internal = new QCheckBox(tr("Inside a bore (nut thread)"), &dialog);
    form->addRow(internal);
    auto* flip = new QCheckBox(tr("Reverse direction"), &dialog);
    form->addRow(flip);
    connect(size, &QComboBox::currentIndexChanged, &dialog, [=](int index) {
        if (index > 0) {
            diameter->setValue(sizes[index - 1]);
            pitch->setValue(ctrl3d::core::coarsePitch(sizes[index - 1]));
        }
    });
    size->setCurrentIndex(5);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    params[ctrl3d::geom::kParamDiameter] = diameter->value();
    params[ctrl3d::geom::kParamPitch] = pitch->value();
    params[ctrl3d::geom::kParamDepth] = length->value();
    params[ctrl3d::geom::kParamInternal] = internal->isChecked() ? 1.0 : 0.0;
    params[ctrl3d::geom::kParamFlip] = flip->isChecked() ? 1.0 : 0.0;
    return true;
}

// Thread: a helical groove at every circle of the sketch.
void MainWindow::addThread() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    std::vector<FeatureId> sketchIds;
    if (!sketchesForFeature(sketchIds)) {
        return;
    }
    for (const FeatureId id : sketchIds) {
        const Feature* sketch = m_document.find(id);
        if (sketch == nullptr || !sketch->sketch || sketch->sketch->circles.empty()) {
            statusBar()->showMessage(
                tr("Draw a circle in the sketch on the axis of the thread; its size does not matter."), 8000);
            return;
        }
    }
    std::map<std::string, double> params;
    if (!askThread(params)) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Thread, "",
                                                                      std::move(params));
    command->setSketches(sketchIds);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// Rib: a thin wall from the open line of a sketch to the body.
void MainWindow::addRib() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    // Which sketch: the one being edited, else the one selected, else the
    // last one that no feature uses yet.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchId = id;
                break;
            }
        }
    }
    if (sketchId == 0) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    const auto path = sketch != nullptr && sketch->sketch ? ctrl3d::core::findPath(*sketch->sketch)
                                                          : std::nullopt;
    if (!path || path->closed) {
        statusBar()->showMessage(
            tr("A rib needs a sketch with one open line (or chain of lines): the free edge of the "
               "rib, drawn from one wall of the body to another."), 9000);
        return;
    }
    bool accepted = false;
    const double thickness = askLength(this, tr("Rib"), tr("Thickness (mm):"), 5.0, 0.01, 100000.0,
                                       &accepted);
    if (!accepted) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
        m_ribbon->setCurrentIndex(0);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        FeatureType::Rib, "",
        std::map<std::string, double>{{ctrl3d::geom::kParamThickness, thickness}});
    command->setSketches({sketchId});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// ---------------------------------------------------------------------------
// Sheet metal

bool MainWindow::askFlange(std::map<std::string, double>& params, bool bent) {
    const auto value = [&](const char* key, double fallback) {
        const auto found = params.find(key);
        return found != params.end() ? found->second : fallback;
    };
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Base Flange"));
    auto* form = new QFormLayout(&dialog);
    const auto spin = [&](double shown, double low, double high) {
        auto* box = new LengthSpin(&dialog);
        box->setRange(low, high);
        box->setValue(shown);
        return box;
    };
    auto* thickness = spin(value(ctrl3d::geom::kParamThickness, 2.0), 0.01, 1000.0);
    form->addRow(tr("Sheet thickness:"), thickness);
    LengthSpin* radius = nullptr;
    LengthSpin* depth = nullptr;
    QDoubleSpinBox* kFactor = nullptr;
    QCheckBox* symmetric = nullptr;
    if (bent) {
        radius = spin(value(ctrl3d::geom::kParamRadius, 2.0), 0.0, 10000.0);
        form->addRow(tr("Bend radius:"), radius);
        depth = spin(value(ctrl3d::geom::kParamDepth, 50.0), 0.01, 100000.0);
        form->addRow(tr("Depth:"), depth);
    }
    {
        kFactor = new QDoubleSpinBox(&dialog);
        kFactor->setRange(0.0, 1.0);
        kFactor->setDecimals(3);
        kFactor->setSingleStep(0.01);
        kFactor->setValue(value(ctrl3d::geom::kParamKFactor, 0.44));
        kFactor->setToolTip(tr("Where through the thickness the sheet keeps its length in a bend: "
                               "0 inside, 1 outside. About 0.44 for steel."));
        form->addRow(tr("K-factor:"), kFactor);
        // A workshop knows its bend deduction, not a K-factor: worked out from that.
        auto* fromDeduction = new QPushButton(tr("From bend deduction..."), &dialog);
        fromDeduction->setAutoDefault(false);
        form->addRow(QString(), fromDeduction);
        connect(fromDeduction, &QPushButton::clicked, &dialog, [this, &dialog, thickness, &radius, kFactor] {
            QDialog ask(&dialog);
            ask.setWindowTitle(tr("K-factor from bend deduction"));
            auto* rows = new QFormLayout(&ask);
            auto* inside = new LengthSpin(&ask);
            inside->setRange(0.0, 10000.0);
            inside->setValue(radius != nullptr ? radius->value() : thickness->value());
            rows->addRow(tr("Inside radius of the bend:"), inside);
            auto* deduction = new LengthSpin(&ask);
            deduction->setRange(-1000.0, 10000.0);
            deduction->setValue(ctrl3d::core::deductionFromKFactor(thickness->value(), inside->value(), kFactor->value()));
            rows->addRow(tr("Bend deduction at 90°:"), deduction);
            auto* note = new QLabel(tr("The bend deduction is by how much the flat sheet is shorter than the two "
                                       "outside lengths of a piece bent at 90° added together."), &ask);
            note->setWordWrap(true);
            rows->addRow(note);
            auto* choice = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &ask);
            connect(choice, &QDialogButtonBox::accepted, &ask, &QDialog::accept);
            connect(choice, &QDialogButtonBox::rejected, &ask, &QDialog::reject);
            rows->addRow(choice);
            if (ask.exec() != QDialog::Accepted) {
                return;
            }
            if (const auto k = ctrl3d::core::kFactorFromDeduction(thickness->value(), inside->value(), deduction->value())) {
                kFactor->setValue(*k);
            } else {
                QMessageBox::information(&dialog, tr("K-factor from bend deduction"),
                                         tr("This bend deduction gives a K-factor outside 0 to 1 for this thickness "
                                            "and radius: check the values."));
            }
        });
    }
    if (bent) {
        symmetric = new QCheckBox(tr("Mid plane"), &dialog);
        symmetric->setChecked(value(ctrl3d::geom::kParamSymmetric, 0.0) != 0.0);
        form->addRow(symmetric);
    }
    auto* flip = new QCheckBox(tr("Material on the other side"), &dialog);
    flip->setChecked(value(ctrl3d::geom::kParamFlip, 0.0) != 0.0);
    form->addRow(flip);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    params[ctrl3d::geom::kParamThickness] = thickness->value();
    params[ctrl3d::geom::kParamKFactor] = kFactor->value();
    if (bent) {
        params[ctrl3d::geom::kParamRadius] = radius->value();
        params[ctrl3d::geom::kParamDepth] = depth->value();
        params[ctrl3d::geom::kParamSymmetric] = symmetric->isChecked() ? 1.0 : 0.0;
    }
    params[ctrl3d::geom::kParamFlip] = flip->isChecked() ? 1.0 : 0.0;
    return true;
}

// Base flange: the first feature of a sheet-metal part.
void MainWindow::addBaseFlange() {
    if (isAssembly()) {
        return;
    }
    // Which sketch: the one being edited, else the one selected, else the
    // last one that no feature uses yet.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchId = id;
                break;
            }
        }
    }
    if (sketchId == 0) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    if (sketch == nullptr || !sketch->sketch) {
        // Nothing drawn to make it from. A plate that is there as a plain solid is offered to be
        // made the sheet; else a sketch is opened to draw the sheet in.
        endSheetGuide();
        bool solid = false, sheet = false;
        for (const Feature& feature : m_document.features()) {
            solid = solid || (feature.type == FeatureType::Extrude && m_document.isActive(feature.id));
            sheet = sheet || (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id));
        }
        if (!sheet && solid && sheetFromSolid()) {
            return;
        }
        if (!sheet && !solid) {
            toggleSketch();
            if (m_activeSketch != 0) {
                m_bendAfterSketch = 4;
                showSheetHint(tr("Draw the outline of the sheet (a closed shape), or the sheet seen from its edge as "
                                 "a chain of lines, then confirm with the green tick."));
                return;
            }
        }
        statusBar()->showMessage(
            tr("A base flange needs a sketch: draw the sheet from its edge as a chain of lines, "
               "or the outline of a flat plate."), 9000);
        return;
    }
    const bool plate = !ctrl3d::core::findProfiles(*sketch->sketch).empty();
    if (!plate) {
        const auto path = ctrl3d::core::findPath(*sketch->sketch);
        std::string reason;
        ctrl3d::core::SheetParams probe;
        probe.thickness = 0.01;  // only the shape of the line is checked here
        probe.radius = 0.0;
        if (!path || !ctrl3d::core::sheetSection(*path, probe, &reason)) {
            statusBar()->showMessage(
                tr("A base flange needs one open chain of straight lines with sharp corners (the "
                   "sheet seen from its edge), or the closed outline of a flat plate."), 9000);
            return;
        }
    }
    std::map<std::string, double> params;
    if (!askFlange(params, !plate)) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::BaseFlange, "",
                                                                      std::move(params));
    command->setSketches({sketchId});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// Edge flange: a wall bent up from the selected edge of a plate.
// A plate that was extruded is a plain solid to the sheet metal commands. Offered to be made a
// sheet of: the same plate as a base flange, as thick as it was extruded deep.
bool MainWindow::sheetFromSolid() {
    const Feature* solid = nullptr;
    int others = 0;  // what else shapes the body
    for (const Feature& feature : m_document.features()) {
        if (!m_document.isActive(feature.id)) {
            continue;
        }
        if (feature.type == FeatureType::BaseFlange) {
            return true;
        }
        if (solid == nullptr && feature.type == FeatureType::Extrude) {
            solid = &feature;
        } else if (feature.type != FeatureType::Origin && feature.type != FeatureType::Plane &&
                   feature.type != FeatureType::Sketch) {
            ++others;
        }
    }
    if (solid == nullptr || others > 0) {
        // Not one plain extrude: a plate put together of more (a second extrude, cuts into its
        // outline, rounded corners) or brought in from a file is taken as it stands.
        auto plate = ctrl3d::geom::plateOfBody(*m_kernel, m_document);
        if (!plate) {
            return false;
        }
        if (QMessageBox::question(this, tr("Sheet Metal"),
                                  tr("This part is a plain solid, not a sheet yet. Make a sheet of its body as it "
                                     "is now (%1 %2 thick), so that it can be bent and unfolded? The features that "
                                     "made it are switched off and stay in the tree.")
                                      .arg(Units::format(plate->thickness), Units::suffix())) != QMessageBox::Yes) {
            return false;
        }
        if (!m_history.execute(m_document, std::make_unique<ctrl3d::core::SheetFromBodyCommand>(
                                               plate->made, plate->outline, plate->thickness, plate->flip))) {
            return false;
        }
        refreshAll(true);
        return true;
    }
    const auto valueOf = [&](const char* key) {
        const auto it = solid->params.find(key);
        return it != solid->params.end() ? it->second : 0.0;
    };
    const std::vector<FeatureId> drawn = ctrl3d::geom::sketchesOf(*solid);
    const Feature* outline = drawn.size() == 1 ? m_document.find(drawn.front()) : nullptr;
    const double depth = valueOf(ctrl3d::geom::kParamDepth);
    if (outline == nullptr || !outline->sketch || ctrl3d::core::findProfiles(*outline->sketch).empty() || depth <= 0.0) {
        return false;
    }
    if (QMessageBox::question(this, tr("Sheet Metal"),
                              tr("This part is a plain solid, not a sheet yet. Turn %1 (%2 %3 thick) into a sheet, "
                                 "so that it can be bent and unfolded?")
                                  .arg(QString::fromStdString(solid->name), Units::format(depth), Units::suffix())) !=
        QMessageBox::Yes) {
        return false;
    }
    std::map<std::string, double> params = {{ctrl3d::geom::kParamThickness, depth},
                                            {ctrl3d::geom::kParamFlip, valueOf(ctrl3d::geom::kParamFlip)}};
    if (valueOf(ctrl3d::geom::kParamSymmetric) != 0.0) {
        params[ctrl3d::geom::kParamSymmetric] = 1.0;
    }
    if (solid->params.count(ctrl3d::geom::kParamSketch) != 0) {
        params[ctrl3d::geom::kParamSketch] = valueOf(ctrl3d::geom::kParamSketch);
    }
    const FeatureId id = solid->id;
    if (!m_history.execute(m_document,
                           std::make_unique<ctrl3d::core::ConvertFeatureCommand>(id, FeatureType::BaseFlange, std::move(params)))) {
        return false;
    }
    refreshAll(true);
    return true;
}

void MainWindow::showSheetHint(const QString& text) {
    if (text.isEmpty()) {
        if (m_sheetHint != nullptr) {
            m_sheetHint->hide();
        }
        return;
    }
    if (m_sheetHint == nullptr) {
        m_sheetHint = new QLabel(m_viewport);
        m_sheetHint->setStyleSheet(QStringLiteral("QLabel { background: #202020; color: white; border-radius: 6px; "
                                                  "padding: 8px 14px; font-weight: 600; }"));
        m_sheetHint->setAttribute(Qt::WA_TransparentForMouseEvents);
        m_sheetHint->setWordWrap(true);
        m_sheetHint->setAlignment(Qt::AlignCenter);
    }
    m_sheetHint->setText(text);
    m_sheetHint->setMaximumWidth(std::max(240, m_viewport->width() - 80));
    m_sheetHint->adjustSize();
    m_sheetHint->move(std::max(8, (m_viewport->width() - m_sheetHint->width()) / 2), 56);
    m_sheetHint->show();
    m_sheetHint->raise();
}

void MainWindow::endSheetGuide() {
    m_sheetPick = 0;
    showSheetHint(QString());
}

void MainWindow::addEdgeFlange(bool hem) {
    if (isAssembly() || m_activeSketch != 0) {
        return;
    }
    // Clicked again while it waits for an edge: walls all round are asked about below.
    const bool asked = m_sheetPick == (hem ? 2 : 1);
    endSheetGuide();
    // The sheet: the base flange of the part.
    const Feature* base = nullptr;
    sheetFromSolid();
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id)) {
            base = &feature;
        }
    }
    if (base == nullptr) {
        statusBar()->showMessage(tr("This needs a sheet: make one with Base Flange first, from the closed outline "
                                    "of a plate or from a chain of lines, the sheet seen from its edge."), 10000);
        return;
    }
    const std::vector<int> edges = m_viewport->selectedEdges();
    const ctrl3d::geom::Mesh& mesh = m_viewport->mesh();
    // Every chosen edge must be one a wall can stand on: a straight outer
    // edge of the plate, or the free end of a wall.
    const std::vector<ctrl3d::geom::SheetEdge> candidates = ctrl3d::geom::sheetEdgesOf(m_document);
    struct Picked {
        ctrl3d::geom::SheetEdge edge;
        double side = 0.0;
        double gapStart = 0.0, gapEnd = 0.0;  // a picked piece of the edge: how far its ends are from the edge's
    };
    std::vector<Picked> picked;
    if (edges.empty() && !asked) {
        // Nothing chosen yet: it waits for the edge to be clicked, and says so over the model.
        m_sheetPick = hem ? 2 : 1;
        showSheetHint(hem ? tr("Click the edge of the sheet that is to be folded back.")
                          : tr("Click the edge of the sheet where the wall is to stand."));
        return;
    }
    if (edges.empty()) {
        // Nothing chosen: walls all round the plate, a box in one step.
        std::vector<Picked> around;
        for (const ctrl3d::geom::SheetEdge& candidate : candidates) {
            if (candidate.parent == 0 && candidate.chainEnd == 0 && candidate.chainPiece == 0 && !candidate.round && !candidate.opening) {
                around.push_back({candidate, candidate.upperSide});
            }
        }
        if (hem || around.empty() ||
            QMessageBox::question(this, tr("Edge Flange"),
                                  tr("No edge is chosen. Put walls on all %1 straight sides of the plate?")
                                      .arg(around.size())) != QMessageBox::Yes) {
            statusBar()->showMessage(tr("Click a straight outer edge of the plate first, then %1. With Shift "
                                        "several edges can be chosen at once.").arg(hem ? tr("Hem") : tr("Edge Flange")), 9000);
            return;
        }
        picked = around;
    }
    for (const int edge : edges) {
        if (edge < 0 || edge >= static_cast<int>(mesh.edges.size()) || mesh.edges[static_cast<std::size_t>(edge)].size() < 6) {
            continue;
        }
        const std::vector<float>& line = mesh.edges[static_cast<std::size_t>(edge)];
        const std::size_t last = line.size() - 3;
        const QVector3D p(line[0], line[1], line[2]);
        const QVector3D q(line[last], line[last + 1], line[last + 2]);
        for (const ctrl3d::geom::SheetEdge& candidate : candidates) {
            const QVector3D up(static_cast<float>(candidate.up[0]), static_cast<float>(candidate.up[1]),
                               static_cast<float>(candidate.up[2]));
            const QVector3D a(static_cast<float>(candidate.a[0]), static_cast<float>(candidate.a[1]),
                              static_cast<float>(candidate.a[2]));
            const QVector3D b(static_cast<float>(candidate.b[0]), static_cast<float>(candidate.b[1]),
                              static_cast<float>(candidate.b[2]));
            bool taken = false;
            for (int face = 0; candidate.round && face < 2 && !taken; ++face) {
                // A round side: the picked edge is that arc, end to end, on one of the two faces.
                const QVector3D lift = up * static_cast<float>(face == 0 ? 0.0 : candidate.thickness);
                const QVector3D middle(static_cast<float>(candidate.centre[0]), static_cast<float>(candidate.centre[1]),
                                       static_cast<float>(candidate.centre[2]));
                bool on = true;
                for (std::size_t k = 0; on && k + 2 < line.size(); k += 3) {
                    const QVector3D at = QVector3D(line[k], line[k + 1], line[k + 2]) - middle - lift;
                    on = std::abs(QVector3D::dotProduct(at, up)) < 0.02f &&
                         std::abs(at.length() - static_cast<float>(candidate.radius)) < 0.02f;
                }
                const bool ends = ((p - a - lift).length() < 0.05f && (q - b - lift).length() < 0.05f) ||
                                  ((p - b - lift).length() < 0.05f && (q - a - lift).length() < 0.05f) ||
                                  ((a - b).length() < 1e-6f && (p - q).length() < 0.05f);
                if (on && ends) {
                    picked.push_back({candidate, face == 0 ? candidate.lowerSide : candidate.upperSide});
                    taken = true;
                }
            }
            for (int face = 0; !candidate.round && face < 2 && !taken; ++face) {
                // The picked edge lies on the candidate: all of it, or a piece
                // left of it by a wall or a cut; then the wall goes on that piece.
                const QVector3D lift = up * static_cast<float>(face == 0 ? 0.0 : candidate.thickness);
                const QVector3D from = a + lift;
                const float length = (b - a).length();
                if (length < 1e-6f) {
                    continue;
                }
                const QVector3D along = (b - a) / length;
                const float atP = QVector3D::dotProduct(p - from, along), atQ = QVector3D::dotProduct(q - from, along);
                const float offP = (p - from - along * atP).length(), offQ = (q - from - along * atQ).length();
                const float low = std::min(atP, atQ), high = std::max(atP, atQ);
                if (offP < 0.02f && offQ < 0.02f && low > -0.02f && high < length + 0.02f && high - low > 0.05f) {
                    Picked one{candidate, face == 0 ? candidate.lowerSide : candidate.upperSide};
                    one.gapStart = low > 0.02f ? static_cast<double>(low) : 0.0;
                    one.gapEnd = length - high > 0.02f ? static_cast<double>(length - high) : 0.0;
                    picked.push_back(one);
                    taken = true;
                }
            }
            if (taken) {
                break;
            }
        }
    }
    if (picked.empty()) {
        statusBar()->showMessage(tr("Nothing can be bent up from the chosen edge. It can be a straight or round outer "
                                    "side of a plate, the edge at either end or along a straight piece of a sheet "
                                    "drawn from its edge, or the long edge at the free end of a wall; not a hole or "
                                    "the side of a wall."), 12000);
        return;
    }
    const double thickness = paramOr(*base, ctrl3d::geom::kParamThickness, 2.0);
    QDialog dialog(this);
    dialog.setWindowTitle(hem ? tr("Hem") : tr("Edge Flange"));
    auto* form = new QFormLayout(&dialog);
    auto* height = new LengthSpin(&dialog);
    height->setRange(0.01, 100000.0);
    height->setValue(QSettings().value(hem ? QStringLiteral("sheet/hemLength") : QStringLiteral("sheet/edgeFlangeHeight"),
                                       hem ? 10.0 : 20.0).toDouble());
    form->addRow(hem ? tr("Length of the fold:") : tr("Height:"), height);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(1.0, 175.0);
    angle->setDecimals(2);
    angle->setValue(90.0);
    auto* radius = new LengthSpin(&dialog);
    radius->setRange(hem ? 0.1 : 0.0, 10000.0);
    // For a hem the field is the gap between the two layers; the bend radius is half of it.
    radius->setValue(hem ? QSettings().value(QStringLiteral("sheet/hemGap"), 0.5).toDouble() : thickness);
    // A hem folds flat on the sheet, comes back to it as a teardrop, or only curls: a rolled edge.
    auto* hemKind = new QComboBox(&dialog);
    hemKind->addItem(tr("Open hem: folded flat, with a gap"), 0);
    hemKind->addItem(tr("Teardrop hem: round fold, the end comes back to the sheet"), 1);
    hemKind->addItem(tr("Rolled edge: the edge only curls"), 2);
    hemKind->setCurrentIndex(std::clamp(QSettings().value(QStringLiteral("sheet/hemKind"), 0).toInt(), 0, 2));
    auto* curlRadius = new LengthSpin(&dialog);
    curlRadius->setRange(0.05, 10000.0);
    curlRadius->setValue(QSettings().value(QStringLiteral("sheet/curlRadius"), std::max(1.0, thickness)).toDouble());
    auto* curlAngle = new QDoubleSpinBox(&dialog);
    curlAngle->setDecimals(2);
    curlAngle->setRange(181.0, ctrl3d::core::kMostWallAngle);
    // A teardrop's straight end as long as brings it back down to the sheet.
    auto* toSheet = new QCheckBox(tr("Length by itself: the end comes back to the sheet"), &dialog);
    toSheet->setChecked(QSettings().value(QStringLiteral("sheet/teardropToSheet"), true).toBool());
    if (hem) {
        angle->setValue(180.0);
        angle->hide();
        form->insertRow(0, tr("Kind:"), hemKind);
        form->addRow(tr("Gap between the layers:"), radius);
        form->addRow(tr("Inside radius:"), curlRadius);
        form->addRow(tr("Angle (°):"), curlAngle);
        form->addRow(toSheet);
        const auto show = [form, hemKind, height, radius, curlRadius, curlAngle, toSheet] {
            const int kind = hemKind->currentData().toInt();
            form->setRowVisible(height, kind == 0 || (kind == 1 && !toSheet->isChecked()));
            form->setRowVisible(toSheet, kind == 1);
            // Rows came and went: the window takes the height it needs again.
            QTimer::singleShot(0, form->parentWidget(), [form] { form->parentWidget()->adjustSize(); });
            form->setRowVisible(radius, kind == 0);
            form->setRowVisible(curlRadius, kind != 0);
            form->setRowVisible(curlAngle, kind != 0);
        };
        connect(hemKind, &QComboBox::activated, &dialog, [show, hemKind, curlAngle] {
            curlAngle->setValue(hemKind->currentData().toInt() == 2 ? 270.0 : 210.0);
            show();
        });
        connect(toSheet, &QCheckBox::toggled, &dialog, show);
        curlAngle->setValue(hemKind->currentData().toInt() == 2 ? 270.0 : 210.0);
        show();
    } else {
        hemKind->hide();
        curlRadius->hide();
        curlAngle->hide();
        toSheet->hide();
        form->addRow(tr("Angle (°):"), angle);
        form->addRow(tr("Bend radius:"), radius);
    }
    auto* reverse = new QCheckBox(tr("To the other side"), &dialog);
    form->addRow(reverse);
    auto* closeCorners = new QCheckBox(tr("Close corners to neighbouring walls"), &dialog);
    closeCorners->setChecked(QSettings().value(QStringLiteral("sheet/closeCorners"), true).toBool());
    closeCorners->setToolTip(tr("Where the next side of the plate already has a wall bent the same way, this wall "
                                "runs on to that wall's outer face, so that no gap is left in the corner."));
    if (!hem) {
        form->addRow(closeCorners);
    } else {
        closeCorners->hide();
    }
    // Where the wall stands across the side of a plate.
    auto* position = new QComboBox(&dialog);
    position->addItem(tr("Material inside: outer face flush with the edge"), 1);
    position->addItem(tr("Material outside: inner face flush with the edge"), 2);
    position->addItem(tr("Bend outside: the bend starts at the edge"), 0);
    position->setCurrentIndex(std::max(0, position->findData(QSettings().value(QStringLiteral("sheet/flangePosition"), 1).toInt())));
    // A sheet drawn from its edge (L, U) has no sides to set a wall flush with.
    bool plateSheet = false;
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id)) {
            plateSheet = feature.params.count(ctrl3d::geom::kParamDepth) == 0;
        }
    }
    bool onPlate = false;
    for (const Picked& one : picked) {
        onPlate = onPlate || (one.edge.parent == 0 && one.edge.chainEnd == 0 && one.edge.chainPiece == 0) ||
                  (plateSheet && one.edge.parent != 0 && one.edge.wallSide == 0);
    }
    auto* relief = new LengthSpin(&dialog);
    relief->setRange(0.0, 1000.0);
    relief->setValue(QSettings().value(QStringLiteral("sheet/relief"), 0.0).toDouble());
    relief->setToolTip(tr("For a wall set flush with the edge: how wide the plate is cut away beside each end of "
                          "the bend that is not at a corner. 0 leaves a slit of no width."));
    auto* hemFlush = new QCheckBox(tr("Outside flush with the edge"), &dialog);
    hemFlush->setChecked(QSettings().value(QStringLiteral("sheet/hemFlush"), false).toBool());
    hemFlush->setToolTip(tr("The fold is set back into the sheet, so that the part is no wider than the sheet was. "
                            "Otherwise the fold starts at the edge and the part is wider by it."));
    if (!hem && onPlate) {
        form->addRow(tr("Position:"), position);
        form->addRow(tr("Relief width:"), relief);
    } else {
        position->hide();
        relief->hide();
    }
    if (hem && onPlate) {
        form->addRow(hemFlush);
    } else {
        hemFlush->hide();
    }
    const bool piece = picked.size() == 1;
    auto* gapStart = new LengthSpin(&dialog);
    gapStart->setRange(-100000.0, 100000.0);
    gapStart->setValue(piece ? picked.front().gapStart : 0.0);
    form->addRow(tr("Gap at one end:"), gapStart);
    auto* gapEnd = new LengthSpin(&dialog);
    gapEnd->setRange(-100000.0, 100000.0);
    gapEnd->setValue(piece ? picked.front().gapEnd : 0.0);
    form->addRow(tr("Gap at the other end:"), gapEnd);
    // Ends cut at a slant, so that walls or lips meeting in a corner do not run into each other.
    auto* mitreStart = new QDoubleSpinBox(&dialog);
    auto* mitreEnd = new QDoubleSpinBox(&dialog);
    for (QDoubleSpinBox* spin : {mitreStart, mitreEnd}) {
        spin->setRange(0.0, 85.0);
        spin->setDecimals(2);
        spin->setValue(0.0);
    }
    form->addRow(tr("Mitre at one end (°):"), mitreStart);
    form->addRow(tr("Mitre at the other end (°):"), mitreEnd);
    // A lip turned in from the end of every wall, mitred where two of them meet at a corner.
    auto* lip = new LengthSpin(&dialog);
    lip->setRange(0.0, 10000.0);
    lip->setValue(0.0);
    lip->setToolTip(tr("Adds a second wall of this height on the end of each wall, turned inwards. Where walls on "
                       "neighbouring sides of the plate meet at a square corner, the lips are mitred at 45°. "
                       "0 adds none."));
    if (!hem) {
        form->addRow(tr("Return lip:"), lip);
    } else {
        lip->hide();
    }
    auto* hint = new QLabel(hem ? tr("The length is measured from the rounded edge of the fold to its end. A gap at "
                                     "an end makes the fold shorter than its edge, a negative one longer. Folds "
                                     "that meet in a corner give way to each other by themselves.")
                                : tr("The height is measured outside, from the far face of what the wall stands "
                                     "on to its end. A gap at an end makes the wall narrower than its edge; a "
                                     "negative gap makes it longer, to close a corner."),
                            &dialog);
    hint->setWordWrap(true);
    form->addRow(hint);
    // A round side takes the wall whole and plain: what does not apply there is not asked.
    bool allRound = !picked.empty();
    for (const Picked& one : picked) {
        allRound = allRound && one.edge.round;
    }
    if (allRound) {
        for (QWidget* row : std::initializer_list<QWidget*>{closeCorners, position, relief, hemFlush, gapStart, gapEnd,
                                                            mitreStart, mitreEnd, lip, hint}) {
            if (form->indexOf(row) >= 0) {
                form->setRowVisible(row, false);
            }
        }
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    QSettings().setValue(hem ? QStringLiteral("sheet/hemLength") : QStringLiteral("sheet/edgeFlangeHeight"),
                         height->value());
    const int kind = hem ? hemKind->currentData().toInt() : 0;
    if (hem) {
        QSettings().setValue(QStringLiteral("sheet/hemGap"), radius->value());
        QSettings().setValue(QStringLiteral("sheet/hemKind"), kind);
        if (kind != 0) {
            QSettings().setValue(QStringLiteral("sheet/curlRadius"), curlRadius->value());
        }
        if (kind == 1) {
            QSettings().setValue(QStringLiteral("sheet/teardropToSheet"), toSheet->isChecked());
        }
        if (onPlate) {
            QSettings().setValue(QStringLiteral("sheet/hemFlush"), hemFlush->isChecked());
        }
    } else {
        QSettings().setValue(QStringLiteral("sheet/closeCorners"), closeCorners->isChecked());
        if (onPlate) {
            QSettings().setValue(QStringLiteral("sheet/flangePosition"), position->currentData().toInt());
            QSettings().setValue(QStringLiteral("sheet/relief"), relief->value());
        }
    }
    FeatureId lastId = 0;
    int mitredCorners = 0;
    for (const Picked& one : picked) {
        const double length = std::sqrt((one.edge.b[0] - one.edge.a[0]) * (one.edge.b[0] - one.edge.a[0]) +
                                        (one.edge.b[1] - one.edge.a[1]) * (one.edge.b[1] - one.edge.a[1]) +
                                        (one.edge.b[2] - one.edge.a[2]) * (one.edge.b[2] - one.edge.a[2]));
        const double before = gapStart->value() + (piece ? 0.0 : one.gapStart);
        const double after = gapEnd->value() + (piece ? 0.0 : one.gapEnd);
        // Flush with the side only where that can be: a square wall on a side of a plate.
        // Flush only where that can be: a square wall on a side of a plate, or on
        // the whole end of a wall of a plate.
        const bool wallEnd = plateSheet && one.edge.parent != 0 && one.edge.wallSide == 0 &&
                             std::abs(before) < 1e-9 && std::abs(after) < 1e-9;
        const bool flush = !hem && ((one.edge.parent == 0 && one.edge.chainEnd == 0 && one.edge.chainPiece == 0) || wallEnd) &&
                           std::abs(angle->value() - 90.0) < 1e-6;
        const bool flushHem = hem && hemFlush->isChecked() && !one.edge.round &&
                              ((one.edge.parent == 0 && one.edge.chainEnd == 0 && one.edge.chainPiece == 0) || wallEnd);
        // A rolled edge has nothing straight after its curl.
        const double hemHeight = kind == 2 ? curlRadius->value() + one.edge.thickness : height->value();
        if (!one.edge.round && before + after >= length - 1e-6) {
            statusBar()->showMessage(tr("The gaps are as long as the edge (%1 %2): nothing of the wall is left. "
                                        "Make them smaller.").arg(Units::format(length), Units::suffix()), 10000);
            continue;
        }
        std::map<std::string, double> params = {{ctrl3d::geom::kParamEdgeAx, one.edge.a2.x},
                                                {ctrl3d::geom::kParamEdgeAy, one.edge.a2.y},
                                                {ctrl3d::geom::kParamEdgeBx, one.edge.b2.x},
                                                {ctrl3d::geom::kParamEdgeBy, one.edge.b2.y},
                                                {ctrl3d::geom::kParamParent, static_cast<double>(one.edge.parent)},
                                                {ctrl3d::geom::kParamChainEnd, static_cast<double>(one.edge.chainEnd)},
                                                {ctrl3d::geom::kParamWallSide, static_cast<double>(one.edge.wallSide)},
                                                {ctrl3d::geom::kParamStart, before},
                                                {ctrl3d::geom::kParamEnd, after},
                                                {ctrl3d::geom::kParamPosition,
                                                 flush ? static_cast<double>(position->currentData().toInt()) : flushHem ? 1.0 : 0.0},
                                                {ctrl3d::geom::kParamRelief, flush ? relief->value() : 0.0},
                                                {ctrl3d::geom::kParamMitreStart, mitreStart->value()},
                                                {ctrl3d::geom::kParamMitreEnd, mitreEnd->value()},
                                                {ctrl3d::geom::kParamSide, one.side},
                                                {ctrl3d::geom::kParamHeight, hem ? hemHeight : height->value()},
                                                {ctrl3d::geom::kParamAngle,
                                                 !hem ? angle->value() : kind == 0 ? 180.0 : curlAngle->value()},
                                                {ctrl3d::geom::kParamRadius,
                                                 !hem ? radius->value() : kind == 0 ? radius->value() / 2.0 : curlRadius->value()},
                                                {ctrl3d::geom::kParamCloseCorners,
                                                 !hem && closeCorners->isChecked() ? 1.0 : 0.0},
                                                {ctrl3d::geom::kParamReverse, reverse->isChecked() ? 1.0 : 0.0}};
        if (hem && kind == 1 && toSheet->isChecked()) {
            params[ctrl3d::geom::kParamToSheet] = 1.0;
        }
        if (one.edge.chainArc != 0) {
            // A side of a rolled part of a sheet drawn from its edge: named by that part.
            params[ctrl3d::geom::kParamChainArc] = static_cast<double>(one.edge.chainArc);
            params[ctrl3d::geom::kParamChainSide] = static_cast<double>(one.edge.chainSide);
            for (const char* key : {ctrl3d::geom::kParamEdgeAx, ctrl3d::geom::kParamEdgeAy, ctrl3d::geom::kParamEdgeBx,
                                    ctrl3d::geom::kParamEdgeBy}) {
                params.erase(key);
            }
        }
        if (one.edge.chainPiece != 0) {
            // A side of a piece of a sheet drawn from its edge: named by the piece, not by points of a plate.
            params[ctrl3d::geom::kParamChainPiece] = static_cast<double>(one.edge.chainPiece);
            params[ctrl3d::geom::kParamChainSide] = static_cast<double>(one.edge.chainSide);
            for (const char* key : {ctrl3d::geom::kParamEdgeAx, ctrl3d::geom::kParamEdgeAy, ctrl3d::geom::kParamEdgeBx,
                                    ctrl3d::geom::kParamEdgeBy}) {
                params.erase(key);
            }
        }
        if (one.edge.round) {
            params[ctrl3d::geom::kParamEdgeRound] = 1.0;
            // A round side takes the wall whole and plain.
            for (const char* key : {ctrl3d::geom::kParamStart, ctrl3d::geom::kParamEnd, ctrl3d::geom::kParamPosition,
                                    ctrl3d::geom::kParamRelief, ctrl3d::geom::kParamMitreStart,
                                    ctrl3d::geom::kParamMitreEnd, ctrl3d::geom::kParamCloseCorners}) {
                params[key] = 0.0;
            }
        }
        // In an inner corner of the plate this wall and the one on the next side give way to each other.
        // And two hems in an outer corner, which would lie on each other.
        for (ctrl3d::geom::CornerMitre& fix :
             one.edge.round ? std::vector<ctrl3d::geom::CornerMitre>{} : ctrl3d::geom::mitreInnerCorners(m_document, params)) {
            m_history.execute(m_document,
                              std::make_unique<ctrl3d::core::SetParamsCommand>(fix.wall, std::move(fix.params)));
            ++mitredCorners;
        }
        // A hem is an edge flange folded right back; it is named for what it is.
        std::string name;
        if (hem) {
            int count = 0;
            for (const Feature& feature : m_document.features()) {
                count += feature.name.rfind("Hem", 0) == 0 ? 1 : 0;
            }
            name = "Hem" + std::to_string(count + 1);
        }
        auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::EdgeFlange, name, std::move(params));
        ctrl3d::core::AddFeatureCommand* added = command.get();
        m_history.execute(m_document, std::move(command));
        lastId = added->featureId();
        if (!hem && !one.edge.round && lip->value() > 1e-9) {
            // Its lip; mitred at the ends where another chosen side of the plate meets this one square.
            double slantStart = 0.0, slantEnd = 0.0;
            double lipGapStart = 0.0, lipGapEnd = 0.0;
            const int wallPosition = flush && plateSheet ? position->currentData().toInt() : 0;
            const double setIn = wallPosition == 1   ? radius->value() + one.edge.thickness
                                 : wallPosition == 2 ? radius->value()
                                                     : 0.0;
            if (one.edge.parent == 0 && one.edge.chainEnd == 0 && one.edge.chainPiece == 0) {
                const auto wayOf = [](const ctrl3d::geom::SheetEdge& edge) {
                    return ctrl3d::core::Point2{edge.b2.x - edge.a2.x, edge.b2.y - edge.a2.y};
                };
                for (const Picked& other : picked) {
                    if (&other == &one || other.edge.parent != 0 || other.edge.chainEnd != 0 || other.edge.chainPiece != 0) {
                        continue;
                    }
                    const ctrl3d::core::Point2 mine = wayOf(one.edge), theirs = wayOf(other.edge);
                    const bool square = std::abs(mine.x * theirs.x + mine.y * theirs.y) <
                                        1e-6 * (std::hypot(mine.x, mine.y) * std::hypot(theirs.x, theirs.y) + 1e-12);
                    const auto near = [](const ctrl3d::core::Point2& p, const ctrl3d::core::Point2& q) {
                        return std::hypot(p.x - q.x, p.y - q.y) < 1e-6;
                    };
                    // Walls set into the plate do not all reach the corner: the wall made later
                    // starts where the earlier one's bend ends. The earlier one's lip, which does
                    // reach the corner, ends as much sooner: then the two mitres meet on the
                    // diagonal of the corner.
                    const bool earlier = &one < &other;
                    if (square && near(one.edge.a2, other.edge.b2) && std::abs(before) < 1e-9) {
                        slantStart = 45.0;
                        lipGapStart = earlier ? setIn : 0.0;
                    }
                    if (square && near(one.edge.b2, other.edge.a2) && std::abs(after) < 1e-9) {
                        slantEnd = 45.0;
                        lipGapEnd = earlier ? setIn : 0.0;
                    }
                }
            }
            // A lip that meets another in a corner stands on the end of its wall, bend outside:
            // set into the wall it would run into the wall round the corner.
            const bool meets = slantStart > 0.0 || slantEnd > 0.0;
            std::map<std::string, double> lipParams = {
                {ctrl3d::geom::kParamParent, static_cast<double>(lastId)},
                {ctrl3d::geom::kParamHeight, lip->value()},
                {ctrl3d::geom::kParamAngle, 90.0},
                {ctrl3d::geom::kParamRadius, radius->value()},
                {ctrl3d::geom::kParamPosition, meets ? 0.0 : static_cast<double>(wallPosition)},
                {ctrl3d::geom::kParamStart, lipGapStart},
                {ctrl3d::geom::kParamEnd, lipGapEnd},
                {ctrl3d::geom::kParamMitreStart, slantStart},
                {ctrl3d::geom::kParamMitreEnd, slantEnd}};
            auto lipCommand =
                std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::EdgeFlange, "", std::move(lipParams));
            m_history.execute(m_document, std::move(lipCommand));
        }
    }
    if (lastId == 0) {
        return;
    }
    m_viewport->clearSelection();
    hideContextBar();
    refreshAll(false);
    selectFeature(lastId, false);
    if (mitredCorners > 0) {
        statusBar()->showMessage(hem ? tr("Where two hems meet in a corner both got a 45° mitre, so that they do not "
                                          "lie on each other.")
                                     : tr("In the inner corner of the plate both walls got a gap and a 45° mitre, so that "
                                          "they can be cut from one sheet."), 12000);
    }
}

// Sketched bend: a plate bent along the line of a sketch.
void MainWindow::addSketchedBend(bool jog) {
    if (isAssembly()) {
        return;
    }
    const Feature* base = nullptr;
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id)) {
            base = &feature;
        }
    }
    // Which sketch: the one being edited, else the one selected, else the last one no feature uses yet.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchId = id;
                break;
            }
        }
    }
    if (sketchId == 0) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    bool hasLine = false;
    if (sketch != nullptr && sketch->sketch) {
        for (const ctrl3d::core::SketchLine& line : sketch->sketch->lines) {
            hasLine = hasLine || !line.construction;
        }
    }
    if (base == nullptr && sheetFromSolid()) {
        for (const Feature& feature : m_document.features()) {
            if (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id)) {
                base = &feature;
            }
        }
    }
    if (base != nullptr && !hasLine && m_activeSketch == 0) {
        // No line to bend along yet: led to it. On the face that is chosen, or on the one clicked next.
        endSheetGuide();
        if (m_viewport->selectedFacePlane()) {
            toggleSketch();
            if (m_activeSketch != 0) {
                m_bendAfterSketch = jog ? 2 : 1;
                showSheetHint(tr("Draw one straight line across the sheet where it is to bend, then confirm with "
                                 "the green tick."));
            }
        } else {
            m_sheetPick = jog ? 4 : 3;
            showSheetHint(tr("Click the flat face of the sheet where it is to bend."));
        }
        return;
    }
    if (base == nullptr || !hasLine) {
        statusBar()->showMessage(tr("A sketched bend needs a plate made with Base Flange and a sketch on its face "
                                    "with one straight line across the plate: click the face, Sketch, draw the "
                                    "line, then Sketched Bend."), 12000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(jog ? tr("Jog") : tr("Sketched Bend"));
    auto* form = new QFormLayout(&dialog);
    const double sheet = paramOr(*base, ctrl3d::geom::kParamThickness, 2.0);
    auto* offset = new LengthSpin(&dialog);
    offset->setRange(0.01, 10000.0);
    offset->setValue(5.0 * sheet);
    if (jog) {
        form->addRow(tr("Offset:"), offset);
    } else {
        offset->hide();
    }
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(1.0, 179.0);
    angle->setDecimals(2);
    angle->setValue(90.0);
    form->addRow(tr("Angle (°):"), angle);
    auto* radius = new LengthSpin(&dialog);
    radius->setRange(0.0, 10000.0);
    radius->setValue(paramOr(*base, ctrl3d::geom::kParamThickness, 2.0));
    form->addRow(tr("Bend radius:"), radius);
    auto* flip = new QCheckBox(tr("Bend the other side of the line"), &dialog);
    form->addRow(flip);
    auto* reverse = new QCheckBox(tr("Bend the other way"), &dialog);
    form->addRow(reverse);
    auto* hint = new QLabel(jog ? tr("The offset is measured between the same faces of the plate before and after "
                                     "the jog. The smaller side of the plate moves, towards the face the line was "
                                     "drawn on; the line is the middle of the first bend in the flat sheet.")
                                : tr("The smaller side of the plate moves and bends towards the face the line was drawn "
                                     "on. The line is the middle of the bend in the flat sheet."), &dialog);
    hint->setWordWrap(true);
    form->addRow(hint);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    for (;;) {
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        // The two bends alone lift the sheet by this much; a smaller offset cannot be made.
        const double least = (2.0 * radius->value() + sheet) * (1.0 - std::cos(angle->value() * M_PI / 180.0));
        if (!jog || offset->value() >= least - 1e-9) {
            break;
        }
        QMessageBox::information(this, tr("Jog"),
                                 tr("With this radius and angle the smallest offset is %1 %2. Make the offset "
                                    "larger, or the radius or the angle smaller.")
                                     .arg(Units::format(least), Units::suffix()));
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
    }
    std::string name;
    if (jog) {
        int count = 0;
        for (const Feature& feature : m_document.features()) {
            count += feature.name.rfind("Jog", 0) == 0 ? 1 : 0;
        }
        name = "Jog" + std::to_string(count + 1);
    }
    std::map<std::string, double> params = {{ctrl3d::geom::kParamAngle, angle->value()},
                                            {ctrl3d::geom::kParamJog, jog ? offset->value() : 0.0},
                                            {ctrl3d::geom::kParamRadius, radius->value()},
                                            {ctrl3d::geom::kParamFlip, flip->isChecked() ? 1.0 : 0.0},
                                            {ctrl3d::geom::kParamReverse, reverse->isChecked() ? 1.0 : 0.0}};
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::SketchedBend, name, std::move(params));
    command->setSketches({sketchId});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// A shape pressed into the sheet from a closed sketch on one of its faces.
void MainWindow::addForm() {
    if (isAssembly()) {
        return;
    }
    const Feature* base = nullptr;
    endSheetGuide();
    sheetFromSolid();
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::BaseFlange && m_document.isActive(feature.id)) {
            base = &feature;
        }
    }
    // Which sketch: the one being edited, else the one selected, else the last one no feature uses yet.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchId = id;
                break;
            }
        }
    }
    if (sketchId == 0) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    const bool closed = sketch != nullptr && sketch->sketch && !ctrl3d::core::findProfiles(*sketch->sketch).empty();
    if (base != nullptr && !closed && m_activeSketch == 0) {
        // No outline to press yet: led to it. On the face that is chosen, or on the one clicked next.
        if (m_viewport->selectedFacePlane()) {
            // A ready tool set down where the face was clicked, or an outline of one's own.
            const int placed = placeFormingTool(paramOr(*base, ctrl3d::geom::kParamThickness, 2.0));
            if (placed != 1) {
                return;  // set down, or given up
            }
            toggleSketch();
            if (m_activeSketch != 0) {
                m_bendAfterSketch = 3;
                showSheetHint(tr("Draw the closed outline of the form, then confirm with the green tick."));
            }
        } else {
            m_sheetPick = 5;
            showSheetHint(tr("Click the flat face of the sheet where the form is to be pressed."));
        }
        return;
    }
    if (base == nullptr || !closed) {
        statusBar()->showMessage(tr("A form needs a sheet made with Base Flange and a sketch on a flat face of it "
                                    "with a closed outline: click the face, Sketch, draw the outline, then Form."),
                                 12000);
        return;
    }
    const double sheet = paramOr(*base, ctrl3d::geom::kParamThickness, 2.0);
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Form"));
    auto* form = new QFormLayout(&dialog);
    auto* depth = new LengthSpin(&dialog);
    depth->setRange(0.01, 10000.0);
    depth->setValue(QSettings().value(QStringLiteral("sheet/formDepth"), 2.0 * sheet).toDouble());
    auto* shape = new QComboBox(&dialog);
    shape->addItem(tr("Pocket: the outline pressed in, walls all round"), 0);
    shape->addItem(tr("Louver: a rectangle tilted open along one long side"), 1);
    shape->addItem(tr("Bridge: a strip raised between two cuts along the long sides"), 2);
    form->addRow(tr("Shape:"), shape);
    form->addRow(tr("Depth:"), depth);
    auto* towards = new QCheckBox(tr("Towards the sketched face"), &dialog);
    form->addRow(towards);
    auto* otherSide = new QCheckBox(tr("Open the other long side"), &dialog);
    form->addRow(otherSide);
    otherSide->setEnabled(false);
    connect(shape, &QComboBox::currentIndexChanged, &dialog,
            [shape, otherSide] { otherSide->setEnabled(shape->currentData().toInt() == 1); });
    auto* hint = new QLabel(tr("The outline is the inside of the pocket; its walls stand one sheet thickness "
                               "outside it. The pocket is pressed away from the face the sketch is on."), &dialog);
    hint->setWordWrap(true);
    form->addRow(hint);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    QSettings().setValue(QStringLiteral("sheet/formDepth"), depth->value());
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
    }
    const bool louver = shape->currentData().toInt() == 1;
    const bool bridge = shape->currentData().toInt() == 2;
    std::map<std::string, double> params = {{ctrl3d::geom::kParamDepth, depth->value()},
                                            {ctrl3d::geom::kParamFlip, towards->isChecked() ? 1.0 : 0.0},
                                            {ctrl3d::geom::kParamLouver, bridge ? 2.0 : louver ? 1.0 : 0.0},
                                            {ctrl3d::geom::kParamReverse, louver && otherSide->isChecked() ? 1.0 : 0.0}};
    std::string name;
    if (louver) {
        int count = 0;
        for (const Feature& feature : m_document.features()) {
            count += feature.name.rfind("Louver", 0) == 0 ? 1 : 0;
        }
        name = "Louver" + std::to_string(count + 1);
    }
    if (bridge) {
        int count = 0;
        for (const Feature& feature : m_document.features()) {
            count += feature.name.rfind("Bridge", 0) == 0 ? 1 : 0;
        }
        name = "Bridge" + std::to_string(count + 1);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Form, name, std::move(params));
    command->setSketches({sketchId});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// The forming tools kept ready: a round dimple, a louver, an oblong bead. Asked for with their
// sizes and set down on the chosen face where it was clicked. 0 when given up, 1 when an
// outline of one's own is to be drawn instead, 2 when a tool was set down.
int MainWindow::placeFormingTool(double sheet) {
    const auto face = m_viewport->selectedFacePlane();
    if (!face) {
        return 1;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Forming tool"));
    auto* form = new QFormLayout(&dialog);
    auto* tool = new QComboBox(&dialog);
    tool->addItem(tr("Own outline: draw it on the face"), 0);
    tool->addItem(tr("Round dimple"), 1);
    tool->addItem(tr("Louver"), 2);
    tool->addItem(tr("Oblong bead"), 3);
    tool->addItem(tr("Bridge"), 4);
    tool->setCurrentIndex(std::max(0, tool->findData(QSettings().value(QStringLiteral("sheet/formTool"), 0).toInt())));
    form->addRow(tr("Tool:"), tool);
    const auto spin = [&](const char* key, double fallback) {
        auto* box = new LengthSpin(&dialog);
        box->setRange(0.1, 10000.0);
        box->setValue(QSettings().value(QString::fromLatin1(key), fallback).toDouble());
        return box;
    };
    auto* length = spin("sheet/formToolLength", 30.0);
    auto* width = spin("sheet/formToolWidth", 10.0);
    auto* depth = spin("sheet/formDepth", 2.0 * sheet);
    auto* turned = new QDoubleSpinBox(&dialog);
    turned->setRange(-360.0, 360.0);
    turned->setDecimals(1);
    form->addRow(tr("Length:"), length);
    form->addRow(tr("Width or diameter:"), width);
    form->addRow(tr("Depth:"), depth);
    form->addRow(tr("Turned by (°):"), turned);
    auto* towards = new QCheckBox(tr("Towards the sketched face"), &dialog);
    form->addRow(towards);
    const auto shown = [&] {
        const int which = tool->currentData().toInt();
        form->setRowVisible(length, which >= 2);
        form->setRowVisible(width, which >= 1);
        form->setRowVisible(depth, which >= 1);
        form->setRowVisible(turned, which >= 2);
        form->setRowVisible(towards, which >= 1);
        dialog.adjustSize();
    };
    shown();
    connect(tool, &QComboBox::currentIndexChanged, &dialog, shown);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return 0;
    }
    const int which = tool->currentData().toInt();
    QSettings().setValue(QStringLiteral("sheet/formTool"), which);
    if (which == 0) {
        return 1;
    }
    QSettings().setValue(QStringLiteral("sheet/formToolLength"), length->value());
    QSettings().setValue(QStringLiteral("sheet/formToolWidth"), width->value());
    QSettings().setValue(QStringLiteral("sheet/formDepth"), depth->value());
    if (which >= 2 && length->value() <= width->value() + 1e-6) {
        statusBar()->showMessage(tr("The length of the tool must be more than its width."), 8000);
        return 0;
    }
    // Its outline, drawn on the face about the point that was clicked.
    Sketch outline = *face;
    outline.supportFace = m_viewport->selectedFace();
    const ctrl3d::core::SketchFrame frame = ctrl3d::core::frameOf(outline);
    const QVector3D clicked = m_viewport->pickedPoint();
    const ctrl3d::core::Point2 centre = frame.project({clicked.x(), clicked.y(), clicked.z()});
    const double angle = turned->value() * std::acos(-1.0) / 180.0;
    const auto at = [&](double along, double across) {
        return ctrl3d::core::Point2{centre.x + along * std::cos(angle) - across * std::sin(angle),
                                    centre.y + along * std::sin(angle) + across * std::cos(angle)};
    };
    const double half = length->value() / 2.0, side = width->value() / 2.0;
    const auto line = [&](const ctrl3d::core::Point2& a, const ctrl3d::core::Point2& b) {
        ctrl3d::core::SketchLine made;
        made.a = a;
        made.b = b;
        outline.lines.push_back(made);
    };
    if (which == 1) {
        outline.circles.push_back({centre, side});
    } else if (which == 2 || which == 4) {
        line(at(-half, -side), at(half, -side));
        line(at(half, -side), at(half, side));
        line(at(half, side), at(-half, side));
        line(at(-half, side), at(-half, -side));
    } else {
        // Two straight sides and a half circle at each end.
        const double straight = half - side;
        line(at(-straight, -side), at(straight, -side));
        outline.arcs.push_back({at(straight, 0.0), at(straight, -side), at(straight, side)});
        line(at(straight, side), at(-straight, side));
        outline.arcs.push_back({at(-straight, 0.0), at(-straight, side), at(-straight, -side)});
    }
    auto drawn = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Sketch, "",
                                                                   std::map<std::string, double>{}, outline);
    ctrl3d::core::AddFeatureCommand* sketch = drawn.get();
    if (!m_history.execute(m_document, std::move(drawn))) {
        return 0;
    }
    std::map<std::string, double> params = {{ctrl3d::geom::kParamDepth, depth->value()},
                                            {ctrl3d::geom::kParamFlip, towards->isChecked() ? 1.0 : 0.0},
                                            {ctrl3d::geom::kParamLouver, which == 2 ? 1.0 : which == 4 ? 2.0 : 0.0}};
    if (which != 2 && which != 4) {
        // A dimple and a bead are rounded where bottom and walls meet, as a tool leaves them.
        params[ctrl3d::geom::kParamRadius] = std::min({depth->value() * 0.45, side * 0.6, 2.0 * sheet});
    }
    std::string name;
    if (which == 2) {
        int count = 0;
        for (const Feature& feature : m_document.features()) {
            count += feature.name.rfind("Louver", 0) == 0 ? 1 : 0;
        }
        name = "Louver" + std::to_string(count + 1);
    }
    if (which == 4) {
        int count = 0;
        for (const Feature& feature : m_document.features()) {
            count += feature.name.rfind("Bridge", 0) == 0 ? 1 : 0;
        }
        name = "Bridge" + std::to_string(count + 1);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Form, name, std::move(params));
    command->setSketches({sketch->featureId()});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
    return 2;
}

// Flat pattern: the sheet rolled out, and back.
bool MainWindow::sheetShownFlat() const {
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::FlatPattern && m_document.isActive(feature.id)) {
            return true;
        }
    }
    return false;
}

void MainWindow::toggleFlatPattern() {
    if (isAssembly() || m_activeSketch != 0) {
        return;
    }
    const Feature* existing = nullptr;
    for (const Feature& feature : m_document.features()) {
        if (feature.type == FeatureType::FlatPattern) {
            existing = &feature;
        }
    }
    if (existing != nullptr) {
        const bool flat = existing->suppressed;  // what it becomes
        execute(std::make_unique<ctrl3d::core::SuppressFeatureCommand>(existing->id, !existing->suppressed));
        statusBar()->showMessage(flat ? tr("The sheet is shown flat.") : tr("The sheet is bent again."), 5000);
        return;
    }
    if (!flatSheet()) {
        statusBar()->showMessage(tr("There is no sheet to unfold: make a base flange first, or open a part "
                                    "bent from one sheet of even thickness."), 9000);
        return;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::FlatPattern);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
    statusBar()->showMessage(tr("The sheet is shown flat."), 5000);
}

// The photorealistic picture of what the 3D window shows.
void MainWindow::showRender() {
    // Finer than for the screen: the picture shows every facet.
    ctrl3d::geom::Mesh mesh;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    // A very large model is rendered from the mesh that is on screen:
    // meshing all of it finer would take minutes and several times the
    // memory, for facets too small to be seen in the picture anyway.
    if (m_viewport->mesh().triangleCount() > 300000) {
        mesh = m_viewport->mesh();
    } else if (isAssembly()) {
        if (m_assemblyBuilder) {
            mesh = m_assemblyBuilder->build(m_document, ctrl3d::geom::printQuality()).mesh;
        }
    } else if (!m_shape.isNull()) {
        mesh = m_kernel->tessellate(m_shape, ctrl3d::geom::printQuality());
    }
    QApplication::restoreOverrideCursor();
    if (mesh.empty()) {
        statusBar()->showMessage(tr("Nothing to render: the model has no body."), 5000);
        return;
    }
    QString suggested = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                             : QFileInfo(m_filePath).completeBaseName();
    if (!m_filePath.isEmpty()) {
        suggested = QFileInfo(m_filePath).dir().filePath(suggested);
    }
    RenderDialog dialog(std::move(mesh), ctrl3d::view::surfaceOf(m_document.appearance()),
                        [this](int width, int height) { return m_viewport->cameraFor(width, height); },
                        m_viewport->size(), suggested, this);
    dialog.exec();
}

void MainWindow::exportFlatPattern() {
    const auto& sheet = flatSheet();
    const ctrl3d::core::FlatDrawing* drawing = sheet ? &sheet->drawing : nullptr;
    if (drawing == nullptr) {
        statusBar()->showMessage(tr("There is no sheet to unfold: make a base flange first, or open a part "
                                    "bent from one sheet of even thickness."), 9000);
        return;
    }
    QString suggested = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                             : QFileInfo(m_filePath).completeBaseName();
    if (!m_filePath.isEmpty()) {
        suggested = QFileInfo(m_filePath).dir().filePath(suggested);
    }
    QString path = QFileDialog::getSaveFileName(this, tr("Export Flat Pattern"),
                                                suggested + QStringLiteral(".dxf"), tr("DXF (*.dxf)"));
    if (path.isEmpty()) {
        return;
    }
    if (QFileInfo(path).suffix().isEmpty()) {
        path += QStringLiteral(".dxf");
    }
    const bool ok = ctrl3d::io::writeDxf(*drawing, path.toStdString());
    QString message = ok ? tr("Saved: %1 (bend lines: %2, millimetres)").arg(path).arg(drawing->bendCount())
                         : tr("Export failed: %1").arg(path);
    if (ok && drawing->missed > 0) {
        message += QStringLiteral(" ") +
                   tr("Cuts left out: %1 (they cross a bend or are not square through a flat face).")
                       .arg(drawing->missed);
    }
    if (ok && drawing->partial) {
        message += QStringLiteral(" ") + tr("A part of the body is not sheet of this thickness and is not in the flat sheet.");
    }
    statusBar()->showMessage(message, 12000);
}

// ---------------------------------------------------------------------------
// Weldments

namespace {
QString memberKindText(ctrl3d::core::MemberKind kind) {
    switch (kind) {
        case ctrl3d::core::MemberKind::RectTube:  return MainWindow::tr("Rectangular tube");
        case ctrl3d::core::MemberKind::RoundTube: return MainWindow::tr("Round tube");
        case ctrl3d::core::MemberKind::Angle:     return MainWindow::tr("Angle (L)");
        case ctrl3d::core::MemberKind::FlatBar:   return MainWindow::tr("Flat bar");
        case ctrl3d::core::MemberKind::RoundBar:  return MainWindow::tr("Round bar");
        case ctrl3d::core::MemberKind::IBeam:     return MainWindow::tr("I beam");
        case ctrl3d::core::MemberKind::Channel:   return MainWindow::tr("Channel (U)");
    }
    return {};
}
}  // namespace

namespace {
// The tables a beam or a channel is picked from.
std::vector<std::pair<std::string, ctrl3d::core::ToolboxKind>> rolledKinds(int chosen) {
    using ctrl3d::core::ToolboxKind;
    if (chosen == 6) return {{"UPE", ToolboxKind::Channel}};
    return {{"IPE", ToolboxKind::IBeam}, {"HEA", ToolboxKind::WideBeamA}, {"HEB", ToolboxKind::WideBeamB}, {"HEM", ToolboxKind::WideBeamM}};
}
}  // namespace

bool MainWindow::askMember(std::map<std::string, double>& params) {
    const auto value = [&](const char* key, double fallback) {
        const auto found = params.find(key);
        return found != params.end() ? found->second : fallback;
    };
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Structural Member"));
    auto* form = new QFormLayout(&dialog);
    auto* kind = new QComboBox(&dialog);
    for (int i = 0; i < 7; ++i) {
        kind->addItem(memberKindText(static_cast<ctrl3d::core::MemberKind>(i)));
    }
    kind->setCurrentIndex(std::clamp(static_cast<int>(std::lround(value(ctrl3d::geom::kParamProfile, 0.0))), 0, 6));
    form->addRow(tr("Profile:"), kind);
    const auto spin = [&](double shown) {
        auto* box = new LengthSpin(&dialog);
        box->setRange(0.01, 10000.0);
        box->setValue(shown);
        return box;
    };
    auto* width = spin(value(ctrl3d::geom::kParamWidth, 40.0));
    auto* widthLabel = new QLabel(&dialog);
    form->addRow(widthLabel, width);
    auto* height = spin(value(ctrl3d::geom::kParamHeight, 40.0));
    form->addRow(tr("Height:"), height);
    auto* wall = spin(value(ctrl3d::geom::kParamWall, 3.0));
    form->addRow(tr("Wall thickness:"), wall);
    auto* flange = spin(value(ctrl3d::geom::kParamFlange, 8.0));
    form->addRow(tr("Flange thickness:"), flange);
    auto* root = spin(value(ctrl3d::geom::kParamRoot, 10.0));
    root->setMinimum(0.0);
    root->setValue(value(ctrl3d::geom::kParamRoot, 10.0));
    form->addRow(tr("Radius at the web:"), root);
    auto* turn = new QDoubleSpinBox(&dialog);
    turn->setRange(-360.0, 360.0);
    turn->setSingleStep(90.0);
    turn->setSuffix(QStringLiteral("°"));
    turn->setValue(value(ctrl3d::geom::kParamTurn, 0.0));
    form->addRow(tr("Turned about the bar:"), turn);
    auto* miter = new QComboBox(&dialog);
    miter->addItems({tr("Square, overlapping"), tr("Mitred"), tr("The first bar runs through"), tr("The second bar runs through")});
    miter->setCurrentIndex(std::clamp(static_cast<int>(std::lround(value(ctrl3d::geom::kParamMiter, 1.0))), 0, 3));
    form->addRow(tr("Corners:"), miter);
    auto* trim = new QCheckBox(tr("Fit the ends to the bars they run into"), &dialog);
    // A new frame is fitted; one from before keeps the shape it had.
    trim->setChecked(value(ctrl3d::geom::kParamTrim, params.empty() ? 1.0 : 0.0) != 0.0);
    form->addRow(trim);
    // What the profile carries: its section values, as the fields stand.
    auto* values = new QLabel(&dialog);
    values->setTextInteractionFlags(Qt::TextSelectableByMouse);
    form->addRow(values);
    const auto revalue = [=] {
        ctrl3d::core::MemberProfile profile;
        profile.kind = static_cast<ctrl3d::core::MemberKind>(kind->currentIndex());
        profile.width = width->value();
        profile.height = height->value();
        profile.wall = wall->value();
        profile.flange = flange->value();
        profile.root = root->value();
        const auto section = ctrl3d::core::memberSection(profile);
        values->setText(section ? sectionText(ctrl3d::core::sectionValues(*section), false) : QString());
    };
    for (LengthSpin* each : {width, height, wall, flange, root}) connect(each, &LengthSpin::valueChanged, &dialog, revalue);
    connect(kind, &QComboBox::currentIndexChanged, &dialog, revalue);
    // The standard sizes of a tube or an angle (EN 10219, EN 10056) fill the fields; any size stays typable.
    auto* standard = new QComboBox(&dialog);
    standard->setMaxVisibleItems(20);
    form->insertRow(1, tr("Standard size:"), standard);
    const auto standards = [](int chosen) {
        using ctrl3d::core::ToolboxKind;
        std::vector<std::string> all;
        const auto add = [&](ToolboxKind k) {
            for (const std::string& each : ctrl3d::core::toolboxSizes(k)) all.push_back(each);
        };
        if (chosen == 0) {
            add(ToolboxKind::SquareTube);
            add(ToolboxKind::RectTube);
            add(ToolboxKind::HotSquareTube);
            add(ToolboxKind::HotRectTube);
        } else if (chosen == 3) {
            add(ToolboxKind::FlatBar);
        } else if (chosen == 1) {
            add(ToolboxKind::RoundTube);
        } else if (chosen == 2) {
            add(ToolboxKind::EqualAngle);
            add(ToolboxKind::UnequalAngle);
        } else if (chosen >= 5) {
            for (const auto& [name, k] : rolledKinds(chosen)) {
                for (const std::string& each : ctrl3d::core::toolboxSizes(k)) all.push_back(name + (" " + each));
            }
        }
        return all;
    };
    // Only the sizes the profile has can be edited.
    const auto refresh = [=] {
        const int chosen = kind->currentIndex();
        const bool round = chosen == 1 || chosen == 4;
        form->setRowVisible(flange, chosen >= 5);
        form->setRowVisible(root, chosen >= 5);
        turn->setEnabled(!round);
        widthLabel->setText(round ? tr("Diameter:") : tr("Width:"));
        height->setEnabled(!round);
        wall->setEnabled(chosen <= 2 || chosen >= 5);
        const QSignalBlocker quiet(standard);
        standard->clear();
        standard->addItem(tr("Custom"));
        for (const std::string& each : standards(chosen)) {
            if (standard->findText(QString::fromStdString(each)) < 0) standard->addItem(QString::fromStdString(each));
        }
        standard->setEnabled(standard->count() > 1);
    };
    connect(kind, &QComboBox::currentIndexChanged, &dialog, refresh);
    connect(standard, &QComboBox::currentIndexChanged, &dialog, [=](int index) {
        if (index <= 0) return;
        if (kind->currentIndex() >= 5) {
            const std::string text = standard->itemText(index).toStdString();
            for (const auto& [name, k] : rolledKinds(kind->currentIndex())) {
                if (text.rfind(name + std::string(" "), 0) != 0) continue;
                if (const auto found = ctrl3d::core::standardMember(k, text)) {
                    const QSignalBlocker a(width), b(height), c(wall), d(flange), e(root);
                    width->setValue(found->width), height->setValue(found->height), wall->setValue(found->wall);
                    flange->setValue(found->flange), root->setValue(found->root);
                }
            }
            revalue();
            return;
        }
        // "150 x 150 x 5", "48.3 x 3.2", "50 x 5" (an equal angle), "100 x 50 x 6".
        std::vector<double> n;
        for (const QString& part : standard->itemText(index).split(QLatin1Char('x'))) n.push_back(part.trimmed().toDouble());
        const int chosen = kind->currentIndex();
        // Filled together: one field at a time would read as a size typed by hand.
        const QSignalBlocker quietWidth(width), quietHeight(height), quietWall(wall);
        if (chosen == 1 && n.size() == 2) {
            width->setValue(n[0]);
            wall->setValue(n[1]);
        } else if (chosen == 3 && n.size() == 2) {
            width->setValue(n[0]);
            height->setValue(n[1]);
        } else if (n.size() == 3) {
            width->setValue(n[0]);
            height->setValue(n[1]);
            wall->setValue(n[2]);
        } else if (n.size() == 2) {
            width->setValue(n[0]);
            height->setValue(n[0]);
            wall->setValue(n[1]);
        }
        revalue();
    });
    refresh();
    revalue();
    // The sizes already set, if they are a standard one.
    for (int i = 1; i < standard->count(); ++i) {
        if (kind->currentIndex() >= 5) {
            const std::string text = standard->itemText(i).toStdString();
            bool same = false;
            for (const auto& [name, k] : rolledKinds(kind->currentIndex())) {
                const auto found = text.rfind(name + std::string(" "), 0) == 0 ? ctrl3d::core::standardMember(k, text) : std::nullopt;
                same = same || (found && std::fabs(found->width - width->value()) < 1e-6 && std::fabs(found->height - height->value()) < 1e-6 &&
                                std::fabs(found->wall - wall->value()) < 1e-6 && std::fabs(found->flange - flange->value()) < 1e-6);
            }
            if (!same) continue;
            const QSignalBlocker quiet(standard);
            standard->setCurrentIndex(i);
            break;
        }
        std::vector<double> n;
        for (const QString& part : standard->itemText(i).split(QLatin1Char('x'))) n.push_back(part.trimmed().toDouble());
        const bool roundTube = kind->currentIndex() == 1, flat = kind->currentIndex() == 3;
        const double w = n[0], h = roundTube ? height->value() : (n.size() == 3 || flat ? n[1] : n[0]);
        const double t = flat ? wall->value() : n.back();
        if (std::fabs(w - width->value()) < 1e-6 && std::fabs(h - height->value()) < 1e-6 && std::fabs(t - wall->value()) < 1e-6) {
            const QSignalBlocker quiet(standard);
            standard->setCurrentIndex(i);
            break;
        }
    }
    // Typing a size by hand makes it custom.
    for (LengthSpin* each : {width, height, wall}) {
        connect(each, &LengthSpin::valueChanged, &dialog, [=] {
            if (standard->currentIndex() <= 0) return;
            if (kind->currentIndex() >= 5) {
                const QSignalBlocker quiet(standard);
                standard->setCurrentIndex(0);
                return;
            }
            std::vector<double> n;
            for (const QString& part : standard->currentText().split(QLatin1Char('x'))) n.push_back(part.trimmed().toDouble());
            const bool roundTube = kind->currentIndex() == 1, flat = kind->currentIndex() == 3;
            const double w = n[0], h = roundTube ? height->value() : (n.size() == 3 || flat ? n[1] : n[0]);
            const double t = flat ? wall->value() : n.back();
            if (std::fabs(w - width->value()) > 1e-6 || std::fabs(h - height->value()) > 1e-6 ||
                std::fabs(t - wall->value()) > 1e-6) {
                const QSignalBlocker quiet(standard);
                standard->setCurrentIndex(0);
            }
        });
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    while (dialog.exec() == QDialog::Accepted) {
        ctrl3d::core::MemberProfile profile;
        profile.kind = static_cast<ctrl3d::core::MemberKind>(kind->currentIndex());
        profile.width = width->value();
        profile.height = height->value();
        profile.wall = wall->value();
        profile.flange = flange->value();
        profile.root = root->value();
        std::string error;
        if (!ctrl3d::core::memberSection(profile, &error)) {
            QMessageBox::warning(this, tr("Structural Member"),
                                 tr("These sizes make no profile: the wall is too thick."));
            continue;
        }
        params[ctrl3d::geom::kParamProfile] = kind->currentIndex();
        params[ctrl3d::geom::kParamWidth] = profile.width;
        params[ctrl3d::geom::kParamHeight] = profile.height;
        params[ctrl3d::geom::kParamWall] = profile.wall;
        params[ctrl3d::geom::kParamMiter] = miter->currentIndex();
        params[ctrl3d::geom::kParamTrim] = trim->isChecked() ? 1.0 : 0.0;
        params[ctrl3d::geom::kParamTurn] = turn->isEnabled() ? turn->value() : 0.0;
        if (kind->currentIndex() >= 5) {
            params[ctrl3d::geom::kParamFlange] = profile.flange;
            params[ctrl3d::geom::kParamRoot] = profile.root;
        }
        return true;
    }
    return false;
}

// Structural member: a bar along every line of a sketch.
void MainWindow::addStructuralMember() {
    if (isAssembly()) {
        return;
    }
    // Which sketch: the one being edited, else the one selected, else the
    // last one that no feature uses yet.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        for (const FeatureId id : selectedFeatures()) {
            const Feature* feature = m_document.find(id);
            if (feature != nullptr && feature->sketch) {
                sketchId = id;
                break;
            }
        }
    }
    if (sketchId == 0) {
        std::vector<FeatureId> used;
        for (const Feature& feature : m_document.features()) {
            for (const FeatureId id : ctrl3d::geom::sketchesOf(feature)) {
                used.push_back(id);
            }
        }
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch && std::find(used.begin(), used.end(), feature.id) == used.end()) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    if (sketch == nullptr || !sketch->sketch ||
        ctrl3d::core::membersOf(*sketch->sketch, {}, false).empty()) {
        statusBar()->showMessage(
            tr("A structural member needs a sketch with lines: every line becomes one bar of the frame."),
            9000);
        return;
    }
    std::map<std::string, double> params;
    if (!askMember(params)) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_viewport->setStandardView(Viewport::StandardView::Isometric);
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::StructuralMember, "",
                                                                      std::move(params));
    command->setSketches({sketchId});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// Draft: the side faces lean inwards from the selected flat face.
void MainWindow::addDraft() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    const int face = m_viewport->selectedFace();
    const auto anchor = face >= 0 ? ctrl3d::geom::faceAnchor(m_viewport->mesh(), face) : std::nullopt;
    if (!anchor || anchor->kind != ctrl3d::core::MateAnchor::Kind::Plane) {
        statusBar()->showMessage(
            tr("First click the flat face the side faces stand on, for example the bottom."), 7000);
        return;
    }
    bool accepted = false;
    const double angle = QInputDialog::getDouble(
        this, tr("Draft"), tr("Angle (°, negative = outwards):"), 3.0, -80.0, 80.0, 2, &accepted);
    if (!accepted || angle == 0.0) {
        return;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        FeatureType::Draft, "",
        std::map<std::string, double>{{ctrl3d::geom::kParamAngle, angle},
                                      {ctrl3d::geom::kParamNeutral, static_cast<double>(face)}});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) {
        selectFeature(added->featureId(), false);
    }
}

// Shell: the body is hollowed and opened at the selected face.
void MainWindow::addShell() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    const int face = m_viewport->selectedFace();
    if (face < 0) {
        statusBar()->showMessage(tr("First click the face of the model that should be opened."), 6000);
        return;
    }
    bool accepted = false;
    const double thickness = askLength(this, tr("Shell"), tr("Wall thickness (mm):"),
                                                     2.0, 0.001, 10000.0, &accepted);
    if (!accepted) {
        return;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        FeatureType::Shell, "",
        std::map<std::string, double>{{ctrl3d::geom::kParamThickness, thickness}});
    command->setFaces({face});
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) {
        selectFeature(added->featureId(), false);
    }
}

// A reference plane: parallel to the selected flat face, or to the plane
// selected in the tree, a given distance along its normal.
void MainWindow::addReferencePlane() {
    if (isAssembly()) {
        return;
    }
    std::optional<ctrl3d::core::SketchFrame> base;
    if (const auto face = m_viewport->selectedFacePlane()) {
        base = ctrl3d::core::frameOf(*face);
        if (face->flipped) {
            // Measure away from the face, whichever way its base plane looks.
            for (std::size_t i = 0; i < 3; ++i) {
                base->x[i] = -base->x[i];
                base->normal[i] = -base->normal[i];
            }
        }
    } else if (const Feature* feature = m_document.find(selectedFeature())) {
        base = ctrl3d::core::planeFrameOf(*feature);
    }
    if (!base) {
        statusBar()->showMessage(
            tr("First select a flat face of the model or a plane in the tree."), 6000);
        return;
    }
    bool accepted = false;
    const double distance = askLength(
        this, tr("Reference Plane"), tr("Distance from the selected plane (mm, negative = the "
                                          "other way):"),
        10.0, -100000.0, 100000.0, &accepted);
    if (!accepted) {
        return;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        base->origin[i] += base->normal[i] * distance;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        FeatureType::Plane, "", ctrl3d::core::planeParams(*base));
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) {
        selectFeature(added->featureId(), false);
        statusBar()->showMessage(tr("Plane added. Select it in the tree and click Sketch."), 6000);
    }
}

// The dialog of a revolve. 'params' holds the present values and receives the
// chosen ones; when 'editing', the axis can be left as it is.
bool MainWindow::askRevolve(const Sketch& sketch, std::map<std::string, double>& params,
                            bool editing) {
    const auto value = [&](const char* key, double fallback) {
        const auto found = params.find(key);
        return found != params.end() ? found->second : fallback;
    };
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Revolve"));
    auto* form = new QFormLayout(&dialog);
    // The axis: one of the sketch's own axes, or one of its lines.
    auto* axis = new QComboBox(&dialog);
    const int keep = editing ? 1 : 0;  // items before the fixed ones
    if (editing) {
        axis->addItem(tr("Keep the present axis"));
    }
    axis->addItem(tr("Vertical sketch axis (Y)"));
    axis->addItem(tr("Horizontal sketch axis (X)"));
    const std::size_t shownLines = std::min<std::size_t>(sketch.lines.size(), 20);
    for (std::size_t i = 0; i < shownLines; ++i) {
        const ctrl3d::core::SketchLine& line = sketch.lines[i];
        axis->addItem(tr("Line %1: (%2; %3) – (%4; %5)")
                          .arg(static_cast<int>(i) + 1)
                          .arg(line.a.x, 0, 'f', 1).arg(line.a.y, 0, 'f', 1)
                          .arg(line.b.x, 0, 'f', 1).arg(line.b.y, 0, 'f', 1));
    }
    form->addRow(tr("Axis:"), axis);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(0.1, 360.0);
    angle->setDecimals(2);
    angle->setValue(value(ctrl3d::geom::kParamAngle, 360.0));
    angle->setSuffix(QStringLiteral("°"));
    form->addRow(tr("Angle:"), angle);
    auto* remove = new QCheckBox(tr("Remove material (groove)"), &dialog);
    remove->setChecked(value(ctrl3d::geom::kParamRevolveCut, 0.0) != 0.0);
    remove->setEnabled(editing || !m_shape.isNull());
    form->addRow(remove);
    auto* flip = new QCheckBox(tr("Reverse direction"), &dialog);
    flip->setChecked(value(ctrl3d::geom::kParamFlip, 0.0) != 0.0);
    form->addRow(flip);
    auto* symmetric = new QCheckBox(tr("Symmetric to both sides"), &dialog);
    symmetric->setChecked(value(ctrl3d::geom::kParamSymmetric, 0.0) != 0.0);
    form->addRow(symmetric);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }

    params[ctrl3d::geom::kParamAngle] = angle->value();
    const int choice = axis->currentIndex() - keep;
    if (choice >= 0) {
        params[ctrl3d::geom::kParamAxisX] = 0.0;
        params[ctrl3d::geom::kParamAxisY] = 0.0;
        params[ctrl3d::geom::kParamAxisDirX] = choice == 1 ? 1.0 : 0.0;
        params[ctrl3d::geom::kParamAxisDirY] = choice == 1 ? 0.0 : 1.0;
        if (choice >= 2) {
            const ctrl3d::core::SketchLine& line = sketch.lines[static_cast<std::size_t>(choice - 2)];
            params[ctrl3d::geom::kParamAxisX] = line.a.x;
            params[ctrl3d::geom::kParamAxisY] = line.a.y;
            params[ctrl3d::geom::kParamAxisDirX] = line.b.x - line.a.x;
            params[ctrl3d::geom::kParamAxisDirY] = line.b.y - line.a.y;
        }
    }
    const auto flag = [&](const char* key, bool on) {
        if (on) {
            params[key] = 1.0;
        } else {
            params.erase(key);
        }
    };
    flag(ctrl3d::geom::kParamRevolveCut, remove->isChecked());
    flag(ctrl3d::geom::kParamFlip, flip->isChecked());
    flag(ctrl3d::geom::kParamSymmetric, symmetric->isChecked());
    return true;
}

// Revolve: the profile of a sketch turned about an axis in the sketch plane.
void MainWindow::revolve() {
    std::vector<FeatureId> sketchIds;
    if (!sketchesForFeature(sketchIds)) {
        return;
    }
    const Feature* first = m_document.find(sketchIds.front());
    std::map<std::string, double> params;
    if (!askRevolve(*first->sketch, params, false)) {
        return;
    }
    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Revolve, "",
                                                                      std::move(params));
    command->setSketches(sketchIds);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    m_history.execute(m_document, std::move(command));
    const FeatureId featureId = added->featureId();
    refreshAll(true);
    selectFeature(featureId, false);
}

// The dialog of a pattern or mirror. 'params' holds the present values and
// receives the chosen ones; when 'editing', the direction, axis or plane can
// be left as it is. 'what' names the features being repeated.
bool MainWindow::askRepeat(FeatureType type, const QString& what,
                           std::map<std::string, double>& params, bool editing,
                           const ctrl3d::core::SketchFrame* drawn) {
    const auto value = [&](const char* key, double fallback) {
        const auto found = params.find(key);
        return found != params.end() ? found->second : fallback;
    };
    const bool mirror = type == FeatureType::Mirror;
    const bool linear = type == FeatureType::LinearPattern;
    // What the selected face offers: a normal, or an axis.
    std::optional<ctrl3d::core::MateAnchor> anchor;
    if (m_viewport->selectedFace() >= 0) {
        anchor = ctrl3d::geom::faceAnchor(m_viewport->mesh(), m_viewport->selectedFace());
    }
    const bool flatFace = anchor && anchor->kind == ctrl3d::core::MateAnchor::Kind::Plane;
    const bool roundFace = anchor && anchor->kind == ctrl3d::core::MateAnchor::Kind::Axis;

    QDialog dialog(this);
    dialog.setWindowTitle(linear ? tr("Linear Pattern") : mirror ? tr("Mirror") : tr("Circular Pattern"));
    auto* form = new QFormLayout(&dialog);
    form->addRow(tr("Features:"), new QLabel(what, &dialog));
    const auto spin = [&](double shown, double low, double high, int decimals) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setRange(low, high);
        box->setDecimals(decimals);
        box->setValue(shown);
        return box;
    };
    const QStringList axes = {tr("X"), tr("Y"), tr("Z")};
    auto* direction = new QComboBox(&dialog);
    const int keep = editing ? 1 : 0;  // items before the fixed ones
    QComboBox* second = nullptr;
    QDoubleSpinBox* count = nullptr;
    QDoubleSpinBox* spacing = nullptr;
    QDoubleSpinBox* count2 = nullptr;
    QDoubleSpinBox* spacing2 = nullptr;
    QDoubleSpinBox* angle = nullptr;
    bool faceOffered = false;
    if (linear) {
        if (editing) {
            direction->addItem(tr("Keep the present direction"));
        }
        // The directions of the sketch the feature was drawn in come first: they lie in its face,
        // so the copies land on the part whatever way it stands in the model.
        if (drawn != nullptr) {
            direction->addItem(tr("Across the sketch (to the right as it was drawn)"), 10);
            direction->addItem(tr("Up the sketch (upwards as it was drawn)"), 11);
        }
        direction->addItems(axes);
        if (flatFace) {
            direction->addItem(tr("Perpendicular to the selected face"));
        } else if (roundFace) {
            direction->addItem(tr("Along the axis of the selected face"));
        }
        faceOffered = flatFace || roundFace;
        form->addRow(tr("Direction:"), direction);
        count = spin(value(ctrl3d::geom::kParamCount, 3), 1, 1000, 0);
        form->addRow(tr("Count (with the original):"), count);
        spacing = new LengthSpin(&dialog);
        spacing->setRange(-100000, 100000);
        spacing->setValue(value(ctrl3d::geom::kParamSpacing, 20));
        form->addRow(tr("Spacing (negative = the other way):"), spacing);
        const bool hasSecond = value(ctrl3d::geom::kParamCount2, 1) > 1.5;
        second = new QComboBox(&dialog);
        second->addItem(tr("none"));
        if (hasSecond) {
            second->addItem(tr("Keep the present one"));
            second->setCurrentIndex(1);
        }
        if (drawn != nullptr) {
            second->addItem(tr("Across the sketch (to the right as it was drawn)"), 10);
            second->addItem(tr("Up the sketch (upwards as it was drawn)"), 11);
        }
        second->addItems(axes);
        form->addRow(tr("Second direction:"), second);
        count2 = spin(hasSecond ? value(ctrl3d::geom::kParamCount2, 2) : 2, 2, 1000, 0);
        form->addRow(tr("Count in 2nd direction:"), count2);
        spacing2 = new LengthSpin(&dialog);
        spacing2->setRange(-100000, 100000);
        spacing2->setValue(value(ctrl3d::geom::kParamSpacing2, 20));
        form->addRow(tr("Spacing in 2nd direction:"), spacing2);
    } else if (!mirror) {
        if (editing) {
            direction->addItem(tr("Keep the present axis"));
        }
        direction->addItem(tr("X axis through the origin"));
        direction->addItem(tr("Y axis through the origin"));
        direction->addItem(tr("Z axis through the origin"));
        if (roundFace) {
            direction->addItem(tr("Axis of the selected round face"));
            faceOffered = true;
        }
        if (!editing) {
            direction->setCurrentIndex(roundFace ? 3 : 2);
        }
        form->addRow(tr("Axis:"), direction);
        count = spin(value(ctrl3d::geom::kParamCount, 6), 2, 1000, 0);
        form->addRow(tr("Count (with the original):"), count);
        angle = spin(value(ctrl3d::geom::kParamAngle, 360), -360, 360, 2);
        angle->setSuffix(QStringLiteral("°"));
        form->addRow(tr("Total angle:"), angle);
    } else {
        if (editing) {
            direction->addItem(tr("Keep the present plane"));
        }
        direction->addItem(tr("Right plane (YZ)"));
        direction->addItem(tr("Top plane (XZ)"));
        direction->addItem(tr("Front plane (XY)"));
        if (flatFace) {
            direction->addItem(tr("Selected face of the model"));
            faceOffered = true;
            if (!editing) {
                direction->setCurrentIndex(3);
            }
        }
        form->addRow(tr("Mirror plane:"), direction);
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }

    const auto setVector = [&](const char* prefix, const std::array<double, 3>& vector) {
        const char* names3[] = {"X", "Y", "Z"};
        for (std::size_t i = 0; i < 3; ++i) {
            params[std::string(prefix) + names3[i]] = vector[i];
        }
    };
    const auto axisVector = [](int index) {
        std::array<double, 3> vector = {0, 0, 0};
        vector[static_cast<std::size_t>(index)] = 1.0;
        return vector;
    };
    const int sketchWays = linear && drawn != nullptr ? 2 : 0;
    const int byData = direction->currentData().isValid() ? direction->currentData().toInt() : 0;
    const int choice = byData >= 10 ? -2 : direction->currentIndex() - keep - sketchWays;
    if (byData >= 10 && drawn != nullptr) {
        setVector("dir", byData == 10 ? drawn->x : drawn->y);
    } else if (choice >= 3 && faceOffered && anchor) {
        setVector("dir", anchor->direction);
        if (!linear) {
            setVector("point", anchor->point);
        }
    } else if (choice >= 0) {
        setVector("dir", axisVector(choice));
        if (!linear) {
            setVector("point", {0.0, 0.0, 0.0});
        }
    }
    if (linear) {
        params[ctrl3d::geom::kParamCount] = count->value();
        params[ctrl3d::geom::kParamSpacing] = spacing->value();
        const bool hadSecond = second->count() == 5 + sketchWays;  // with "keep the present one"
        const int picked = second->currentIndex();
        if (picked == 0) {
            for (const char* key : {"dir2X", "dir2Y", "dir2Z", ctrl3d::geom::kParamCount2,
                                    ctrl3d::geom::kParamSpacing2}) {
                params.erase(key);
            }
        } else {
            const int data2 = second->currentData().isValid() ? second->currentData().toInt() : 0;
            const int axisIndex = picked - (hadSecond ? 2 : 1) - sketchWays;
            if (data2 >= 10 && drawn != nullptr) {
                setVector("dir2", data2 == 10 ? drawn->x : drawn->y);
            } else if (axisIndex >= 0) {
                setVector("dir2", axisVector(axisIndex));
            }
            params[ctrl3d::geom::kParamCount2] = count2->value();
            params[ctrl3d::geom::kParamSpacing2] = spacing2->value();
        }
    } else if (!mirror) {
        params[ctrl3d::geom::kParamCount] = count->value();
        params[ctrl3d::geom::kParamAngle] = angle->value();
    }
    Feature probe;
    probe.type = type;
    probe.params = params;
    std::string error;
    if (ctrl3d::geom::patternPlacements(probe, error).empty()) {
        statusBar()->showMessage(tr("The pattern cannot be made: %1").arg(QString::fromStdString(error)),
                                 7000);
        return false;
    }
    return true;
}

// Linear pattern, circular pattern or mirror of the features selected in the
// tree. Directions, axes and planes are those of the model, or come from the
// face selected in the view.
void MainWindow::repeatFeatures(FeatureType type) {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    std::vector<FeatureId> sources;
    QStringList names;
    for (const FeatureId id : selectedFeatures()) {
        const Feature* feature = m_document.find(id);
        if (feature == nullptr) {
            continue;
        }
        switch (feature->type) {
            case FeatureType::Extrude:
            case FeatureType::Cut:
            case FeatureType::Revolve:
            case FeatureType::LinearPattern:
            case FeatureType::CircularPattern:
            case FeatureType::Mirror:
            case FeatureType::Hole:
            case FeatureType::Sweep:
            case FeatureType::Loft:
            case FeatureType::Form:
            case FeatureType::EdgeFlange:
            case FeatureType::SketchedBend:
                sources.push_back(id);
                names << displayName(*feature);
                break;
            default:
                break;
        }
    }
    if (sources.empty() && type != FeatureType::Mirror) {
        statusBar()->showMessage(
            tr("First select in the tree the features to repeat (extrude, cut, revolve or "
               "pattern). Shift adds more."),
            7000);
        return;
    }
    std::map<std::string, double> params;
    // The sketch the first of them was drawn in: its directions are offered for a linear pattern.
    std::optional<ctrl3d::core::SketchFrame> drawn;
    for (const FeatureId id : sources) {
        const Feature* source = m_document.find(id);
        const std::vector<FeatureId> its = source != nullptr ? ctrl3d::geom::sketchesOf(*source) : std::vector<FeatureId>{};
        if (its.empty()) {
            continue;
        }
        const Feature* sketch = m_document.find(its.front());
        if (sketch != nullptr && sketch->sketch) {
            drawn = ctrl3d::core::frameOf(*sketch->sketch);
            break;
        }
    }
    if (!askRepeat(type, sources.empty() ? tr("whole body") : names.join(QStringLiteral(", ")),
                   params, false, drawn ? &*drawn : nullptr)) {
        return;
    }
    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(type, "", std::move(params));
    command->setSources(std::move(sources));
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) {
        selectFeature(added->featureId(), false);
    }
}

void MainWindow::blend(bool bevel) {
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("The model has no body yet."), 5000);
        return;
    }
    const std::vector<int> edges = m_viewport->selectedEdges();
    if (edges.empty()) {
        statusBar()->showMessage(
            tr("First click edges of the model. Shift adds more edges to the selection."), 6000);
        return;
    }

    bool accepted = false;
    const double size = askLength(
        this, bevel ? tr("Chamfer") : tr("Fillet"),
        bevel ? tr("Chamfer size (mm):") : tr("Fillet radius (mm):"), 2.0, 0.001,
        10000.0, &accepted);
    if (!accepted) {
        return;
    }

    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        bevel ? FeatureType::Chamfer : FeatureType::Fillet, "",
        std::map<std::string, double>{
            {bevel ? ctrl3d::geom::kParamDistance : ctrl3d::geom::kParamRadius, size}});
    command->setEdges(edges);
    ctrl3d::core::AddFeatureCommand* added = command.get();
    if (execute(std::move(command))) {
        selectFeature(added->featureId(), false);
    }
}

void MainWindow::editFeature(QTreeWidgetItem* item) {
    if (item == nullptr || !item->data(0, Qt::UserRole).isValid()) {
        return;
    }
    const Feature* feature =
        m_document.find(static_cast<FeatureId>(item->data(0, Qt::UserRole).toULongLong()));
    if (feature == nullptr) {
        return;
    }

    // Double click on a sketch opens it; on an extrude, cut, revolve, pattern
    // or mirror it opens the same dialog that created it. Other sizes are edited in the panel below
    // the tree.
    if (feature->sketch) {
        startSketch(feature->id);
        return;
    }
    if (feature->type == FeatureType::Rib) {
        bool accepted = false;
        const double thickness =
            askLength(this, tr("Rib"), tr("Thickness (mm):"),
                      paramOr(*feature, ctrl3d::geom::kParamThickness, 5.0), 0.01, 100000.0, &accepted);
        if (accepted) {
            std::map<std::string, double> params = feature->params;
            params[ctrl3d::geom::kParamThickness] = thickness;
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::EndCap || feature->type == FeatureType::Gusset) {
        std::map<std::string, double> params = feature->params;
        if (feature->type == FeatureType::Gusset ? askGusset(params) : askEndCap(params)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::StructuralMember) {
        std::map<std::string, double> params = feature->params;
        if (askMember(params)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::BaseFlange) {
        std::map<std::string, double> params = feature->params;
        if (askFlange(params, params.count(ctrl3d::geom::kParamDepth) != 0)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::Hole) {
        std::map<std::string, double> params = feature->params;
        if (askHole(params)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::Revolve) {
        const std::vector<FeatureId> sketchIds = ctrl3d::geom::sketchesOf(*feature);
        const Feature* sketch = sketchIds.empty() ? nullptr : m_document.find(sketchIds.front());
        if (sketch == nullptr || !sketch->sketch) {
            return;
        }
        std::map<std::string, double> params = feature->params;
        if (askRevolve(*sketch->sketch, params, true)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type == FeatureType::LinearPattern ||
        feature->type == FeatureType::CircularPattern || feature->type == FeatureType::Mirror) {
        QStringList names;
        for (const FeatureId id : feature->sources) {
            if (const Feature* source = m_document.find(id)) {
                names << displayName(*source);
            }
        }
        std::map<std::string, double> params = feature->params;
        if (askRepeat(feature->type, names.isEmpty() ? tr("whole body") : names.join(QStringLiteral(", ")),
                      params, true)) {
            execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
        }
        return;
    }
    if (feature->type != FeatureType::Extrude && feature->type != FeatureType::Cut) {
        return;
    }
    const bool cut = feature->type == FeatureType::Cut;
    double depth = paramOr(*feature, ctrl3d::geom::kParamDepth, 10.0);
    bool through = paramOr(*feature, ctrl3d::geom::kParamThrough, 0.0) != 0.0;
    bool flip = paramOr(*feature, ctrl3d::geom::kParamFlip, 0.0) != 0.0;
    if (!askSweep(cut, depth, through, flip)) {
        return;
    }
    std::map<std::string, double> params = feature->params;
    params[ctrl3d::geom::kParamDepth] = depth;
    params[ctrl3d::geom::kParamThrough] = through ? 1.0 : 0.0;
    params[ctrl3d::geom::kParamFlip] = flip ? 1.0 : 0.0;
    execute(std::make_unique<ctrl3d::core::SetParamsCommand>(feature->id, std::move(params)));
}
