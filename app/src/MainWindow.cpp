#include "MainWindow.h"

#include <QAction>
#include <QApplication>
#include <QFileDialog>
#include <QFont>
#include <QInputDialog>
#include <QKeySequence>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QSplitter>
#include <QStackedWidget>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolBar>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "ctrl3d/geom/Model.h"

#include "Icons.h"
#include "Theme.h"

using ctrl3d::core::Document;
using ctrl3d::core::DocumentType;
using ctrl3d::core::Feature;
using ctrl3d::core::FeatureId;
using ctrl3d::core::FeatureType;
using ctrl3d::core::Sketch;
using ctrl3d::core::SketchCircle;
using ctrl3d::core::SketchLine;
using ctrl3d::core::SketchPlane;

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), m_kernel(ctrl3d::geom::createKernel()) {
    auto* central = new QWidget(this);
    auto* layout = new QVBoxLayout(central);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_viewport = new Viewport(central);
    layout->addWidget(buildRibbon());

    auto* splitter = new QSplitter(Qt::Horizontal, central);
    m_leftPanel = new QStackedWidget(splitter);
    m_tree = new QTreeWidget(m_leftPanel);
    m_tree->setHeaderHidden(true);
    m_tree->setIconSize(QSize(18, 18));
    m_leftPanel->addWidget(m_tree);  // index 0: feature tree; the property panel comes later

    splitter->addWidget(m_leftPanel);
    splitter->addWidget(m_viewport);
    splitter->addWidget(buildTaskPane());
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 0);
    splitter->setSizes({260, 920, 260});
    layout->addWidget(splitter, 1);

    setCentralWidget(central);
    buildMenus();

    statusBar()->addPermanentWidget(
        new QLabel(tr("Jadro: %1").arg(QString::fromStdString(m_kernel->name()))));
    statusBar()->addPermanentWidget(new QLabel(tr("mm")));
    statusBar()->showMessage(tr("Vyber rovinu alebo plochu a klikni na Skica."));

    connect(m_viewport, &Viewport::linesDrawn, this,
            [this](const std::vector<SketchLine>& lines) { appendToSketch(lines, {}); });
    connect(m_viewport, &Viewport::circleDrawn, this,
            [this](const SketchCircle& circle) { appendToSketch({}, {circle}); });
    connect(m_viewport, &Viewport::sketchToolChanged, this, &MainWindow::updateActions);
    connect(m_viewport, &Viewport::statusMessage, this,
            [this](const QString& text) { statusBar()->showMessage(text); });
    connect(m_viewport, &Viewport::selectionChanged, this, [this] {
        const int edges = static_cast<int>(m_viewport->selectedEdges().size());
        if (edges > 0) {
            statusBar()->showMessage(tr("Vybrané hrany: %1. Zaoblenie alebo Skosenie ich upraví.")
                                         .arg(edges));
        } else if (m_viewport->hasSelectedFace()) {
            statusBar()->showMessage(tr("Vybraná plocha. Skica na nej začne kreslenie."));
        }
    });
    connect(m_tree, &QTreeWidget::itemDoubleClicked, this,
            [this](QTreeWidgetItem* item, int) { editFeature(item); });

    refreshAll(true);
    updateTitle();
}

// ---------------------------------------------------------------------------
// Building the interface

QAction* MainWindow::makeAction(const QString& icon, const QString& text, const QString& tip) {
    auto* action = new QAction(Icons::get(icon), text, this);
    action->setToolTip(tip.isEmpty() ? text : tip);
    m_iconActions.push_back({action, icon});
    return action;
}

QAction* MainWindow::makeStub(const QString& icon, const QString& text, const QString& milestone) {
    QAction* action = makeAction(icon, text);
    connect(action, &QAction::triggered, this, [this, text, milestone] {
        statusBar()->showMessage(tr("%1: pripravuje sa (%2)").arg(text, milestone), 4000);
    });
    return action;
}

QToolBar* MainWindow::addRibbonTab(const QString& title) {
    auto* bar = new QToolBar(m_ribbon);
    bar->setMovable(false);
    bar->setIconSize(QSize(28, 28));
    bar->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    m_ribbon->addTab(bar, title);
    return bar;
}

QWidget* MainWindow::buildRibbon() {
    m_ribbon = new QTabWidget(this);
    m_ribbon->setDocumentMode(true);
    m_ribbon->setFixedHeight(104);

    // Sketch tools, shared by the Features and Sketch tabs.
    m_sketchAction = makeAction("pencil", tr("Skica"),
                                tr("Začať skicu na vybranej rovine alebo ploche, alebo ju ukončiť"));
    m_sketchAction->setCheckable(true);
    connect(m_sketchAction, &QAction::triggered, this, &MainWindow::toggleSketch);

    m_lineAction = makeAction("line", tr("Čiara"), tr("Čiara: klikaj body, pravé tlačidlo ukončí"));
    m_rectangleAction = makeAction("rectangle", tr("Obdĺžnik"), tr("Obdĺžnik: dva protiľahlé rohy"));
    m_circleAction = makeAction("circle", tr("Kružnica"), tr("Kružnica: stred a bod na obvode"));
    const struct {
        QAction* action;
        Viewport::SketchTool tool;
    } tools[] = {{m_lineAction, Viewport::SketchTool::Line},
                 {m_rectangleAction, Viewport::SketchTool::Rectangle},
                 {m_circleAction, Viewport::SketchTool::Circle}};
    for (const auto& item : tools) {
        item.action->setCheckable(true);
        const Viewport::SketchTool tool = item.tool;
        connect(item.action, &QAction::triggered, this, [this, tool] { chooseTool(tool); });
    }

    // Icons marked "placeholder" are the nearest Tabler icons. The CAD-specific
    // ones (extrude, fillet, shell, ...) will be drawn in the same style.
    QToolBar* features = addRibbonTab(tr("Prvky"));
    features->addAction(m_sketchAction);
    features->addSeparator();
    QAction* extrude = makeAction("arrow-bar-up", tr("Vysunutie"),               // placeholder
                                  tr("Pridať materiál vysunutím uzavretej skice"));
    connect(extrude, &QAction::triggered, this, [this] { sweep(false); });
    features->addAction(extrude);
    QAction* cut = makeAction("cut", tr("Odobratie"),                            // placeholder
                              tr("Odobrať materiál podľa uzavretej skice, napríklad dieru"));
    connect(cut, &QAction::triggered, this, [this] { sweep(true); });
    features->addAction(cut);
    features->addAction(makeStub("rotate-360", tr("Rotácia"), "M1"));
    features->addSeparator();
    QAction* fillet = makeAction("circle-dashed", tr("Zaoblenie"),               // placeholder
                                 tr("Zaobliť vybrané hrany"));
    connect(fillet, &QAction::triggered, this, [this] { blend(false); });
    features->addAction(fillet);
    QAction* chamfer = makeAction("square-rounded", tr("Skosenie"),              // placeholder
                                  tr("Skosiť vybrané hrany"));
    connect(chamfer, &QAction::triggered, this, [this] { blend(true); });
    features->addAction(chamfer);
    features->addAction(makeStub("box", tr("Škrupina"), "M1"));                  // placeholder
    features->addSeparator();
    features->addAction(makeStub("layout-grid", tr("Pole"), "M1"));
    features->addAction(makeStub("stack-2", tr("Referenčná rovina"), "M1"));

    QToolBar* sketch = addRibbonTab(tr("Skica"));
    sketch->addAction(m_sketchAction);
    sketch->addSeparator();
    sketch->addAction(m_lineAction);
    sketch->addAction(m_rectangleAction);
    sketch->addAction(m_circleAction);
    sketch->addSeparator();
    sketch->addAction(makeStub("dimensions", tr("Inteligentná kóta"), "M1"));

    QToolBar* sheetMetal = addRibbonTab(tr("Plechy"));
    sheetMetal->addAction(makeStub("file", tr("Základná príruba"), "M3"));     // placeholder
    sheetMetal->addAction(makeStub("file-export", tr("Rozvin"), "M3"));        // placeholder

    QToolBar* weldments = addRibbonTab(tr("Zvárance"));
    weldments->addAction(makeStub("binary-tree", tr("Konštrukčný profil"), "M3"));  // placeholder

    QToolBar* evaluate = addRibbonTab(tr("Vyhodnotenie"));
    evaluate->addAction(makeStub("ruler-measure", tr("Merať"), "M1"));
    QAction* mass = makeAction("cube", tr("Objem"), tr("Objem telesa"));
    connect(mass, &QAction::triggered, this, [this] {
        if (m_shape.isNull()) {
            statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 4000);
        } else {
            statusBar()->showMessage(
                tr("Objem: %1 mm³").arg(m_kernel->volume(m_shape), 0, 'f', 2));
        }
    });
    evaluate->addAction(mass);

    QToolBar* render = addRibbonTab(tr("Render"));
    render->addAction(makeStub("photo", tr("Finálny render"), "M4"));
    render->addAction(makeStub("camera", tr("Kamera"), "M4"));
    render->addAction(makeStub("sun", tr("Scéna a svetlo"), "M4"));

    return m_ribbon;
}

QWidget* MainWindow::buildTaskPane() {
    auto* pane = new QTabWidget(this);
    pane->setDocumentMode(true);
    for (const QString& title : {tr("Knižnica"), tr("Materiály"), tr("Vzhľady")}) {
        auto* list = new QListWidget(pane);
        list->addItem(tr("Zatiaľ prázdne"));
        list->setEnabled(false);
        pane->addTab(list, title);
    }
    return pane;
}

void MainWindow::buildMenus() {
    QMenu* file = menuBar()->addMenu(tr("&Súbor"));
    QAction* newAction = makeAction("file-plus", tr("&Nový diel"));
    newAction->setShortcut(QKeySequence::New);
    connect(newAction, &QAction::triggered, this, &MainWindow::newPart);
    file->addAction(newAction);

    QAction* open = makeStub("folder-open", tr("&Otvoriť…"), "M1");
    open->setShortcut(QKeySequence::Open);
    file->addAction(open);

    QAction* save = makeStub("device-floppy", tr("&Uložiť"), "M1");
    save->setShortcut(QKeySequence::Save);
    file->addAction(save);

    QAction* importAction = makeAction("file", tr("&Importovať STEP…"));
    connect(importAction, &QAction::triggered, this, &MainWindow::importStep);
    file->addAction(importAction);

    QAction* step = makeAction("file-export", tr("Exportovať STEP…"));
    connect(step, &QAction::triggered, this, &MainWindow::exportStep);
    file->addAction(step);

    file->addSeparator();
    QAction* quit = new QAction(tr("&Koniec"), this);
    quit->setShortcut(QKeySequence::Quit);
    connect(quit, &QAction::triggered, this, &QWidget::close);
    file->addAction(quit);

    QMenu* edit = menuBar()->addMenu(tr("&Upraviť"));
    m_undoAction = makeAction("arrow-back-up", tr("&Späť"));
    m_undoAction->setShortcut(QKeySequence::Undo);
    connect(m_undoAction, &QAction::triggered, this, &MainWindow::undo);
    edit->addAction(m_undoAction);

    m_redoAction = makeAction("arrow-forward-up", tr("&Znova"));
    m_redoAction->setShortcut(QKeySequence::Redo);
    connect(m_redoAction, &QAction::triggered, this, &MainWindow::redo);
    edit->addAction(m_redoAction);

    QAction* remove = makeAction("x", tr("Z&mazať prvok"));
    remove->setShortcut(QKeySequence::Delete);
    connect(remove, &QAction::triggered, this, &MainWindow::deleteSelected);
    edit->addAction(remove);

    QAction* rebuild = makeAction("refresh", tr("&Prepočítať"));
    rebuild->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_B));
    connect(rebuild, &QAction::triggered, this, [this] { refreshAll(); });
    edit->addAction(rebuild);

    QMenu* view = menuBar()->addMenu(tr("&Zobraziť"));
    m_themeAction = makeAction("moon", tr("Tmavá téma"));
    m_themeAction->setCheckable(true);
    connect(m_themeAction, &QAction::triggered, this, &MainWindow::toggleTheme);
    view->addAction(m_themeAction);
}

// ---------------------------------------------------------------------------
// Refreshing

bool MainWindow::execute(std::unique_ptr<ctrl3d::core::Command> command) {
    if (!m_history.execute(m_document, std::move(command))) {
        return false;
    }
    refreshAll();
    return true;
}

void MainWindow::refreshAll(bool fit) {
    // The sketch being edited may have been removed by undo.
    if (m_activeSketch != 0 && m_document.find(m_activeSketch) == nullptr) {
        m_activeSketch = 0;
        m_viewport->endSketch();
    }
    refreshTree();
    rebuildModel(fit);
    updateSketchView();
    updateActions();
}

void MainWindow::rebuildModel(bool fit) {
    const ctrl3d::geom::BuildResult built = ctrl3d::geom::buildModel(*m_kernel, m_document);
    m_shape = built.shape;
    m_viewport->setMesh(m_shape.isNull() ? ctrl3d::geom::Mesh{} : m_kernel->tessellate(m_shape),
                        fit);
    if (!built.errors.empty()) {
        statusBar()->showMessage(
            tr("Prepočet: %1").arg(QString::fromStdString(built.errors.front())), 8000);
    }
}

void MainWindow::updateSketchView() {
    std::vector<Sketch> sketches;
    int active = -1;
    for (const Feature& feature : m_document.features()) {
        if (!feature.sketch || feature.suppressed) {
            continue;
        }
        if (feature.id == m_activeSketch) {
            active = static_cast<int>(sketches.size());
        }
        sketches.push_back(*feature.sketch);
    }
    m_viewport->setSketches(std::move(sketches), active);
}

void MainWindow::updateActions() {
    const bool sketching = m_activeSketch != 0;
    m_sketchAction->setChecked(sketching);
    m_sketchAction->setText(sketching ? tr("Ukončiť skicu") : tr("Skica"));
    const Viewport::SketchTool tool = m_viewport->sketchTool();
    m_lineAction->setChecked(sketching && tool == Viewport::SketchTool::Line);
    m_rectangleAction->setChecked(sketching && tool == Viewport::SketchTool::Rectangle);
    m_circleAction->setChecked(sketching && tool == Viewport::SketchTool::Circle);
    m_undoAction->setEnabled(m_history.canUndo());
    m_redoAction->setEnabled(m_history.canRedo());
}

QString MainWindow::displayName(const Feature& feature) const {
    // The core keeps English names; they are translated for display here.
    if (feature.name == "Front Plane") return tr("Predná rovina");
    if (feature.name == "Top Plane") return tr("Horná rovina");
    if (feature.name == "Right Plane") return tr("Pravá rovina");
    if (feature.name == "Origin") return tr("Počiatok");

    const QString name = QString::fromStdString(feature.name);
    const struct {
        const char* english;
        QString local;
    } automatic[] = {{"Sketch", tr("Skica")},      {"Extrude", tr("Vysunutie")},
                     {"Cut", tr("Odobratie")},     {"Revolve", tr("Rotácia")},
                     {"Fillet", tr("Zaoblenie")},  {"Chamfer", tr("Skosenie")},
                     {"Plane", tr("Rovina")},      {"Import", tr("Import")}};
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
    const FeatureId previous = selectedFeature();
    m_tree->clear();

    auto* root = new QTreeWidgetItem(m_tree);
    root->setText(0, QString::fromStdString(m_document.name()));
    root->setIcon(0, Icons::get("cube"));

    for (const Feature& feature : m_document.features()) {
        auto* item = new QTreeWidgetItem(root);
        QString text = displayName(feature);
        if (feature.id == m_activeSketch) {
            text += tr(" (upravuje sa)");
        }
        item->setText(0, text);
        item->setData(0, Qt::UserRole, QVariant::fromValue<qulonglong>(feature.id));
        switch (feature.type) {
            case FeatureType::Plane:   item->setIcon(0, Icons::get("stack-2")); break;
            case FeatureType::Origin:  item->setIcon(0, Icons::get("focus-centered")); break;
            case FeatureType::Sketch:  item->setIcon(0, Icons::get("pencil")); break;
            case FeatureType::Extrude: item->setIcon(0, Icons::get("arrow-bar-up")); break;
            case FeatureType::Cut:     item->setIcon(0, Icons::get("cut")); break;
            case FeatureType::Fillet:  item->setIcon(0, Icons::get("circle-dashed")); break;
            case FeatureType::Chamfer: item->setIcon(0, Icons::get("square-rounded")); break;
            case FeatureType::Import:  item->setIcon(0, Icons::get("file")); break;
            default:                   item->setIcon(0, Icons::get("box")); break;
        }
        if (feature.suppressed || !m_document.isActive(feature.id)) {
            QFont font = item->font(0);
            font.setStrikeOut(feature.suppressed);
            item->setFont(0, font);
            item->setForeground(0, Theme::disabled());
        }
        if (feature.id == previous) {
            m_tree->setCurrentItem(item);
        }
    }
    root->setExpanded(true);
}

void MainWindow::refreshIcons() {
    for (const IconAction& entry : m_iconActions) {
        entry.action->setIcon(Icons::get(entry.icon));
    }
    refreshTree();
    m_viewport->update();
}

void MainWindow::updateTitle() {
    setWindowTitle(QStringLiteral("%1 - ctrl3D").arg(QString::fromStdString(m_document.name())));
}

FeatureId MainWindow::selectedFeature() const {
    const QTreeWidgetItem* item = m_tree->currentItem();
    if (item == nullptr || !item->data(0, Qt::UserRole).isValid()) {
        return 0;
    }
    return static_cast<FeatureId>(item->data(0, Qt::UserRole).toULongLong());
}

// ---------------------------------------------------------------------------
// File and edit commands

void MainWindow::newPart() {
    m_viewport->endSketch();
    m_activeSketch = 0;
    m_document = Document(DocumentType::Part, "Part1");
    m_history.clear();
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    refreshAll(true);
    updateTitle();
    statusBar()->showMessage(tr("Nový diel"), 3000);
}

void MainWindow::importStep() {
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Import STEP vyžaduje zostavenie s Open CASCADE."), 5000);
        return;
    }
    const QString path = QFileDialog::getOpenFileName(this, tr("Importovať STEP"), {},
                                                      tr("STEP (*.step *.stp *.STEP *.STP)"));
    if (path.isEmpty()) {
        return;
    }
    if (m_activeSketch != 0) {
        finishSketch();
    }
    statusBar()->showMessage(tr("Načítavam %1…").arg(path));
    QApplication::setOverrideCursor(Qt::WaitCursor);
    QApplication::processEvents();

    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(FeatureType::Import);
    command->setPath(path.toStdString());
    m_history.execute(m_document, std::move(command));
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    refreshAll(true);

    QApplication::restoreOverrideCursor();
    if (!m_shape.isNull()) {
        statusBar()->showMessage(tr("Importované: %1").arg(path), 5000);
    }
}

void MainWindow::exportStep() {
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Nie je čo exportovať, model nemá teleso."), 5000);
        return;
    }
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Export STEP vyžaduje zostavenie s Open CASCADE."), 5000);
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, tr("Exportovať STEP"), {},
                                                      tr("STEP (*.step *.stp)"));
    if (path.isEmpty()) {
        return;
    }
    const bool ok = m_kernel->exportStep(m_shape, path.toStdString());
    statusBar()->showMessage(ok ? tr("Uložené: %1").arg(path) : tr("Export zlyhal: %1").arg(path),
                             5000);
}

void MainWindow::toggleTheme() {
    const bool dark = m_themeAction->isChecked();
    Theme::apply(*qApp, dark ? Theme::Mode::Dark : Theme::Mode::Light);
    refreshIcons();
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
    const FeatureId id = selectedFeature();
    if (id == 0) {
        statusBar()->showMessage(tr("Vyber prvok v strome."), 4000);
        return;
    }
    if (id == m_activeSketch) {
        finishSketch();
    }
    if (!execute(std::make_unique<ctrl3d::core::RemoveFeatureCommand>(id))) {
        statusBar()->showMessage(tr("Základné roviny a počiatok sa zmazať nedajú."), 4000);
    }
}

// ---------------------------------------------------------------------------
// Sketching

void MainWindow::toggleSketch() {
    if (m_activeSketch != 0) {
        finishSketch();
        return;
    }

    // Where to sketch: a selected face of the body, else a plane selected in
    // the tree, else the front plane.
    Sketch plane;
    if (const auto face = m_viewport->selectedFacePlane()) {
        plane = *face;
    } else if (m_viewport->hasSelectedFace()) {
        statusBar()->showMessage(
            tr("Skica zatiaľ ide len na rovinnú plochu rovnobežnú so základnou rovinou."), 6000);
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
    m_activeSketch = existing;
    m_viewport->beginSketch(*feature->sketch);
    m_viewport->setSketchTool(Viewport::SketchTool::Line);
    refreshAll();
    m_viewport->zoomToFit();
    m_ribbon->setCurrentIndex(1);  // the Sketch tab
    statusBar()->showMessage(
        tr("Skica: kresli čiarou, obdĺžnikom alebo kružnicou. Pravé tlačidlo ukončí reťaz čiar."));
}

void MainWindow::finishSketch() {
    if (m_activeSketch == 0) {
        return;
    }
    const Feature* feature = m_document.find(m_activeSketch);
    const bool closed = feature != nullptr && feature->sketch &&
                        !ctrl3d::core::findProfiles(*feature->sketch).empty();
    m_activeSketch = 0;
    m_viewport->endSketch();
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    m_ribbon->setCurrentIndex(0);  // back to Features
    refreshAll();
    m_viewport->zoomToFit();
    statusBar()->showMessage(closed ? tr("Skica je uzavretá. Pokračuj cez Vysunutie alebo Odobratie.")
                                    : tr("Skica nemá uzavretý profil, vysunúť sa zatiaľ nedá."),
                             6000);
}

void MainWindow::chooseTool(Viewport::SketchTool tool) {
    if (m_activeSketch == 0) {
        toggleSketch();
        if (m_activeSketch == 0) {
            updateActions();
            return;
        }
    }
    // Clicking the active tool again turns it off.
    m_viewport->setSketchTool(m_viewport->sketchTool() == tool ? Viewport::SketchTool::None : tool);
    updateActions();
}

void MainWindow::appendToSketch(const std::vector<SketchLine>& lines,
                                const std::vector<SketchCircle>& circles) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        return;
    }
    Sketch sketch = *feature->sketch;
    sketch.lines.insert(sketch.lines.end(), lines.begin(), lines.end());
    sketch.circles.insert(sketch.circles.end(), circles.begin(), circles.end());
    execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
}

// ---------------------------------------------------------------------------
// Features

void MainWindow::sweep(bool cut) {
    // Which sketch: the one being edited, the one selected in the tree, or
    // the last one in the tree.
    FeatureId sketchId = m_activeSketch;
    if (sketchId == 0) {
        const Feature* selected = m_document.find(selectedFeature());
        if (selected != nullptr && selected->sketch) {
            sketchId = selected->id;
        }
    }
    if (sketchId == 0) {
        for (const Feature& feature : m_document.features()) {
            if (feature.sketch) {
                sketchId = feature.id;
            }
        }
    }
    const Feature* sketch = m_document.find(sketchId);
    if (sketch == nullptr || !sketch->sketch) {
        statusBar()->showMessage(tr("Najprv nakresli skicu."), 5000);
        return;
    }
    if (ctrl3d::core::findProfiles(*sketch->sketch).empty()) {
        statusBar()->showMessage(
            tr("Skica nemá uzavretý profil. Čiary musia na seba nadväzovať až do začiatku."), 6000);
        return;
    }
    if (cut && m_shape.isNull()) {
        statusBar()->showMessage(tr("Odobratie potrebuje teleso. Najprv niečo vysuň."), 5000);
        return;
    }

    bool accepted = false;
    const double depth = QInputDialog::getDouble(
        this, cut ? tr("Odobratie") : tr("Vysunutie"),
        cut ? tr("Hĺbka na obe strany od skice (mm):") : tr("Výška vysunutia (mm):"),
        cut ? 1000.0 : 10.0, 0.001, 100000.0, 3, &accepted);
    if (!accepted) {
        return;
    }

    if (m_activeSketch != 0) {
        m_activeSketch = 0;
        m_viewport->endSketch();
        m_ribbon->setCurrentIndex(0);
    }
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    m_history.execute(m_document,
                      std::make_unique<ctrl3d::core::AddFeatureCommand>(
                          cut ? FeatureType::Cut : FeatureType::Extrude, "",
                          std::map<std::string, double>{
                              {ctrl3d::geom::kParamSketch, static_cast<double>(sketchId)},
                              {ctrl3d::geom::kParamDepth, depth}}));
    refreshAll(true);
}

void MainWindow::blend(bool bevel) {
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 5000);
        return;
    }
    const std::vector<int> edges = m_viewport->selectedEdges();
    if (edges.empty()) {
        statusBar()->showMessage(
            tr("Najprv klikni na hrany modelu. Ctrl pridáva ďalšie hrany do výberu."), 6000);
        return;
    }

    bool accepted = false;
    const double size = QInputDialog::getDouble(
        this, bevel ? tr("Skosenie") : tr("Zaoblenie"),
        bevel ? tr("Veľkosť skosenia (mm):") : tr("Polomer zaoblenia (mm):"), 2.0, 0.001,
        10000.0, 3, &accepted);
    if (!accepted) {
        return;
    }

    auto command = std::make_unique<ctrl3d::core::AddFeatureCommand>(
        bevel ? FeatureType::Chamfer : FeatureType::Fillet, "",
        std::map<std::string, double>{
            {bevel ? ctrl3d::geom::kParamDistance : ctrl3d::geom::kParamRadius, size}});
    command->setEdges(edges);
    execute(std::move(command));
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

    // Double click on a sketch edits it; on a feature it edits its size.
    if (feature->sketch) {
        if (m_activeSketch != 0) {
            finishSketch();
        }
        startSketch(feature->id);
        return;
    }

    const char* key = nullptr;
    QString label;
    switch (feature->type) {
        case FeatureType::Extrude: key = ctrl3d::geom::kParamDepth; label = tr("Výška vysunutia (mm):"); break;
        case FeatureType::Cut:     key = ctrl3d::geom::kParamDepth; label = tr("Hĺbka odobratia (mm):"); break;
        case FeatureType::Fillet:  key = ctrl3d::geom::kParamRadius; label = tr("Polomer zaoblenia (mm):"); break;
        case FeatureType::Chamfer: key = ctrl3d::geom::kParamDistance; label = tr("Veľkosť skosenia (mm):"); break;
        default: return;
    }
    const auto current = feature->params.find(key);
    bool accepted = false;
    const double value = QInputDialog::getDouble(
        this, displayName(*feature), label, current != feature->params.end() ? current->second : 1.0,
        0.001, 100000.0, 3, &accepted);
    if (accepted) {
        execute(std::make_unique<ctrl3d::core::SetParamCommand>(feature->id, key, value));
    }
}
