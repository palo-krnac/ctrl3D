#include "MainWindow.h"

#include <QAction>
#include <QApplication>
#include <QFileDialog>
#include <QFont>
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

#include "Icons.h"
#include "Theme.h"
#include "Viewport.h"

using ctrl3d::core::Document;
using ctrl3d::core::DocumentType;
using ctrl3d::core::Feature;
using ctrl3d::core::FeatureType;

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), m_kernel(ctrl3d::geom::createKernel()) {
    auto* central = new QWidget(this);
    auto* layout = new QVBoxLayout(central);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    layout->addWidget(buildRibbon());

    auto* splitter = new QSplitter(Qt::Horizontal, central);
    m_leftPanel = new QStackedWidget(splitter);
    m_tree = new QTreeWidget(m_leftPanel);
    m_tree->setHeaderHidden(true);
    m_tree->setIconSize(QSize(18, 18));
    m_leftPanel->addWidget(m_tree);  // index 0: feature tree; the property panel comes in M1

    splitter->addWidget(m_leftPanel);
    splitter->addWidget(buildViewArea());
    splitter->addWidget(buildTaskPane());
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 0);
    splitter->setSizes({260, 920, 260});
    layout->addWidget(splitter, 1);

    setCentralWidget(central);
    buildMenus();

    statusBar()->addPermanentWidget(new QLabel(tr("Jadro: %1").arg(QString::fromStdString(m_kernel->name()))));
    statusBar()->addPermanentWidget(new QLabel(tr("MMGS")));
    statusBar()->showMessage(tr("Pripravené"));

    refreshTree();
    updateTitle();
}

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

    // Icons marked "placeholder" are the nearest Tabler icons. The CAD-specific
    // ones (extrude, fillet, shell, ...) will be drawn in the same style.
    QToolBar* features = addRibbonTab(tr("Prvky"));
    features->addAction(makeStub("arrow-bar-up", tr("Vysunutie"), "M1"));      // placeholder
    features->addAction(makeStub("rotate-360", tr("Rotácia"), "M1"));
    features->addAction(makeStub("cut", tr("Odobratie"), "M1"));               // placeholder
    features->addSeparator();
    features->addAction(makeStub("circle-dashed", tr("Zaoblenie"), "M1"));     // placeholder
    features->addAction(makeStub("square-rounded", tr("Skosenie"), "M1"));     // placeholder
    features->addAction(makeStub("box", tr("Škrupina"), "M1"));                // placeholder
    features->addSeparator();
    features->addAction(makeStub("layout-grid", tr("Pole"), "M1"));
    features->addAction(makeStub("stack-2", tr("Referenčná rovina"), "M1"));

    QToolBar* sketch = addRibbonTab(tr("Skica"));
    sketch->addAction(makeStub("pencil", tr("Skica"), "M1"));
    sketch->addAction(makeStub("dimensions", tr("Inteligentná kóta"), "M1"));
    sketch->addSeparator();
    sketch->addAction(makeStub("line", tr("Čiara"), "M1"));
    sketch->addAction(makeStub("rectangle", tr("Obdĺžnik"), "M1"));
    sketch->addAction(makeStub("circle", tr("Kružnica"), "M1"));

    QToolBar* sheetMetal = addRibbonTab(tr("Plechy"));
    sheetMetal->addAction(makeStub("file", tr("Základná príruba"), "M3"));     // placeholder
    sheetMetal->addAction(makeStub("file-export", tr("Rozvin"), "M3"));        // placeholder

    QToolBar* weldments = addRibbonTab(tr("Zvárance"));
    weldments->addAction(makeStub("binary-tree", tr("Konštrukčný profil"), "M3"));  // placeholder

    QToolBar* evaluate = addRibbonTab(tr("Vyhodnotenie"));
    evaluate->addAction(makeStub("ruler-measure", tr("Merať"), "M1"));
    evaluate->addAction(makeStub("cube", tr("Hmotnostné vlastnosti"), "M1"));

    QToolBar* render = addRibbonTab(tr("Render"));
    render->addAction(makeStub("photo", tr("Finálny render"), "M4"));
    render->addAction(makeStub("camera", tr("Kamera"), "M4"));
    render->addAction(makeStub("sun", tr("Scéna a svetlo"), "M4"));

    return m_ribbon;
}

QWidget* MainWindow::buildViewArea() {
    auto* area = new QWidget(this);
    auto* layout = new QVBoxLayout(area);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_viewport = new Viewport(area);

    // Heads-up view toolbar. For now it sits above the view; it will float
    // over the Filament view later.
    auto* bar = new QToolBar(area);
    bar->setMovable(false);
    bar->setIconSize(QSize(20, 20));

    QAction* fit = makeAction("focus-centered", tr("Zobraziť všetko"), tr("Zobraziť všetko (F)"));
    fit->setShortcut(QKeySequence(Qt::Key_F));
    connect(fit, &QAction::triggered, m_viewport, &Viewport::zoomToFit);
    bar->addAction(fit);
    bar->addAction(makeStub("zoom-in-area", tr("Priblížiť oblasť"), "M0"));
    bar->addAction(makeStub("eye", tr("Štýl zobrazenia"), "M0"));
    bar->addSeparator();

    const struct {
        const char* text;
        Viewport::StandardView view;
        Qt::Key key;
    } views[] = {
        {QT_TR_NOOP("Spredu"), Viewport::StandardView::Front, Qt::Key_1},
        {QT_TR_NOOP("Zozadu"), Viewport::StandardView::Back, Qt::Key_2},
        {QT_TR_NOOP("Zľava"), Viewport::StandardView::Left, Qt::Key_3},
        {QT_TR_NOOP("Sprava"), Viewport::StandardView::Right, Qt::Key_4},
        {QT_TR_NOOP("Zhora"), Viewport::StandardView::Top, Qt::Key_5},
        {QT_TR_NOOP("Zdola"), Viewport::StandardView::Bottom, Qt::Key_6},
        {QT_TR_NOOP("Izometria"), Viewport::StandardView::Isometric, Qt::Key_7},
    };
    for (const auto& item : views) {
        auto* action = new QAction(tr(item.text), this);
        action->setShortcut(QKeySequence(Qt::CTRL | item.key));
        const Viewport::StandardView view = item.view;
        connect(action, &QAction::triggered, m_viewport, [this, view] { m_viewport->setStandardView(view); });
        bar->addAction(action);
    }

    layout->addWidget(bar);
    layout->addWidget(m_viewport, 1);
    return area;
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

    QAction* step = makeAction("file-export", tr("Exportovať STEP…"));
    connect(step, &QAction::triggered, this, &MainWindow::exportStep);
    file->addAction(step);

    file->addSeparator();
    QAction* quit = new QAction(tr("&Koniec"), this);
    quit->setShortcut(QKeySequence::Quit);
    connect(quit, &QAction::triggered, this, &QWidget::close);
    file->addAction(quit);

    QMenu* edit = menuBar()->addMenu(tr("&Upraviť"));
    QAction* undo = makeStub("arrow-back-up", tr("&Späť"), "M1");
    undo->setShortcut(QKeySequence::Undo);
    edit->addAction(undo);
    QAction* redo = makeStub("arrow-forward-up", tr("&Znova"), "M1");
    redo->setShortcut(QKeySequence::Redo);
    edit->addAction(redo);
    QAction* rebuild = makeStub("refresh", tr("&Prepočítať"), "M1");
    rebuild->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_B));
    edit->addAction(rebuild);

    QMenu* view = menuBar()->addMenu(tr("&Zobraziť"));
    m_themeAction = makeAction("moon", tr("Tmavá téma"));
    m_themeAction->setCheckable(true);
    connect(m_themeAction, &QAction::triggered, this, &MainWindow::toggleTheme);
    view->addAction(m_themeAction);

    QMenu* help = menuBar()->addMenu(tr("&Pomocník"));
    QAction* testBox = makeAction("cube", tr("Skúšobná kocka (test jadra)"));
    connect(testBox, &QAction::triggered, this, &MainWindow::showTestBox);
    help->addAction(testBox);
}

QString MainWindow::displayName(const Feature& feature) const {
    // The core keeps English names; the base features are translated here.
    if (feature.name == "Front Plane") return tr("Predná rovina");
    if (feature.name == "Top Plane") return tr("Horná rovina");
    if (feature.name == "Right Plane") return tr("Pravá rovina");
    if (feature.name == "Origin") return tr("Počiatok");
    return QString::fromStdString(feature.name);
}

void MainWindow::refreshTree() {
    m_tree->clear();

    auto* root = new QTreeWidgetItem(m_tree);
    root->setText(0, QString::fromStdString(m_document.name()));
    root->setIcon(0, Icons::get("cube"));

    for (const Feature& feature : m_document.features()) {
        auto* item = new QTreeWidgetItem(root);
        item->setText(0, displayName(feature));
        item->setData(0, Qt::UserRole, QVariant::fromValue<qulonglong>(feature.id));
        switch (feature.type) {
            case FeatureType::Plane:  item->setIcon(0, Icons::get("stack-2")); break;
            case FeatureType::Origin: item->setIcon(0, Icons::get("focus-centered")); break;
            case FeatureType::Sketch: item->setIcon(0, Icons::get("pencil")); break;
            default:                  item->setIcon(0, Icons::get("box")); break;
        }
        if (feature.suppressed || !m_document.isActive(feature.id)) {
            QFont font = item->font(0);
            font.setStrikeOut(feature.suppressed);
            item->setFont(0, font);
            item->setForeground(0, Theme::disabled());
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

void MainWindow::newPart() {
    m_document = Document(DocumentType::Part, "Part1");
    m_shape = {};
    m_viewport->setMesh({});
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    refreshTree();
    updateTitle();
    statusBar()->showMessage(tr("Nový diel"), 3000);
}

void MainWindow::showTestBox() {
    m_shape = m_kernel->makeBox(100.0, 60.0, 40.0);
    const ctrl3d::geom::Mesh mesh = m_kernel->tessellate(m_shape);
    m_viewport->setMesh(mesh);
    statusBar()->showMessage(
        tr("Kocka 100 × 60 × 40 mm, %1 trojuholníkov").arg(mesh.triangleCount()), 5000);
}

void MainWindow::exportStep() {
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Nie je čo exportovať. Skúste Pomocník > Skúšobná kocka."), 5000);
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
    statusBar()->showMessage(ok ? tr("Uložené: %1").arg(path) : tr("Export zlyhal: %1").arg(path), 5000);
}

void MainWindow::toggleTheme() {
    const bool dark = m_themeAction->isChecked();
    Theme::apply(*qApp, dark ? Theme::Mode::Dark : Theme::Mode::Light);
    refreshIcons();
}
