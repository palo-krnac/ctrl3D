#include "MainWindow.h"

#include "SettingsDialog.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <cmath>
#include <functional>
#include <string>

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QColorDialog>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFileDialog>
#include <QDir>
#include <QFileInfo>
#include <QFont>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeySequence>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QSplitter>
#include <QStatusBar>
#include <QTabBar>
#include <QTabWidget>
#include <QToolBar>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>

#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/FreeCadImport.h"

#include "Icons.h"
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

QDoubleSpinBox* makeSpin(double value, QWidget* parent) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setDecimals(3);
    spin->setRange(0.001, 1000000.0);
    spin->setSuffix(QStringLiteral(" mm"));
    spin->setKeyboardTracking(false);  // apply on Enter or when leaving the field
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
    splitter->addWidget(m_viewport);
    splitter->addWidget(buildTaskPane());
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 0);
    splitter->setSizes({280, 940, 220});
    layout->addWidget(splitter, 1);

    setCentralWidget(central);
    buildMenus();

    auto* renderInfo = new QLabel(this);
    statusBar()->addPermanentWidget(renderInfo);
    connect(m_viewport, &Viewport::renderInfoChanged, renderInfo, &QLabel::setText);
    statusBar()->addPermanentWidget(
        new QLabel(tr("Jadro: %1").arg(QString::fromStdString(m_kernel->name()))));
    statusBar()->addPermanentWidget(new QLabel(tr("mm")));
    statusBar()->showMessage(tr("Vyber rovinu alebo plochu a klikni na Skica."));

    connect(m_viewport, &Viewport::fragmentDrawn, this, &MainWindow::appendToSketch);
    connect(m_viewport, &Viewport::dimensionPlaced, this, &MainWindow::placeDimension);
    connect(m_viewport, &Viewport::dimensionEditRequested, this, &MainWindow::editDimension);
    connect(m_viewport, &Viewport::entitySelected, this, &MainWindow::updateProperties);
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
            statusBar()->showMessage(tr("Vybraná skica. Vysunutie alebo Odobratie ju použije."));
        }
    });
    connect(m_viewport, &Viewport::modelDragged, this, &MainWindow::dragComponent);
    connect(m_viewport, &Viewport::modelDragFinished, this, &MainWindow::finishComponentDrag);
    connect(m_viewport, &Viewport::selectionChanged, this, [this] {
        if (isAssembly() && m_pendingMate.active) {
            pickForMate();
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
                tr("Vybrané hrany: %1. Shift pridáva ďalšie. Zaoblenie alebo Skosenie ich upraví.")
                    .arg(edges));
        } else if (m_viewport->hasSelectedFace()) {
            statusBar()->showMessage(tr("Vybraná plocha. Skica na nej začne kreslenie."));
        }
    });
    connect(m_tree, &QTreeWidget::itemDoubleClicked, this,
            [this](QTreeWidgetItem* item, int) {
                if (isAssembly()) {
                    openComponent();
                } else {
                    editFeature(item);
                }
            });
    connect(m_tree, &QTreeWidget::itemSelectionChanged, this, [this] {
        if (!m_refreshing) {
            updateSketchView();
            updateProperties();
        }
    });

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
    m_sketchAction = makeAction("skica", "pencil", tr("Skica"),
                                tr("Začať skicu na vybranej rovine alebo ploche, alebo ju ukončiť"));
    m_sketchAction->setCheckable(true);
    connect(m_sketchAction, &QAction::triggered, this, &MainWindow::toggleSketch);

    m_selectAction = makeAction("vyber", "pointer", tr("Výber"), tr("Vybrať čiaru, kružnicu alebo kótu (Esc)"));
    m_lineAction = makeAction("ciara", "line", tr("Čiara"), tr("Čiara: klikaj body, pravé tlačidlo ukončí"));
    m_rectangleAction = makeAction("obdlznik", "rectangle", tr("Obdĺžnik"), tr("Obdĺžnik: dva protiľahlé rohy"));
    m_circleAction = makeAction("kruznica", "circle", tr("Kružnica"), tr("Kružnica: stred a bod na obvode"));
    m_arcAction = makeAction("obluk", "arc", tr("Oblúk"),
                             tr("Oblúk: stred, začiatok a koniec; smer určíš pohybom myši"));
    m_trimAction = makeAction("orezat", "scissors", tr("Orezať"),
                              tr("Orezať: klikni na časť čiary, oblúka alebo kružnice, ktorá má zmiznúť"));
    m_dimensionAction = makeAction("inteligentna-kota", "dimensions", tr("Inteligentná kóta"),
        tr("Kóta: klikni na čiaru, kružnicu alebo dva body, potom umiestni text a zadaj hodnotu"));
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
                 {m_dimensionAction, Viewport::SketchTool::Dimension}};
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
    QAction* extrude = makeAction("vysunutie", "arrow-bar-up", tr("Vysunutie"),               // placeholder
                                  tr("Pridať materiál vysunutím vybranej skice"));
    connect(extrude, &QAction::triggered, this, [this] { sweep(false); });
    features->addAction(extrude);
    QAction* cut = makeAction("odobratie", "cut", tr("Odobratie"),                            // placeholder
                              tr("Odobrať materiál podľa vybranej skice, napríklad dieru"));
    connect(cut, &QAction::triggered, this, [this] { sweep(true); });
    features->addAction(cut);
    QAction* revolveAction = makeAction("rotacia", "rotate-360", tr("Rotácia"),
                                        tr("Otočiť profil skice okolo osi: pridá alebo odoberie materiál"));
    connect(revolveAction, &QAction::triggered, this, &MainWindow::revolve);
    features->addAction(revolveAction);
    features->addSeparator();
    QAction* fillet = makeAction("zaoblenie", "circle-dashed", tr("Zaoblenie"),               // placeholder
                                 tr("Zaobliť vybrané hrany"));
    connect(fillet, &QAction::triggered, this, [this] { blend(false); });
    features->addAction(fillet);
    QAction* chamfer = makeAction("skosenie", "square-rounded", tr("Skosenie"),              // placeholder
                                  tr("Skosiť vybrané hrany"));
    connect(chamfer, &QAction::triggered, this, [this] { blend(true); });
    features->addAction(chamfer);
    QAction* shellAction = makeAction("skrupina", "box", tr("Škrupina"),                     // placeholder
                                      tr("Vydutiť teleso: vybraná plocha sa otvorí a ostanú steny zadanej hrúbky"));
    connect(shellAction, &QAction::triggered, this, &MainWindow::addShell);
    features->addAction(shellAction);
    features->addSeparator();
    QAction* linearPattern = makeAction("linearne-pole", "layout-grid", tr("Lineárne pole"),
                                        tr("Zopakovať vybrané prvky v rade alebo v mriežke"));
    connect(linearPattern, &QAction::triggered, this,
            [this] { repeatFeatures(FeatureType::LinearPattern); });
    features->addAction(linearPattern);
    QAction* circularPattern = makeAction("kruhove-pole", "circular-pattern", tr("Kruhové pole"),
                                          tr("Zopakovať vybrané prvky okolo osi"));
    connect(circularPattern, &QAction::triggered, this,
            [this] { repeatFeatures(FeatureType::CircularPattern); });
    features->addAction(circularPattern);
    QAction* mirrorAction = makeAction("zrkadlenie", "flip-vertical", tr("Zrkadlenie"),
                                       tr("Zrkadliť vybrané prvky alebo celé teleso cez rovinu"));
    connect(mirrorAction, &QAction::triggered, this, [this] { repeatFeatures(FeatureType::Mirror); });
    features->addAction(mirrorAction);
    QAction* referencePlane = makeAction("referencna-rovina", "stack-2", tr("Referenčná rovina"),
        tr("Rovina rovnobežná s vybranou plochou alebo rovinou, v zadanej vzdialenosti"));
    connect(referencePlane, &QAction::triggered, this, &MainWindow::addReferencePlane);
    features->addAction(referencePlane);
    features->addSeparator();
    QAction* material = makeAction("material", "material", tr("Materiál"), tr("Materiál a farba dielu"));
    connect(material, &QAction::triggered, this, &MainWindow::showMaterial);
    features->addAction(material);

    QToolBar* sketch = addRibbonTab(tr("Skica"));
    sketch->addAction(m_sketchAction);
    sketch->addSeparator();
    sketch->addAction(m_selectAction);
    sketch->addAction(m_dimensionAction);
    sketch->addSeparator();
    sketch->addAction(m_lineAction);
    sketch->addAction(m_rectangleAction);
    sketch->addAction(m_circleAction);
    sketch->addAction(m_arcAction);
    sketch->addAction(m_trimAction);
    QAction* sketchFillet = makeAction("zaoblenie-rohu", "sketch-fillet", tr("Zaoblenie rohu"),
        tr("Zaobliť roh skice: vyber dve čiary, ktoré sa stretávajú (druhú so Shiftom)"));
    connect(sketchFillet, &QAction::triggered, this, &MainWindow::filletSketchCorner);
    sketch->addAction(sketchFillet);
    sketch->addSeparator();
    // Relations between the entities selected with the Select tool.
    const struct {
        const char* icon;
        QString text;
        QString tip;
        ConstraintType type;
    } relations[] = {
        {"relation-horizontal", tr("Vodorovne"), tr("Vybraná čiara bude vodorovná"),
         ConstraintType::Horizontal},
        {"relation-vertical", tr("Zvisle"), tr("Vybraná čiara bude zvislá"),
         ConstraintType::Vertical},
        {"relation-parallel", tr("Rovnobežne"),
         tr("Dve vybrané čiary budú rovnobežné (druhú vyber so Shiftom)"), ConstraintType::Parallel},
        {"relation-perpendicular", tr("Kolmo"),
         tr("Dve vybrané čiary budú na seba kolmé (druhú vyber so Shiftom)"),
         ConstraintType::Perpendicular},
        {"relation-equal", tr("Rovnaké"),
         tr("Dve čiary budú rovnako dlhé alebo dve kružnice rovnako veľké"), ConstraintType::Equal},
        {"relation-concentric", tr("Sústredne"), tr("Dve vybrané kružnice budú mať spoločný stred"),
         ConstraintType::Concentric},
        {"relation-tangent", tr("Dotyčnica"), tr("Vybraná čiara sa bude dotýkať vybranej kružnice"),
         ConstraintType::Tangent},
        {"relation-on-line", tr("Na čiaru"),
         tr("Bližší koniec prvej vybranej čiary bude ležať na druhej čiare alebo jej predĺžení"),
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
    QToolBar* assembly = addRibbonTab(tr("Zostava"));
    m_assemblyTab = m_ribbon->count() - 1;
    const auto assemblyAction = [&](const char* id, const char* icon, const QString& text,
                                    const QString& tip, auto handler) {
        QAction* action = makeAction(QStringLiteral("assembly-") + QLatin1String(id), icon, text, tip);
        connect(action, &QAction::triggered, this, handler);
        assembly->addAction(action);
    };
    assemblyAction("vlozit-komponent", "file-plus", tr("Vložiť komponent"),
                   tr("Vložiť diel, zostavu alebo STEP súbor do zostavy"),
                   [this] { insertComponents(); });
    assembly->addSeparator();
    assemblyAction("posunut", "arrow-bar-up", tr("Posunúť"), tr("Posunúť vybraný komponent o zadanú vzdialenosť"),
                   [this] { moveComponent(); });
    assemblyAction("otocit", "rotate-360", tr("Otočiť"), tr("Otočiť vybraný komponent okolo jeho osi"),
                   [this] { rotateComponent(); });
    assembly->addSeparator();
    assemblyAction("zhodne", "relation-equal", tr("Zhodné"),
                   tr("Väzba: dve rovné plochy na seba. Klikni na plochu jedného a potom druhého komponentu."),
                   [this] { startMate(ctrl3d::core::Mate::Type::Coincident); });
    assemblyAction("vzdialenost", "dimensions", tr("Vzdialenosť"),
                   tr("Väzba: dve rovné plochy rovnobežne v zadanej vzdialenosti"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Distance); });
    assemblyAction("sustredne", "relation-concentric", tr("Sústredné"),
                   tr("Väzba: dve valcové plochy (čap a diera) na spoločnú os"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Concentric); });
    assemblyAction("rovnobezne", "relation-parallel", tr("Rovnobežné"),
                   tr("Väzba: dve plochy alebo osi rovnobežne; komponent sa len natočí"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Parallel); });
    assemblyAction("kolme", "relation-perpendicular", tr("Kolmé"),
                   tr("Väzba: dve plochy alebo osi kolmo na seba; komponent sa len natočí"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Perpendicular); });
    assemblyAction("uhol", "angle", tr("Uhol"),
                   tr("Väzba: zadaný uhol medzi normálami dvoch plôch alebo medzi osami"),
                   [this] { startMate(ctrl3d::core::Mate::Type::Angle); });
    assembly->addSeparator();
    assemblyAction("skryt-zobrazit", "eye", tr("Skryť / zobraziť"), tr("Skryť alebo znova zobraziť vybrané komponenty"),
                   [this] { toggleComponentFlag(true); });
    assemblyAction("pevny-volny", "focus-centered", tr("Pevný / voľný"),
                   tr("Pevný komponent sa nedá posúvať"), [this] { toggleComponentFlag(false); });
    assembly->addSeparator();
    assemblyAction("otvorit-komponent", "folder-open", tr("Otvoriť komponent"),
                   tr("Otvoriť súbor vybraného komponentu v novej záložke"),
                   [this] { openComponent(); });
    assemblyAction("nacitat-znova", "refresh", tr("Načítať znova"), tr("Znova načítať všetky súbory komponentov"),
                   [this] {
                       if (m_assemblyBuilder) {
                           m_assemblyBuilder->clear();
                       }
                       refreshAll();
                   });

    QToolBar* sheetMetal = addRibbonTab(tr("Plechy"));
    sheetMetal->addAction(makeStub("zakladna-priruba", "file", tr("Základná príruba"), "M3"));     // placeholder
    sheetMetal->addAction(makeStub("rozvin", "file-export", tr("Rozvin"), "M3"));        // placeholder

    QToolBar* weldments = addRibbonTab(tr("Zvárance"));
    weldments->addAction(makeStub("konstrukcny-profil", "binary-tree", tr("Konštrukčný profil"), "M3"));  // placeholder

    QToolBar* evaluate = addRibbonTab(tr("Vyhodnotenie"));
    QAction* measureAction = makeAction("merat", "ruler-measure", tr("Merať"),
        tr("Dĺžka vybraných hrán, plocha vybranej plochy, vzdialenosť dvoch hrán alebo hrany a plochy; "
           "bez výberu objem, povrch a ťažisko telesa"));
    connect(measureAction, &QAction::triggered, this, &MainWindow::measureSelection);
    evaluate->addAction(measureAction);
    QAction* mass = makeAction("objem-a-hmotnost", "cube", tr("Objem a hmotnosť"), tr("Objem a hmotnosť telesa"));
    connect(mass, &QAction::triggered, this, [this] {
        if (isAssembly()) {
            QString text = tr("Objem zostavy: %1 mm³").arg(m_assemblyVolume, 0, 'f', 2);
            if (m_assemblyMass > 0.0) {
                text += tr(" · Hmotnosť dielov s materiálom: %1").arg(formatMass(m_assemblyMass));
            }
            statusBar()->showMessage(text);
            return;
        }
        if (m_shape.isNull()) {
            statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 4000);
            return;
        }
        const double volume = m_kernel->volume(m_shape);
        QString text = tr("Objem: %1 mm³").arg(volume, 0, 'f', 2);
        const ctrl3d::core::Material* material =
            ctrl3d::core::findMaterial(m_document.appearance().material);
        if (material != nullptr) {
            text += tr(" · Hmotnosť: %1 (%2)")
                        .arg(formatMass(ctrl3d::core::massGrams(m_document.appearance(), volume)),
                             QString::fromStdString(material->name));
        } else {
            text += tr(" · Hmotnosť: najprv nastav materiál");
        }
        statusBar()->showMessage(text);
    });
    evaluate->addAction(mass);
    QAction* materialEvaluate = makeAction("material-2", "material", tr("Materiál"), tr("Materiál a farba dielu"));
    connect(materialEvaluate, &QAction::triggered, this, &MainWindow::showMaterial);
    evaluate->addAction(materialEvaluate);

    QToolBar* render = addRibbonTab(tr("Render"));
    render->addAction(makeStub("finalny-render", "photo", tr("Finálny render"), "M4"));
    render->addAction(makeStub("kamera", "camera", tr("Kamera"), "M4"));
    render->addAction(makeStub("scena-a-svetlo", "sun", tr("Scéna a svetlo"), "M4"));

    return m_ribbon;
}

QWidget* MainWindow::buildLeftPanel() {
    auto* splitter = new QSplitter(Qt::Vertical, this);

    m_tree = new QTreeWidget(splitter);
    m_tree->setHeaderHidden(true);
    m_tree->setIconSize(QSize(18, 18));
    m_tree->setSelectionMode(QAbstractItemView::ExtendedSelection);
    splitter->addWidget(m_tree);

    // Properties of whatever is selected: a feature in the tree, or a line,
    // circle or dimension of the sketch being edited.
    auto* panel = new QWidget(splitter);
    auto* panelLayout = new QVBoxLayout(panel);
    panelLayout->setContentsMargins(8, 6, 8, 6);
    auto* title = new QLabel(tr("Parametre"), panel);
    QFont bold = title->font();
    bold.setBold(true);
    title->setFont(bold);
    panelLayout->addWidget(title);
    auto* form = new QWidget(panel);
    m_properties = new QFormLayout(form);
    m_properties->setContentsMargins(0, 4, 0, 0);
    panelLayout->addWidget(form);
    panelLayout->addStretch(1);
    splitter->addWidget(panel);

    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);
    return splitter;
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
    QAction* newAction = makeAction("novy-diel", "file-plus", tr("&Nový diel"));
    newAction->setShortcut(QKeySequence::New);
    connect(newAction, &QAction::triggered, this, &MainWindow::newPart);
    file->addAction(newAction);

    QAction* newAssemblyAction = makeAction("nova-zostava", "assembly", tr("Nová &zostava"));
    connect(newAssemblyAction, &QAction::triggered, this, &MainWindow::newAssembly);
    file->addAction(newAssemblyAction);

    QAction* open = makeAction("otvorit", "folder-open", tr("&Otvoriť…"));
    open->setShortcut(QKeySequence::Open);
    connect(open, &QAction::triggered, this, &MainWindow::openDocument);
    file->addAction(open);

    QAction* save = makeAction("ulozit", "device-floppy", tr("&Uložiť"));
    save->setShortcut(QKeySequence::Save);
    connect(save, &QAction::triggered, this, [this] { saveDocument(); });
    file->addAction(save);

    QAction* saveAs = makeAction("ulozit-ako", QString(), tr("Uložiť &ako…"));
    saveAs->setShortcut(QKeySequence::SaveAs);
    connect(saveAs, &QAction::triggered, this, [this] { saveDocumentAs(); });
    file->addAction(saveAs);
    file->addSeparator();

    QAction* importAction = makeAction("importovat-step", "file", tr("&Importovať STEP…"));
    connect(importAction, &QAction::triggered, this, &MainWindow::importStep);
    file->addAction(importAction);

    QAction* freecad = makeAction("importovat-freecad-fcstd", "assembly", tr("Importovať &FreeCAD (.FCStd)…"));
    connect(freecad, &QAction::triggered, this, &MainWindow::importFreeCad);
    file->addAction(freecad);

    QAction* step = makeAction("exportovat-step", "file-export", tr("Exportovať STEP…"));
    connect(step, &QAction::triggered, this, &MainWindow::exportStep);
    file->addAction(step);

    file->addSeparator();
    QAction* closeTab = makeAction("zavriet-dokument", QString(), tr("&Zavrieť dokument"));
    closeTab->setShortcut(QKeySequence::Close);
    connect(closeTab, &QAction::triggered, this, [this] { closeDocument(m_current); });
    file->addAction(closeTab);
    QAction* nextTab = makeAction("dalsi-dokument", QString(), tr("Ďalší dokument"));
    nextTab->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Tab));
    connect(nextTab, &QAction::triggered, this, [this] {
        if (m_open.size() > 1) {
            switchTo((m_current + 1) % static_cast<int>(m_open.size()));
        }
    });
    file->addAction(nextTab);
    QAction* quit = makeAction("koniec", QString(), tr("&Koniec"));
    quit->setShortcut(QKeySequence::Quit);
    connect(quit, &QAction::triggered, this, &QWidget::close);
    file->addAction(quit);

    QMenu* edit = menuBar()->addMenu(tr("&Upraviť"));
    m_undoAction = makeAction("spat", "arrow-back-up", tr("&Späť"));
    m_undoAction->setShortcut(QKeySequence::Undo);
    connect(m_undoAction, &QAction::triggered, this, &MainWindow::undo);
    edit->addAction(m_undoAction);

    m_redoAction = makeAction("znova", "arrow-forward-up", tr("&Znova"));
    m_redoAction->setShortcut(QKeySequence::Redo);
    connect(m_redoAction, &QAction::triggered, this, &MainWindow::redo);
    edit->addAction(m_redoAction);

    QAction* remove = makeAction("zmazat", "x", tr("Z&mazať"));
    remove->setShortcut(QKeySequence::Delete);
    connect(remove, &QAction::triggered, this, &MainWindow::deleteSelected);
    edit->addAction(remove);

    QAction* rebuild = makeAction("prepocitat", "refresh", tr("&Prepočítať"));
    rebuild->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_B));
    connect(rebuild, &QAction::triggered, this, [this] { refreshAll(); });
    edit->addAction(rebuild);

    QMenu* tools = menuBar()->addMenu(tr("&Nástroje"));
    QAction* settings = makeAction("nastavenia", "settings", tr("&Nastavenia…"));
    connect(settings, &QAction::triggered, this, &MainWindow::showSettings);
    tools->addAction(settings);
}

// ---------------------------------------------------------------------------
// Settings

void MainWindow::applySettings() {
    Theme::apply(*qApp, m_settings.scheme);
    m_viewport->setOptions(m_settings.smoothing, m_settings.gridSnap);
    m_viewport->setNavigation(m_settings);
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
            tr("Materiál sa nastavuje v diele. Otvor komponent a nastav ho tam."), 6000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Materiál a farba"));
    auto* form = new QFormLayout(&dialog);

    const ctrl3d::core::Appearance current = m_document.appearance();
    auto* material = new QComboBox(&dialog);
    material->addItem(tr("Bez materiálu"), QString());
    for (const ctrl3d::core::Material& item : ctrl3d::core::materialLibrary()) {
        material->addItem(QString::fromStdString(item.name), QString::fromStdString(item.id));
    }
    material->setCurrentIndex(
        std::max(0, material->findData(QString::fromStdString(current.material))));
    form->addRow(tr("Materiál:"), material);

    auto* density = new QLabel(&dialog);
    form->addRow(tr("Hustota:"), density);
    auto* massLabel = new QLabel(&dialog);
    form->addRow(tr("Hmotnosť:"), massLabel);

    // The chosen colour; 0 means the colour of the material.
    auto color = std::make_shared<std::uint32_t>(current.color);
    auto* swatch = new QPushButton(&dialog);
    swatch->setFixedHeight(28);
    auto* byMaterial = new QPushButton(tr("Podľa materiálu"), &dialog);
    auto* colorRow = new QHBoxLayout;
    colorRow->addWidget(swatch, 1);
    colorRow->addWidget(byMaterial);
    form->addRow(tr("Farba:"), colorRow);

    const double volume = m_shape.isNull() ? 0.0 : m_kernel->volume(m_shape);
    const auto chosen = [material, color] {
        ctrl3d::core::Appearance appearance;
        appearance.material = material->currentData().toString().toStdString();
        appearance.color = *color;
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
        swatch->setText(*color != 0 ? tr("vlastná") : QString());
        byMaterial->setEnabled(*color != 0);
    };
    connect(material, &QComboBox::currentIndexChanged, &dialog, refresh);
    connect(swatch, &QPushButton::clicked, &dialog, [=, &dialog] {
        const std::uint32_t shown = ctrl3d::core::displayColor(chosen());
        const QColor picked = QColorDialog::getColor(
            shown != 0 ? QColor::fromRgb(shown) : QColor(0xC8, 0xC8, 0xC8), &dialog, tr("Farba dielu"));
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
    if (remesh) {
        rebuildModel(false);
    }
    if (language) {
        statusBar()->showMessage(tr("Jazyk sa zmení po opätovnom spustení programu."), 8000);
    }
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
    updateProperties();
    updateActions();
    updateTitle();
}

void MainWindow::rebuildModel(bool fit) {
    if (isAssembly()) {
        if (!m_assemblyBuilder) {
            m_assemblyBuilder = std::make_unique<ctrl3d::geom::AssemblyBuilder>(
                *m_kernel, [](const std::string& path, Document& out, std::string& error) {
                    return ctrl3d::io::load(path, out, error);
                });
        }
        ctrl3d::geom::AssemblyResult built =
            m_assemblyBuilder->build(m_document, m_settings.meshQuality());
        m_shape = {};
        m_faceComponent = std::move(built.faceComponent);
        m_assemblyVolume = built.volume;
        m_assemblyMass = built.massGrams;
        m_viewport->setMesh(built.mesh, fit);
        if (!built.errors.empty()) {
            statusBar()->showMessage(
                tr("Zostava: %1").arg(QString::fromStdString(built.errors.front())), 8000);
        }
        return;
    }
    m_faceComponent.clear();
    const ctrl3d::geom::BuildResult built = ctrl3d::geom::buildModel(*m_kernel, m_document);
    m_shape = built.shape;
    ctrl3d::geom::Mesh mesh = m_shape.isNull() ? ctrl3d::geom::Mesh{}
                                               : m_kernel->tessellate(m_shape, m_settings.meshQuality());
    // The part's material or colour, on every face that has no colour of its
    // own (imported parts keep theirs).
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
    m_viewport->setMesh(mesh, fit);
    if (!built.errors.empty()) {
        statusBar()->showMessage(
            tr("Prepočet: %1").arg(QString::fromStdString(built.errors.front())), 8000);
    }
}

void MainWindow::updateSketchView() {
    if (isAssembly()) {
        // No sketches here; the faces of the selected components are tinted.
        m_shownSketches.clear();
        m_viewport->setSketches({}, -1, {});
        m_viewport->setReferencePlanes({});
        const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
        std::vector<int> faces;
        if (!chosen.empty()) {
            for (std::size_t face = 0; face < m_faceComponent.size(); ++face) {
                if (std::find(chosen.begin(), chosen.end(), m_faceComponent[face]) != chosen.end()) {
                    faces.push_back(static_cast<int>(face));
                }
            }
        }
        m_viewport->setMarkedFaces(std::move(faces));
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
    m_viewport->setMarkedFaces(facesOfSelection());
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
    m_sketchAction->setText(sketching ? tr("Ukončiť skicu") : tr("Skica"));
    const Viewport::SketchTool tool = m_viewport->sketchTool();
    m_selectAction->setChecked(sketching && tool == Viewport::SketchTool::None);
    m_lineAction->setChecked(sketching && tool == Viewport::SketchTool::Line);
    m_rectangleAction->setChecked(sketching && tool == Viewport::SketchTool::Rectangle);
    m_circleAction->setChecked(sketching && tool == Viewport::SketchTool::Circle);
    m_arcAction->setChecked(sketching && tool == Viewport::SketchTool::Arc);
    m_trimAction->setChecked(sketching && tool == Viewport::SketchTool::Trim);
    m_dimensionAction->setChecked(sketching && tool == Viewport::SketchTool::Dimension);
    m_undoAction->setEnabled(m_history.canUndo());
    m_redoAction->setEnabled(m_history.canRedo());

    // Part tools for parts, assembly tools for assemblies.
    const bool assembly = isAssembly();
    if (m_assemblyTab >= 0) {
        m_ribbon->setTabEnabled(m_featuresTab, !assembly);
        m_ribbon->setTabEnabled(m_sketchTab, !assembly);
        m_ribbon->setTabEnabled(m_assemblyTab, assembly);
        const int current = m_ribbon->currentIndex();
        if (assembly && (current == m_featuresTab || current == m_sketchTab)) {
            m_ribbon->setCurrentIndex(m_assemblyTab);
        } else if (!assembly && current == m_assemblyTab) {
            m_ribbon->setCurrentIndex(m_featuresTab);
        }
    }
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
    } automatic[] = {{"Sketch", tr("Skica")},     {"Extrude", tr("Vysunutie")},
                     {"Cut", tr("Odobratie")},    {"Revolve", tr("Rotácia")},
                     {"Fillet", tr("Zaoblenie")}, {"Chamfer", tr("Skosenie")},
                     {"Plane", tr("Rovina")},     {"Import", tr("Import")},
                     {"LinearPattern", tr("Lineárne pole")},
                     {"CircularPattern", tr("Kruhové pole")},
                     {"Mirror", tr("Zrkadlenie")},
                     {"Shell", tr("Škrupina")}};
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

    const auto fill = [&](QTreeWidgetItem* item, const Feature& feature) {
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
            case FeatureType::Revolve: item->setIcon(0, Icons::get("rotate-360")); break;
            case FeatureType::LinearPattern:   item->setIcon(0, Icons::get("layout-grid")); break;
            case FeatureType::CircularPattern: item->setIcon(0, Icons::get("circular-pattern")); break;
            case FeatureType::Mirror:  item->setIcon(0, Icons::get("flip-vertical")); break;
            case FeatureType::Shell:   item->setIcon(0, Icons::get("box")); break;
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
    m_viewport->refreshIcons();
    if (m_tree != nullptr && m_tree->topLevelItemCount() > 0) {
        refreshTree();
    }
}

void MainWindow::updateTitle() {
    const QString name = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                              : QFileInfo(m_filePath).fileName();
    const QString mark = m_document.modified() ? QStringLiteral(" *") : QString();
    setWindowTitle(QStringLiteral("%1%2 - ctrl3D").arg(name, mark));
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
            m_properties->addRow(tr("Dĺžka:"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, entity](double value) {
                later([this, entity, value] { setEntitySize(entity, value); });
            });
        } else if (entity.kind == Kind::Circle &&
                   entity.index < static_cast<int>(sketch.circles.size())) {
            const auto& circle = sketch.circles[static_cast<std::size_t>(entity.index)];
            QDoubleSpinBox* spin = makeSpin(circle.radius * 2.0, parent);
            m_properties->addRow(tr("Priemer:"), spin);
            m_properties->addRow(tr("Stred X:"),
                                 new QLabel(QString::number(circle.center.x, 'f', 3) + " mm", parent));
            m_properties->addRow(tr("Stred Y:"),
                                 new QLabel(QString::number(circle.center.y, 'f', 3) + " mm", parent));
            connect(spin, &QDoubleSpinBox::valueChanged, this, [this, later, entity](double value) {
                later([this, entity, value] { setEntitySize(entity, value); });
            });
        } else if (entity.kind == Kind::Arc &&
                   entity.index < static_cast<int>(sketch.arcs.size())) {
            const auto& arc = sketch.arcs[static_cast<std::size_t>(entity.index)];
            QDoubleSpinBox* spin = makeSpin(ctrl3d::core::radiusOf(arc), parent);
            m_properties->addRow(tr("Polomer:"), spin);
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
                    case ConstraintType::Horizontal:    name = tr("Vodorovne"); break;
                    case ConstraintType::Vertical:      name = tr("Zvisle"); break;
                    case ConstraintType::Parallel:      name = tr("Rovnobežne"); break;
                    case ConstraintType::Perpendicular: name = tr("Kolmo"); break;
                    case ConstraintType::Equal:
                    case ConstraintType::EqualRadius:   name = tr("Rovnaké"); break;
                    case ConstraintType::Concentric:    name = tr("Sústredne"); break;
                    case ConstraintType::Tangent:
                    case ConstraintType::TangentArc:    name = tr("Dotyčnica"); break;
                    case ConstraintType::PointOnLine:   name = tr("Koniec na čiare"); break;
                    default:                            name = tr("Väzba"); break;
                }
                auto* remove = new QPushButton(tr("Odstrániť"), parent);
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
                note(tr("Vybrané sú dve entity: väzbu medzi nimi pridaj tlačidlom na karte Skica."));
            }
        } else if (entity.kind == Kind::Dimension &&
                   entity.index < static_cast<int>(sketch.constraints.size())) {
            QDoubleSpinBox* spin =
                makeSpin(sketch.constraints[static_cast<std::size_t>(entity.index)].value, parent);
            m_properties->addRow(tr("Kóta:"), spin);
            const int index = entity.index;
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
            note(tr("Skica: %1 čiar, %2 kružníc a oblúkov, %3 kót.\n\nNástrojom Výber klikni na čiaru alebo "
                    "kružnicu a zmeň jej rozmer tu, alebo použi Inteligentnú kótu. Body, čiary a "
                    "kružnice sa dajú ťahať myšou. Druhú entitu pre väzbu vyber so Shiftom.")
                     .arg(sketch.lines.size())
                     .arg(sketch.circles.size() + sketch.arcs.size())
                     .arg(dimensions));
        }
        return;
    }

    // 2. A feature selected in the tree.
    const std::vector<FeatureId> selected = selectedFeatures();
    if (selected.size() > 1) {
        note(tr("Vybrané prvky: %1").arg(selected.size()));
        return;
    }
    const Feature* feature = selected.empty() ? nullptr : m_document.find(selected.front());
    if (feature == nullptr) {
        note(tr("Vyber prvok v strome alebo skicu v modeli."));
        return;
    }
    const FeatureId id = feature->id;
    const auto numberRow = [&](const QString& label, const char* key, double fallback) {
        QDoubleSpinBox* spin = makeSpin(paramOr(*feature, key, fallback), parent);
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
            numberRow(tr("Výška:"), ctrl3d::geom::kParamDepth, 10.0);
            flagRow(tr("Otočiť smer"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::Cut:
            numberRow(tr("Hĺbka:"), ctrl3d::geom::kParamDepth, 10.0);
            flagRow(tr("Cez všetko"), ctrl3d::geom::kParamThrough);
            flagRow(tr("Otočiť smer"), ctrl3d::geom::kParamFlip);
            break;
        case FeatureType::Revolve:
            numberRow(tr("Uhol (°):"), ctrl3d::geom::kParamAngle, 360.0);
            flagRow(tr("Odobrať materiál"), ctrl3d::geom::kParamRevolveCut);
            flagRow(tr("Otočiť smer"), ctrl3d::geom::kParamFlip);
            flagRow(tr("Symetricky"), ctrl3d::geom::kParamSymmetric);
            break;
        case FeatureType::LinearPattern:
            numberRow(tr("Počet:"), ctrl3d::geom::kParamCount, 2.0);
            numberRow(tr("Rozstup:"), ctrl3d::geom::kParamSpacing, 10.0);
            if (feature->params.count(ctrl3d::geom::kParamCount2) != 0) {
                numberRow(tr("Počet v 2. smere:"), ctrl3d::geom::kParamCount2, 1.0);
                numberRow(tr("Rozstup v 2. smere:"), ctrl3d::geom::kParamSpacing2, 10.0);
            }
            note(tr("Opakované prvky: %1").arg(feature->sources.size()));
            break;
        case FeatureType::CircularPattern:
            numberRow(tr("Počet:"), ctrl3d::geom::kParamCount, 2.0);
            numberRow(tr("Uhol (°):"), ctrl3d::geom::kParamAngle, 360.0);
            note(tr("Opakované prvky: %1").arg(feature->sources.size()));
            break;
        case FeatureType::Shell:
            numberRow(tr("Hrúbka steny:"), ctrl3d::geom::kParamThickness, 2.0);
            flagRow(tr("Steny von z telesa"), ctrl3d::geom::kParamOutward);
            note(tr("Otvorené plochy: %1").arg(feature->faces.size()));
            break;
        case FeatureType::Mirror:
            note(feature->sources.empty() ? tr("Zrkadlí celé teleso")
                                          : tr("Zrkadlené prvky: %1").arg(feature->sources.size()));
            break;
        case FeatureType::Fillet:
            numberRow(tr("Polomer:"), ctrl3d::geom::kParamRadius, 2.0);
            note(tr("Hrany: %1").arg(feature->edges.size()));
            break;
        case FeatureType::Chamfer:
            numberRow(tr("Veľkosť:"), ctrl3d::geom::kParamDistance, 2.0);
            note(tr("Hrany: %1").arg(feature->edges.size()));
            break;
        case FeatureType::Sketch: {
            if (feature->sketch) {
                note(tr("%1 čiar, %2 kružníc")
                         .arg(feature->sketch->lines.size())
                         .arg(feature->sketch->circles.size()));
            }
            auto* edit = new QPushButton(tr("Upraviť skicu"), parent);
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
        this, tr("Neuložené zmeny"), tr("Dokument má neuložené zmeny. Uložiť ich?"),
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
        QMessageBox::warning(this, tr("Otvoriť"),
                             tr("Súbor %1 sa nepodarilo otvoriť:\n%2")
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
        this, tr("Otvoriť"), {},
        tr("ctrl3D diely a zostavy (*.ctrl3d *.ctrl3dasm);;ctrl3D diel (*.ctrl3d);;ctrl3D zostava (*.ctrl3dasm)"));
    for (const QString& path : paths) {
        if (openFile(path)) {
            statusBar()->showMessage(tr("Otvorené: %1").arg(path), 5000);
        }
    }
}

bool MainWindow::saveDocument() {
    if (m_filePath.isEmpty()) {
        return saveDocumentAs();
    }
    std::string error;
    if (!ctrl3d::io::save(m_document, m_filePath.toStdString(), error)) {
        QMessageBox::warning(this, tr("Uložiť"),
                             tr("Súbor sa nepodarilo uložiť:\n%1").arg(QString::fromStdString(error)));
        return false;
    }
    m_document.markSaved();
    updateTitle();
    statusBar()->showMessage(tr("Uložené: %1").arg(m_filePath), 5000);
    return true;
}

bool MainWindow::saveDocumentAs() {
    const QString extension = isAssembly() ? QStringLiteral(".ctrl3dasm") : QStringLiteral(".ctrl3d");
    QString path = QFileDialog::getSaveFileName(
        this, tr("Uložiť ako"), m_filePath,
        isAssembly() ? tr("ctrl3D zostava (*.ctrl3dasm)") : tr("ctrl3D diel (*.ctrl3d)"));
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
        tr("Nová zostava. Vložiť komponent pridá diely, zostavy alebo STEP súbory."), 6000);
}

// A FreeCAD document becomes an assembly saved next to it: its solids as
// B-rep files in a ".parts" folder, placed where FreeCAD had them.
void MainWindow::importFreeCad() {
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Import z FreeCADu vyžaduje zostavenie s Open CASCADE."), 5000);
        return;
    }
    const QString source = QFileDialog::getOpenFileName(this, tr("Importovať FreeCAD"), {},
                                                        tr("FreeCAD (*.FCStd *.fcstd)"));
    if (source.isEmpty()) {
        return;
    }
    const QFileInfo info(source);
    QString target = QFileDialog::getSaveFileName(
        this, tr("Uložiť zostavu ako"),
        info.dir().filePath(info.completeBaseName() + QStringLiteral(".ctrl3dasm")),
        tr("ctrl3D zostava (*.ctrl3dasm)"));
    if (target.isEmpty()) {
        return;
    }
    if (!target.endsWith(QStringLiteral(".ctrl3dasm"), Qt::CaseInsensitive)) {
        target += QStringLiteral(".ctrl3dasm");
    }
    statusBar()->showMessage(tr("Importujem %1…").arg(source));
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
        QMessageBox::warning(this, tr("Import z FreeCADu"),
                             tr("Súbor sa nepodarilo importovať:\n%1").arg(QString::fromStdString(error)));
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
        tr("Diely s históriou: %1 (upraviteľné prvky: %2, prvky ponechané ako teleso: %3).")
            .arg(stats.partsWithHistory)
            .arg(stats.featuresConverted)
            .arg(stats.featuresAsSolid);
    if (warnings.empty()) {
        statusBar()->showMessage(tr("Importované komponenty: %1. %2").arg(count).arg(history), 12000);
    } else {
        QString text = tr("Importované komponenty: %1. %2\nNiečo sa preskočilo:").arg(count).arg(history);
        for (std::size_t i = 0; i < warnings.size() && i < 12; ++i) {
            text += QStringLiteral("\n• ") + QString::fromStdString(warnings[i]);
        }
        if (warnings.size() > 12) {
            text += tr("\n… a ďalších %1").arg(warnings.size() - 12);
        }
        QMessageBox::information(this, tr("Import z FreeCADu"), text);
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
            text += tr(" (pevný)");
        }
        if (component.hidden) {
            text += tr(" (skrytý)");
            item->setForeground(0, Theme::disabled());
        }
        item->setText(0, text);
        item->setToolTip(0, QString::fromStdString(component.path));
        switch (ctrl3d::core::componentKind(component.path)) {
            case ctrl3d::core::ComponentKind::Assembly: item->setIcon(0, Icons::get("assembly")); break;
            case ctrl3d::core::ComponentKind::Part:     item->setIcon(0, Icons::get("cube")); break;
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
        group->setText(0, tr("Väzby"));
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
                case ctrl3d::core::Mate::Type::Coincident: kind = tr("Zhodné"); break;
                case ctrl3d::core::Mate::Type::Distance:
                    kind = tr("Vzdialenosť %1").arg(mate.distance, 0, 'f', 2);
                    break;
                case ctrl3d::core::Mate::Type::Concentric: kind = tr("Sústredné"); break;
                case ctrl3d::core::Mate::Type::Parallel: kind = tr("Rovnobežné"); break;
                case ctrl3d::core::Mate::Type::Perpendicular: kind = tr("Kolmé"); break;
                case ctrl3d::core::Mate::Type::Angle:
                    kind = tr("Uhol %1°").arg(mate.angle, 0, 'f', 1);
                    break;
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
    root->setExpanded(true);
    m_refreshing = false;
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
            tr("Väzby to nedovolia: komponenty sa nedajú uložiť tak, aby všetky väzby platili."), 8000);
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
    std::optional<ctrl3d::core::MateAnchor> anchor = ctrl3d::geom::faceAnchor(m_viewport->mesh(), face);
    const ctrl3d::core::Component* component =
        m_document.findComponent(m_faceComponent[static_cast<std::size_t>(face)]);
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

void MainWindow::startMate(ctrl3d::core::Mate::Type type) {
    if (!isAssembly()) {
        return;
    }
    if (m_pendingMate.active && m_pendingMate.type == type) {
        m_pendingMate = {};
        statusBar()->showMessage(tr("Väzba zrušená."), 3000);
        return;
    }
    m_pendingMate = {};
    m_pendingMate.active = true;
    m_pendingMate.type = type;
    // A face that is already selected is the first one.
    if (m_viewport->hasSelectedFace()) {
        pickForMate();
        if (!m_pendingMate.active || m_pendingMate.first) {
            return;
        }
    }
    const bool turning = type == ctrl3d::core::Mate::Type::Parallel ||
                         type == ctrl3d::core::Mate::Type::Perpendicular ||
                         type == ctrl3d::core::Mate::Type::Angle;
    statusBar()->showMessage(type == ctrl3d::core::Mate::Type::Concentric
                                 ? tr("Sústredné: klikni na valcovú plochu prvého komponentu.")
                                 : turning ? tr("Klikni na rovnú alebo valcovú plochu prvého komponentu.")
                                           : tr("Klikni na rovnú plochu prvého komponentu."));
}

void MainWindow::pickForMate() {
    using ctrl3d::core::Mate;
    using ctrl3d::core::MateAnchor;
    const std::optional<MateAnchor> anchor = anchorOfSelectedFace();
    const bool round = m_pendingMate.type == Mate::Type::Concentric;
    // Mates that only turn take the normal of a flat face or the axis of a round one.
    const bool turning = m_pendingMate.type == Mate::Type::Parallel ||
                         m_pendingMate.type == Mate::Type::Perpendicular ||
                         m_pendingMate.type == Mate::Type::Angle;
    if (!anchor && turning) {
        statusBar()->showMessage(tr("Táto väzba potrebuje rovnú alebo valcovú plochu."), 6000);
        return;
    }
    if (!turning && (!anchor || (anchor->kind == MateAnchor::Kind::Axis) != round)) {
        statusBar()->showMessage(round ? tr("Sústredné potrebuje valcovú plochu (dieru alebo čap).")
                                       : tr("Táto väzba potrebuje rovnú plochu."),
                                 6000);
        return;
    }
    if (!m_pendingMate.first) {
        m_pendingMate.first = anchor;
        statusBar()->showMessage(tr("Teraz klikni na plochu druhého komponentu."));
        return;
    }
    if (anchor->component == m_pendingMate.first->component) {
        statusBar()->showMessage(tr("Druhá plocha musí byť na inom komponente."), 6000);
        return;
    }
    Mate mate;
    mate.type = m_pendingMate.type;
    mate.a = *m_pendingMate.first;
    mate.b = *anchor;
    if (mate.type == Mate::Type::Distance) {
        bool accepted = false;
        mate.distance = QInputDialog::getDouble(this, tr("Vzdialenosť"), tr("Vzdialenosť plôch (mm):"),
                                                10.0, 0.0, 1000000.0, 3, &accepted);
        if (!accepted) {
            m_pendingMate = {};
            return;
        }
    }
    if (mate.type == Mate::Type::Angle) {
        bool accepted = false;
        mate.angle = QInputDialog::getDouble(this, tr("Uhol"), tr("Uhol medzi smermi (°):"), 45.0, 0.0,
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
        statusBar()->showMessage(tr("Väzba pridaná. Otočiť alebo zmeniť ju možno v paneli Parametre."), 6000);
    }
}

// Dragging a component with the mouse: it follows the cursor across the
// screen as far as its mates allow, and what is mated to it follows.
void MainWindow::dragComponent(const QVector3D& offset) {
    if (!isAssembly() || m_pendingMate.active) {
        return;
    }
    if (m_dragged == 0) {
        const int face = m_viewport->selectedFace();
        if (face < 0 || face >= static_cast<int>(m_faceComponent.size())) {
            return;
        }
        const ctrl3d::core::Component* component =
            m_document.findComponent(m_faceComponent[static_cast<std::size_t>(face)]);
        if (component == nullptr || component->fixed) {
            return;
        }
        m_dragged = component->id;
        m_dragStart = m_document.components();
        m_dragNow = m_dragStart;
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
    m_dragNow = std::move(moved);
    // Show it without touching the document yet.
    Document preview = m_document;
    preview.setAssembly(m_dragNow, m_document.mates());
    if (m_assemblyBuilder) {
        m_viewport->updateMesh(m_assemblyBuilder->build(preview, m_settings.meshQuality()).mesh);
    }
}

void MainWindow::finishComponentDrag() {
    if (m_dragged == 0) {
        return;
    }
    m_dragged = 0;
    std::vector<ctrl3d::core::Component> result = std::move(m_dragNow);
    m_dragStart.clear();
    m_dragNow.clear();
    if (result == m_document.components()) {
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
        this, tr("Vložiť komponent"), {},
        tr("Diely, zostavy a geometria (*.ctrl3d *.ctrl3dasm *.step *.stp *.brep *.brp);;"
           "ctrl3D diel (*.ctrl3d);;ctrl3D zostava (*.ctrl3dasm);;STEP (*.step *.stp);;B-rep (*.brep *.brp)"));
    insertComponentFiles(paths);
}

void MainWindow::insertComponentFiles(const QStringList& paths) {
    ctrl3d::core::ComponentId last = 0;
    for (const QString& path : paths) {
        if (!m_filePath.isEmpty() &&
            QFileInfo(path).canonicalFilePath() == QFileInfo(m_filePath).canonicalFilePath()) {
            statusBar()->showMessage(tr("Zostava nemôže obsahovať samu seba."), 6000);
            continue;
        }
        ctrl3d::core::Component component;
        component.path = QFileInfo(path).absoluteFilePath().toStdString();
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
        tr("Vložené do počiatku zostavy. Polohu zmeníš v paneli Parametre alebo cez Posunúť a Otočiť."),
        8000);
}

void MainWindow::moveComponent() {
    const std::vector<ctrl3d::core::ComponentId> chosen = selectedComponents();
    const ctrl3d::core::Component* component =
        chosen.size() == 1 ? m_document.findComponent(chosen.front()) : nullptr;
    if (component == nullptr) {
        statusBar()->showMessage(tr("Vyber jeden komponent."), 4000);
        return;
    }
    if (component->fixed) {
        statusBar()->showMessage(tr("Komponent je pevný. Najprv ho uvoľni (Pevný / voľný)."), 6000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Posunúť komponent"));
    auto* form = new QFormLayout(&dialog);
    QDoubleSpinBox* offsets[3];
    const QString labels[3] = {tr("O X (mm):"), tr("O Y (mm):"), tr("O Z (mm):")};
    for (int axis = 0; axis < 3; ++axis) {
        offsets[axis] = new QDoubleSpinBox(&dialog);
        offsets[axis]->setRange(-1e6, 1e6);
        offsets[axis]->setDecimals(3);
        form->addRow(labels[axis], offsets[axis]);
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
        statusBar()->showMessage(tr("Vyber jeden komponent."), 4000);
        return;
    }
    if (component->fixed) {
        statusBar()->showMessage(tr("Komponent je pevný. Najprv ho uvoľni (Pevný / voľný)."), 6000);
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Otočiť komponent"));
    auto* form = new QFormLayout(&dialog);
    auto* axis = new QComboBox(&dialog);
    axis->addItems({tr("X zostavy"), tr("Y zostavy"), tr("Z zostavy")});
    axis->setCurrentIndex(2);
    form->addRow(tr("Okolo osi:"), axis);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(-360.0, 360.0);
    angle->setDecimals(2);
    angle->setValue(90.0);
    angle->setSuffix(QStringLiteral("°"));
    form->addRow(tr("Uhol:"), angle);
    auto* note = new QLabel(tr("Otáča sa na mieste, okolo počiatku komponentu."), &dialog);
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
        statusBar()->showMessage(tr("Vyber komponent v strome."), 4000);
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
        statusBar()->showMessage(tr("Vyber jeden komponent."), 4000);
        return;
    }
    const ctrl3d::core::ComponentKind kind = ctrl3d::core::componentKind(component->path);
    if (kind != ctrl3d::core::ComponentKind::Part && kind != ctrl3d::core::ComponentKind::Assembly) {
        statusBar()->showMessage(tr("Tento komponent je hotová geometria, nedá sa upravovať."), 6000);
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
        m_properties->addRow(label);
    };
    const auto later = [this](std::function<void()> change) {
        QMetaObject::invokeMethod(this, std::move(change), Qt::QueuedConnection);
    };
    // A selected mate: its kind, distance, facing and whether it is in force.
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
        if (mate->type == ctrl3d::core::Mate::Type::Distance) {
            QDoubleSpinBox* spin = makeSpin(std::max(mate->distance, 0.001), parent);
            spin->setRange(0.0, 1e6);
            spin->setValue(mate->distance);
            m_properties->addRow(tr("Vzdialenosť:"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Mate& each) { each.distance = value; });
            });
        }
        if (mate->type == ctrl3d::core::Mate::Type::Angle) {
            QDoubleSpinBox* spin = makeSpin(std::max(mate->angle, 0.001), parent);
            spin->setRange(0.0, 180.0);
            spin->setValue(mate->angle);
            m_properties->addRow(tr("Uhol (°):"), spin);
            connect(spin, &QDoubleSpinBox::valueChanged, this, [change](double value) {
                change([value](ctrl3d::core::Mate& each) { each.angle = value; });
            });
        }
        if (mate->type == ctrl3d::core::Mate::Type::Coincident ||
            mate->type == ctrl3d::core::Mate::Type::Distance) {
            auto* aligned = new QCheckBox(tr("Otočiť (plochy rovnakým smerom)"), parent);
            aligned->setChecked(mate->aligned);
            m_properties->addRow(aligned);
            connect(aligned, &QCheckBox::toggled, this, [change](bool on) {
                change([on](ctrl3d::core::Mate& each) { each.aligned = on; });
            });
        }
        auto* suppressed = new QCheckBox(tr("Potlačiť väzbu"), parent);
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
                 ? tr("Vybraných komponentov: %1.").arg(chosen.size())
                 : tr("Zostava: %1 komponentov. Klikni na komponent v strome alebo na modeli.")
                       .arg(m_document.components().size()));
        return;
    }
    const ctrl3d::core::ComponentId id = component->id;
    note(QString::fromStdString(component->name));
    note(QString::fromStdString(component->path));

    const QString labels[3] = {tr("X:"), tr("Y:"), tr("Z:")};
    const std::size_t cells[3] = {3, 7, 11};
    for (int axis = 0; axis < 3; ++axis) {
        QDoubleSpinBox* spin = makeSpin(component->placement.m[cells[axis]], parent);
        spin->setRange(-1e6, 1e6);
        spin->setValue(component->placement.m[cells[axis]]);
        spin->setEnabled(!component->fixed);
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
        note(tr("Komponent je pevný, jeho poloha sa nemení."));
    }
}

void MainWindow::newPart() {
    ++m_partCounter;
    addDocument(Document(DocumentType::Part, "Part" + std::to_string(m_partCounter)), QString());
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
    if (isAssembly()) {
        insertComponentFiles({path});  // in an assembly a STEP file is a component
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
    if (!m_kernel->isExact()) {
        statusBar()->showMessage(tr("Export STEP vyžaduje zostavenie s Open CASCADE."), 5000);
        return;
    }
    if (isAssembly()) {
        // Every visible component as a solid in its place, in one file.
        std::vector<std::string> errors;
        const ctrl3d::geom::Shape solids =
            m_assemblyBuilder ? m_assemblyBuilder->solids(m_document, errors) : ctrl3d::geom::Shape();
        if (solids.isNull()) {
            statusBar()->showMessage(tr("Nie je čo exportovať, zostava nemá viditeľné telesá."), 5000);
            return;
        }
        const QString file = QFileDialog::getSaveFileName(this, tr("Exportovať zostavu do STEP"), {},
                                                          tr("STEP (*.step *.stp)"));
        if (file.isEmpty()) {
            return;
        }
        const bool written = m_kernel->exportStep(solids, file.toStdString());
        statusBar()->showMessage(
            !written          ? tr("Export zlyhal: %1").arg(file)
            : errors.empty()  ? tr("Uložené: %1").arg(file)
                              : tr("Uložené: %1 (niektoré komponenty chýbajú: %2)")
                                    .arg(file, QString::fromStdString(errors.front())),
            8000);
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Nie je čo exportovať, model nemá teleso."), 5000);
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
            statusBar()->showMessage(tr("Nástrojom Výber klikni na to, čo chceš zmazať."), 4000);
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
        if (chosen.empty() && chosenMates.empty()) {
            statusBar()->showMessage(tr("Vyber komponent alebo väzbu v strome."), 4000);
            return;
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
        statusBar()->showMessage(tr("Vyber prvok v strome."), 4000);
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

    // Where to sketch: a selected face of the body, else a plane or sketch
    // selected in the tree, else the front plane.
    Sketch plane;
    if (const auto face = m_viewport->selectedFacePlane()) {
        plane = *face;
    } else if (m_viewport->hasSelectedFace()) {
        statusBar()->showMessage(
            tr("Skica ide len na rovinnú plochu."), 6000);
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
    m_activeSketch = existing;
    m_viewport->beginSketch(*feature->sketch);
    m_viewport->setSketchTool(feature->sketch->empty() ? Viewport::SketchTool::Line
                                                       : Viewport::SketchTool::None);
    refreshAll();
    m_viewport->zoomToFit();
    m_ribbon->setCurrentIndex(1);  // the Sketch tab
    statusBar()->showMessage(
        tr("Skica: kresli čiarou, obdĺžnikom alebo kružnicou. Rozmery zadaj Inteligentnou kótou."));
}

void MainWindow::finishSketch() {
    if (m_activeSketch == 0) {
        return;
    }
    const FeatureId finished = m_activeSketch;
    const Feature* feature = m_document.find(finished);
    const bool closed = feature != nullptr && feature->sketch &&
                        !ctrl3d::core::findProfiles(*feature->sketch).empty();
    m_activeSketch = 0;
    m_viewport->endSketch();
    m_viewport->setStandardView(Viewport::StandardView::Isometric);
    m_ribbon->setCurrentIndex(0);  // back to Features
    refreshAll();
    selectFeature(finished, false);  // ready for Extrude or Cut
    m_viewport->zoomToFit();
    statusBar()->showMessage(closed ? tr("Skica je vybraná. Pokračuj cez Vysunutie alebo Odobratie.")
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
            tr("Zmena odporuje iným kótam alebo väzbám, nepoužila sa."), 6000);
        updateProperties();
        return false;
    }
    return execute(std::make_unique<ctrl3d::core::SetSketchCommand>(m_activeSketch, std::move(sketch)));
}

void MainWindow::addRelation(ConstraintType type) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch) {
        statusBar()->showMessage(tr("Väzby sa pridávajú počas úpravy skice."), 4000);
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
                hint = tr("Nástrojom Výber najprv klikni na čiaru.");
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
                hint = tr("Vyber dve čiary: na prvú klikni, na druhú klikni so Shiftom.");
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
                hint = tr("Vyber dve čiary alebo dve kružnice (druhú so Shiftom).");
            }
            break;
        case ConstraintType::Concentric:
            if (circles != 2) {
                hint = tr("Vyber dve kružnice: na prvú klikni, na druhú klikni so Shiftom.");
                break;
            }
            add(type, first.index, second.index);
            break;
        case ConstraintType::PointOnLine: {
            if (lines != 2) {
                hint = tr("Vyber dve čiary: prvú, ktorej koniec sa má pritiahnuť, a so Shiftom "
                          "druhú, na ktorej má ležať.");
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
                hint = tr("Vyber čiaru a kružnicu alebo oblúk (druhú entitu so Shiftom).");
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
        statusBar()->showMessage(tr("Táto väzba už v skici je."), 4000);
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
            tr("Zaoblenie rohu: nástrojom Výber klikni na jednu čiaru a so Shiftom na druhú."), 6000);
        return;
    }
    bool accepted = false;
    const double radius = QInputDialog::getDouble(this, tr("Zaoblenie rohu"), tr("Polomer (mm):"),
                                                  5.0, 0.001, 1000000.0, 3, &accepted);
    if (!accepted) {
        return;
    }
    Sketch sketch = *feature->sketch;
    if (!ctrl3d::core::filletCorner(sketch, first.index, second.index, radius)) {
        statusBar()->showMessage(
            tr("Roh sa nedá zaobliť: čiary sa musia stretávať v jednom bode a polomer sa musí zmestiť."),
            6000);
        return;
    }
    m_viewport->clearEntity();
    commitSketch(std::move(sketch));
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
    bool accepted = false;
    const QString label = dimension.type == ConstraintType::Diameter ? tr("Priemer (mm):")
                          : dimension.type == ConstraintType::Radius ? tr("Polomer (mm):")
                          : dimension.type == ConstraintType::Length ? tr("Dĺžka (mm):")
                                                                     : tr("Vzdialenosť (mm):");
    const double value = QInputDialog::getDouble(this, tr("Kóta"), label, dimension.value, 0.001,
                                                 1000000.0, 3, &accepted);
    if (!accepted) {
        return;
    }
    dimension.value = value;
    Sketch sketch = *feature->sketch;
    sketch.constraints.push_back(dimension);
    commitSketch(std::move(sketch));
}

void MainWindow::editDimension(int constraintIndex) {
    const Feature* feature = m_document.find(m_activeSketch);
    if (feature == nullptr || !feature->sketch || constraintIndex < 0 ||
        constraintIndex >= static_cast<int>(feature->sketch->constraints.size())) {
        return;
    }
    Sketch sketch = *feature->sketch;
    SketchConstraint& dimension = sketch.constraints[static_cast<std::size_t>(constraintIndex)];
    bool accepted = false;
    const double value = QInputDialog::getDouble(this, tr("Kóta"), tr("Hodnota (mm):"),
                                                 dimension.value, 0.001, 1000000.0, 3, &accepted);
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
    dialog.setWindowTitle(cut ? tr("Odobratie") : tr("Vysunutie"));
    auto* form = new QFormLayout(&dialog);

    QDoubleSpinBox* spin = makeSpin(depth, &dialog);
    form->addRow(cut ? tr("Hĺbka:") : tr("Výška:"), spin);
    auto* throughBox = new QCheckBox(tr("Cez všetko"), &dialog);
    throughBox->setChecked(through);
    if (cut) {
        form->addRow(throughBox);
        connect(throughBox, &QCheckBox::toggled, spin, &QWidget::setDisabled);
        spin->setDisabled(through);
    } else {
        throughBox->hide();
    }
    auto* flipBox = new QCheckBox(tr("Otočiť smer"), &dialog);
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
        statusBar()->showMessage(tr("Najprv nakresli skicu alebo ju vyber v strome."), 5000);
        return false;
    }
    for (const FeatureId id : sketchIds) {
        const Feature* sketch = m_document.find(id);
        if (sketch == nullptr || !sketch->sketch ||
            ctrl3d::core::findProfiles(*sketch->sketch).empty()) {
            statusBar()->showMessage(
                tr("Skica nemá uzavretý profil. Čiary musia na seba nadväzovať až do začiatku."),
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
        statusBar()->showMessage(tr("Odobratie potrebuje teleso. Najprv niečo vysuň."), 5000);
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
    const auto number = [](double value, int decimals = 3) {
        return QLocale().toString(value, 'f', decimals);
    };
    QStringList lines;
    const ctrl3d::geom::Measurement measured = ctrl3d::geom::measure(
        m_viewport->mesh(), m_viewport->selectedFace(), m_viewport->selectedEdges());
    if (measured.edges == 1) {
        lines << tr("Dĺžka hrany: %1 mm").arg(number(measured.edgeLength));
    } else if (measured.edges > 1) {
        lines << tr("Súčet dĺžok %1 hrán: %2 mm").arg(measured.edges).arg(number(measured.edgeLength));
    }
    if (measured.hasFace) {
        lines << tr("Plocha: %1 mm²").arg(number(measured.faceArea, 2));
    }
    if (measured.distance) {
        lines << (measured.hasFace ? tr("Najmenšia vzdialenosť hrany od plochy: %1 mm")
                                   : tr("Najmenšia vzdialenosť hrán: %1 mm"))
                     .arg(number(*measured.distance));
    }
    if (lines.isEmpty()) {
        if (isAssembly() || m_shape.isNull()) {
            statusBar()->showMessage(
                tr("Vyber hranu alebo plochu modelu. Shift pridáva ďalšie hrany."), 6000);
            return;
        }
        const ctrl3d::geom::ShapeProperties body = m_kernel->properties(m_shape);
        lines << tr("Objem: %1 mm³").arg(number(body.volume, 2))
              << tr("Povrch: %1 mm²").arg(number(body.area, 2))
              << tr("Ťažisko: X %1  Y %2  Z %3 mm")
                     .arg(number(body.center[0]), number(body.center[1]), number(body.center[2]))
              << tr("Hmotnosť: %1")
                     .arg(formatMass(ctrl3d::core::massGrams(m_document.appearance(), body.volume)));
    } else {
        lines << tr("Zakrivené hrany a plochy sa merajú na zobrazenej sieti, vychádzajú o málo kratšie.");
    }
    statusBar()->showMessage(lines.front(), 10000);
    QMessageBox::information(this, tr("Meranie"), lines.join(QLatin1Char('\n')));
}

// Shell: the body is hollowed and opened at the selected face.
void MainWindow::addShell() {
    if (isAssembly()) {
        return;
    }
    if (m_shape.isNull()) {
        statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 5000);
        return;
    }
    const int face = m_viewport->selectedFace();
    if (face < 0) {
        statusBar()->showMessage(tr("Najprv klikni na plochu modelu, ktorá sa má otvoriť."), 6000);
        return;
    }
    bool accepted = false;
    const double thickness = QInputDialog::getDouble(this, tr("Škrupina"), tr("Hrúbka steny (mm):"),
                                                     2.0, 0.001, 10000.0, 3, &accepted);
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
            tr("Najprv vyber rovnú plochu modelu alebo rovinu v strome."), 6000);
        return;
    }
    bool accepted = false;
    const double distance = QInputDialog::getDouble(
        this, tr("Referenčná rovina"), tr("Vzdialenosť od vybranej roviny (mm, záporná = opačne):"),
        10.0, -100000.0, 100000.0, 3, &accepted);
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
        statusBar()->showMessage(tr("Rovina pridaná. Vyber ju v strome a daj Skica."), 6000);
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
    dialog.setWindowTitle(tr("Rotácia"));
    auto* form = new QFormLayout(&dialog);
    // The axis: one of the sketch's own axes, or one of its lines.
    auto* axis = new QComboBox(&dialog);
    const int keep = editing ? 1 : 0;  // items before the fixed ones
    if (editing) {
        axis->addItem(tr("Ponechať súčasnú os"));
    }
    axis->addItem(tr("Zvislá os skice (Y)"));
    axis->addItem(tr("Vodorovná os skice (X)"));
    const std::size_t shownLines = std::min<std::size_t>(sketch.lines.size(), 20);
    for (std::size_t i = 0; i < shownLines; ++i) {
        const ctrl3d::core::SketchLine& line = sketch.lines[i];
        axis->addItem(tr("Čiara %1: (%2; %3) – (%4; %5)")
                          .arg(static_cast<int>(i) + 1)
                          .arg(line.a.x, 0, 'f', 1).arg(line.a.y, 0, 'f', 1)
                          .arg(line.b.x, 0, 'f', 1).arg(line.b.y, 0, 'f', 1));
    }
    form->addRow(tr("Os:"), axis);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(0.1, 360.0);
    angle->setDecimals(2);
    angle->setValue(value(ctrl3d::geom::kParamAngle, 360.0));
    angle->setSuffix(QStringLiteral("°"));
    form->addRow(tr("Uhol:"), angle);
    auto* remove = new QCheckBox(tr("Odobrať materiál (drážka)"), &dialog);
    remove->setChecked(value(ctrl3d::geom::kParamRevolveCut, 0.0) != 0.0);
    remove->setEnabled(editing || !m_shape.isNull());
    form->addRow(remove);
    auto* flip = new QCheckBox(tr("Otočiť smer"), &dialog);
    flip->setChecked(value(ctrl3d::geom::kParamFlip, 0.0) != 0.0);
    form->addRow(flip);
    auto* symmetric = new QCheckBox(tr("Symetricky na obe strany"), &dialog);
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
                           std::map<std::string, double>& params, bool editing) {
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
    dialog.setWindowTitle(linear ? tr("Lineárne pole") : mirror ? tr("Zrkadlenie") : tr("Kruhové pole"));
    auto* form = new QFormLayout(&dialog);
    form->addRow(tr("Prvky:"), new QLabel(what, &dialog));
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
            direction->addItem(tr("Ponechať súčasný smer"));
        }
        direction->addItems(axes);
        if (flatFace) {
            direction->addItem(tr("Kolmo na vybranú plochu"));
        } else if (roundFace) {
            direction->addItem(tr("Pozdĺž osi vybranej plochy"));
        }
        faceOffered = flatFace || roundFace;
        form->addRow(tr("Smer:"), direction);
        count = spin(value(ctrl3d::geom::kParamCount, 3), 1, 1000, 0);
        form->addRow(tr("Počet (aj s pôvodným):"), count);
        spacing = spin(value(ctrl3d::geom::kParamSpacing, 20), -100000, 100000, 3);
        spacing->setSuffix(QStringLiteral(" mm"));
        form->addRow(tr("Rozstup (záporný = opačne):"), spacing);
        const bool hasSecond = value(ctrl3d::geom::kParamCount2, 1) > 1.5;
        second = new QComboBox(&dialog);
        second->addItem(tr("žiadny"));
        if (hasSecond) {
            second->addItem(tr("Ponechať súčasný"));
            second->setCurrentIndex(1);
        }
        second->addItems(axes);
        form->addRow(tr("Druhý smer:"), second);
        count2 = spin(hasSecond ? value(ctrl3d::geom::kParamCount2, 2) : 2, 2, 1000, 0);
        form->addRow(tr("Počet v 2. smere:"), count2);
        spacing2 = spin(value(ctrl3d::geom::kParamSpacing2, 20), -100000, 100000, 3);
        spacing2->setSuffix(QStringLiteral(" mm"));
        form->addRow(tr("Rozstup v 2. smere:"), spacing2);
    } else if (!mirror) {
        if (editing) {
            direction->addItem(tr("Ponechať súčasnú os"));
        }
        direction->addItem(tr("Os X cez počiatok"));
        direction->addItem(tr("Os Y cez počiatok"));
        direction->addItem(tr("Os Z cez počiatok"));
        if (roundFace) {
            direction->addItem(tr("Os vybranej valcovej plochy"));
            faceOffered = true;
        }
        if (!editing) {
            direction->setCurrentIndex(roundFace ? 3 : 2);
        }
        form->addRow(tr("Os:"), direction);
        count = spin(value(ctrl3d::geom::kParamCount, 6), 2, 1000, 0);
        form->addRow(tr("Počet (aj s pôvodným):"), count);
        angle = spin(value(ctrl3d::geom::kParamAngle, 360), -360, 360, 2);
        angle->setSuffix(QStringLiteral("°"));
        form->addRow(tr("Celkový uhol:"), angle);
    } else {
        if (editing) {
            direction->addItem(tr("Ponechať súčasnú rovinu"));
        }
        direction->addItem(tr("Pravá rovina (YZ)"));
        direction->addItem(tr("Horná rovina (XZ)"));
        direction->addItem(tr("Predná rovina (XY)"));
        if (flatFace) {
            direction->addItem(tr("Vybraná plocha modelu"));
            faceOffered = true;
            if (!editing) {
                direction->setCurrentIndex(3);
            }
        }
        form->addRow(tr("Rovina zrkadlenia:"), direction);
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
    const int choice = direction->currentIndex() - keep;
    if (choice >= 3 && faceOffered && anchor) {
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
        const bool hadSecond = second->count() == 5;  // with "keep the present one"
        const int picked = second->currentIndex();
        if (picked == 0) {
            for (const char* key : {"dir2X", "dir2Y", "dir2Z", ctrl3d::geom::kParamCount2,
                                    ctrl3d::geom::kParamSpacing2}) {
                params.erase(key);
            }
        } else {
            const int axisIndex = picked - (hadSecond ? 2 : 1);
            if (axisIndex >= 0) {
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
        statusBar()->showMessage(tr("Pole sa nedá vytvoriť: %1").arg(QString::fromStdString(error)),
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
        statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 5000);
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
                sources.push_back(id);
                names << displayName(*feature);
                break;
            default:
                break;
        }
    }
    if (sources.empty() && type != FeatureType::Mirror) {
        statusBar()->showMessage(
            tr("Najprv vyber v strome prvky, ktoré sa majú opakovať (vysunutie, odobratie, "
               "rotácia alebo pole). Shift pridáva ďalšie."),
            7000);
        return;
    }
    std::map<std::string, double> params;
    if (!askRepeat(type, sources.empty() ? tr("celé teleso") : names.join(QStringLiteral(", ")),
                   params, false)) {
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
        statusBar()->showMessage(tr("Model zatiaľ nemá teleso."), 5000);
        return;
    }
    const std::vector<int> edges = m_viewport->selectedEdges();
    if (edges.empty()) {
        statusBar()->showMessage(
            tr("Najprv klikni na hrany modelu. Shift pridáva ďalšie hrany do výberu."), 6000);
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
        if (askRepeat(feature->type, names.isEmpty() ? tr("celé teleso") : names.join(QStringLiteral(", ")),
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
