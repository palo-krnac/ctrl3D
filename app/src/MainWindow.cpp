#include "MainWindow.h"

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
#include <QFileDialog>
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
#include <QMessageBox>
#include <QPushButton>
#include <QSplitter>
#include <QStatusBar>
#include <QTabBar>
#include <QTabWidget>
#include <QToolBar>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "ctrl3d/geom/Model.h"
#include "ctrl3d/io/DocumentFile.h"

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
    connect(m_viewport, &Viewport::selectionChanged, this, [this] {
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
            [this](QTreeWidgetItem* item, int) { editFeature(item); });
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

    m_selectAction = makeAction("pointer", tr("Výber"), tr("Vybrať čiaru, kružnicu alebo kótu (Esc)"));
    m_lineAction = makeAction("line", tr("Čiara"), tr("Čiara: klikaj body, pravé tlačidlo ukončí"));
    m_rectangleAction = makeAction("rectangle", tr("Obdĺžnik"), tr("Obdĺžnik: dva protiľahlé rohy"));
    m_circleAction = makeAction("circle", tr("Kružnica"), tr("Kružnica: stred a bod na obvode"));
    m_arcAction = makeAction("arc", tr("Oblúk"),
                             tr("Oblúk: stred, začiatok a koniec; smer určíš pohybom myši"));
    m_dimensionAction = makeAction(
        "dimensions", tr("Inteligentná kóta"),
        tr("Kóta: klikni na čiaru, kružnicu alebo dva body, potom umiestni text a zadaj hodnotu"));
    const struct {
        QAction* action;
        Viewport::SketchTool tool;
    } tools[] = {{m_selectAction, Viewport::SketchTool::None},
                 {m_lineAction, Viewport::SketchTool::Line},
                 {m_rectangleAction, Viewport::SketchTool::Rectangle},
                 {m_circleAction, Viewport::SketchTool::Circle},
                 {m_arcAction, Viewport::SketchTool::Arc},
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
    QAction* extrude = makeAction("arrow-bar-up", tr("Vysunutie"),               // placeholder
                                  tr("Pridať materiál vysunutím vybranej skice"));
    connect(extrude, &QAction::triggered, this, [this] { sweep(false); });
    features->addAction(extrude);
    QAction* cut = makeAction("cut", tr("Odobratie"),                            // placeholder
                              tr("Odobrať materiál podľa vybranej skice, napríklad dieru"));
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
    features->addSeparator();
    QAction* material = makeAction("material", tr("Materiál"), tr("Materiál a farba dielu"));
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
    QAction* sketchFillet = makeAction(
        "sketch-fillet", tr("Zaoblenie rohu"),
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
    };
    for (const auto& relation : relations) {
        QAction* action = makeAction(relation.icon, relation.text, relation.tip);
        const ConstraintType type = relation.type;
        connect(action, &QAction::triggered, this, [this, type] { addRelation(type); });
        sketch->addAction(action);
    }

    QToolBar* sheetMetal = addRibbonTab(tr("Plechy"));
    sheetMetal->addAction(makeStub("file", tr("Základná príruba"), "M3"));     // placeholder
    sheetMetal->addAction(makeStub("file-export", tr("Rozvin"), "M3"));        // placeholder

    QToolBar* weldments = addRibbonTab(tr("Zvárance"));
    weldments->addAction(makeStub("binary-tree", tr("Konštrukčný profil"), "M3"));  // placeholder

    QToolBar* evaluate = addRibbonTab(tr("Vyhodnotenie"));
    evaluate->addAction(makeStub("ruler-measure", tr("Merať"), "M1"));
    QAction* mass = makeAction("cube", tr("Objem a hmotnosť"), tr("Objem a hmotnosť telesa"));
    connect(mass, &QAction::triggered, this, [this] {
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
    QAction* materialEvaluate = makeAction("material", tr("Materiál"), tr("Materiál a farba dielu"));
    connect(materialEvaluate, &QAction::triggered, this, &MainWindow::showMaterial);
    evaluate->addAction(materialEvaluate);

    QToolBar* render = addRibbonTab(tr("Render"));
    render->addAction(makeStub("photo", tr("Finálny render"), "M4"));
    render->addAction(makeStub("camera", tr("Kamera"), "M4"));
    render->addAction(makeStub("sun", tr("Scéna a svetlo"), "M4"));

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
    QAction* newAction = makeAction("file-plus", tr("&Nový diel"));
    newAction->setShortcut(QKeySequence::New);
    connect(newAction, &QAction::triggered, this, &MainWindow::newPart);
    file->addAction(newAction);

    QAction* open = makeAction("folder-open", tr("&Otvoriť…"));
    open->setShortcut(QKeySequence::Open);
    connect(open, &QAction::triggered, this, &MainWindow::openDocument);
    file->addAction(open);

    QAction* save = makeAction("device-floppy", tr("&Uložiť"));
    save->setShortcut(QKeySequence::Save);
    connect(save, &QAction::triggered, this, [this] { saveDocument(); });
    file->addAction(save);

    QAction* saveAs = new QAction(tr("Uložiť &ako…"), this);
    saveAs->setShortcut(QKeySequence::SaveAs);
    connect(saveAs, &QAction::triggered, this, [this] { saveDocumentAs(); });
    file->addAction(saveAs);
    file->addSeparator();

    QAction* importAction = makeAction("file", tr("&Importovať STEP…"));
    connect(importAction, &QAction::triggered, this, &MainWindow::importStep);
    file->addAction(importAction);

    QAction* step = makeAction("file-export", tr("Exportovať STEP…"));
    connect(step, &QAction::triggered, this, &MainWindow::exportStep);
    file->addAction(step);

    file->addSeparator();
    QAction* closeTab = new QAction(tr("&Zavrieť dokument"), this);
    closeTab->setShortcut(QKeySequence::Close);
    connect(closeTab, &QAction::triggered, this, [this] { closeDocument(m_current); });
    file->addAction(closeTab);
    QAction* nextTab = new QAction(tr("Ďalší dokument"), this);
    nextTab->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Tab));
    connect(nextTab, &QAction::triggered, this, [this] {
        if (m_open.size() > 1) {
            switchTo((m_current + 1) % static_cast<int>(m_open.size()));
        }
    });
    file->addAction(nextTab);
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

    QAction* remove = makeAction("x", tr("Z&mazať"));
    remove->setShortcut(QKeySequence::Delete);
    connect(remove, &QAction::triggered, this, &MainWindow::deleteSelected);
    edit->addAction(remove);

    QAction* rebuild = makeAction("refresh", tr("&Prepočítať"));
    rebuild->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_B));
    connect(rebuild, &QAction::triggered, this, [this] { refreshAll(); });
    edit->addAction(rebuild);

    QMenu* tools = menuBar()->addMenu(tr("&Nástroje"));
    QAction* settings = makeAction("settings", tr("&Nastavenia…"));
    connect(settings, &QAction::triggered, this, &MainWindow::showSettings);
    tools->addAction(settings);
}

// ---------------------------------------------------------------------------
// Settings

void MainWindow::applySettings() {
    Theme::apply(*qApp, m_settings.dark ? Theme::Mode::Dark : Theme::Mode::Light);
    m_viewport->setOptions(m_settings.smoothing, m_settings.gridSnap);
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

void MainWindow::showSettings() {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Nastavenia"));
    auto* form = new QFormLayout(&dialog);

    auto* quality = new QComboBox(&dialog);
    quality->addItems({tr("Nízka (rýchle)"), tr("Stredná"), tr("Vysoká (hladké oblúky)")});
    quality->setCurrentIndex(m_settings.quality);
    form->addRow(tr("Kvalita zobrazenia:"), quality);

    auto* smoothing = new QCheckBox(tr("Vyhladzovať hrany"), &dialog);
    smoothing->setChecked(m_settings.smoothing);
    form->addRow(QString(), smoothing);

    auto* gridSnap = new QCheckBox(tr("Prichytávať body skice na mriežku"), &dialog);
    gridSnap->setChecked(m_settings.gridSnap);
    form->addRow(tr("Skica:"), gridSnap);

    auto* dark = new QCheckBox(tr("Tmavá téma"), &dialog);
    dark->setChecked(m_settings.dark);
    form->addRow(tr("Vzhľad:"), dark);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);

    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const bool remesh = quality->currentIndex() != m_settings.quality;
    m_settings.quality = quality->currentIndex();
    m_settings.smoothing = smoothing->isChecked();
    m_settings.gridSnap = gridSnap->isChecked();
    m_settings.dark = dark->isChecked();
    m_settings.save();
    applySettings();
    if (remesh) {
        rebuildModel(false);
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
        if (feature == nullptr || feature->suppressed ||
            (feature->type != FeatureType::Extrude && feature->type != FeatureType::Cut)) {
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
            // Axes of the sketch plane; see core::SketchPlane.
            double ax[3] = {1, 0, 0}, ay[3] = {0, 1, 0}, an[3] = {0, 0, 1};
            if (sketch.plane == ctrl3d::core::SketchPlane::Top) {
                ay[1] = 0; ay[2] = -1;
                an[1] = 1; an[2] = 0;
            } else if (sketch.plane == ctrl3d::core::SketchPlane::Right) {
                ax[0] = 0; ax[2] = -1;
                an[0] = 1; an[2] = 0;
            }
            // Heights the feature spans along the plane normal.
            double low = sketch.offset - depth, high = sketch.offset + depth;
            if (!isCut) {
                const double outward = sketch.flipped ? -1.0 : 1.0;
                const double end = sketch.offset + (flip ? -outward : outward) * depth;
                low = std::min(sketch.offset, end);
                high = std::max(sketch.offset, end);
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
                    const double p[3] = {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
                    const ctrl3d::core::Point2 uv{p[0] * ax[0] + p[1] * ax[1] + p[2] * ax[2],
                                                  p[0] * ay[0] + p[1] * ay[1] + p[2] * ay[2]};
                    const double height = p[0] * an[0] + p[1] * an[1] + p[2] * an[2];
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
    m_dimensionAction->setChecked(sketching && tool == Viewport::SketchTool::Dimension);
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
    } automatic[] = {{"Sketch", tr("Skica")},     {"Extrude", tr("Vysunutie")},
                     {"Cut", tr("Odobratie")},    {"Revolve", tr("Rotácia")},
                     {"Fillet", tr("Zaoblenie")}, {"Chamfer", tr("Skosenie")},
                     {"Plane", tr("Rovina")},     {"Import", tr("Import")}};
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
    const QStringList paths = QFileDialog::getOpenFileNames(this, tr("Otvoriť"), {},
                                                            tr("ctrl3D diel (*.ctrl3d)"));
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
    QString path = QFileDialog::getSaveFileName(this, tr("Uložiť ako"), m_filePath,
                                                tr("ctrl3D diel (*.ctrl3d)"));
    if (path.isEmpty()) {
        return false;
    }
    if (!path.endsWith(QStringLiteral(".ctrl3d"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".ctrl3d");
    }
    m_document.setName(QFileInfo(path).completeBaseName().toStdString());
    m_filePath = path;
    return saveDocument();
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

void MainWindow::sweep(bool cut) {
    // Which sketches: the one being edited, else those selected in the tree
    // or in the view, else the last sketch that no feature uses yet.
    std::vector<FeatureId> sketchIds;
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
        return;
    }
    for (const FeatureId id : sketchIds) {
        const Feature* sketch = m_document.find(id);
        if (sketch == nullptr || !sketch->sketch ||
            ctrl3d::core::findProfiles(*sketch->sketch).empty()) {
            statusBar()->showMessage(
                tr("Skica nemá uzavretý profil. Čiary musia na seba nadväzovať až do začiatku."),
                6000);
            return;
        }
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

    // Double click on a sketch opens it; on an extrude or cut it opens the
    // same dialog that created it. Other sizes are edited in the panel below
    // the tree.
    if (feature->sketch) {
        startSketch(feature->id);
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
