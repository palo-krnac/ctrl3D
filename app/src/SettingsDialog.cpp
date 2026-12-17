#include "SettingsDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeySequenceEdit>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QScreen>
#include <QScrollArea>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "Icons.h"
#include "Theme.h"
#include "Translator.h"
#include "ctrl3d/geom/DrawingExport.h"

namespace {

// A line of small grey text under a control.
QLabel* hint(const QString& text, QWidget* parent) {
    auto* label = new QLabel(text, parent);
    label->setObjectName(QStringLiteral("settingsHint"));
    label->setWordWrap(true);
    return label;
}

// A page: its controls at the top, empty space below.
QFormLayout* pageLayout(QWidget* page) {
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* form = new QFormLayout;
    form->setVerticalSpacing(10);
    form->setHorizontalSpacing(16);
    outer->addLayout(form);
    outer->addStretch(1);
    return form;
}

const int kIdRole = Qt::UserRole;

}  // namespace

SettingsDialog::SettingsDialog(const Settings& settings, std::vector<CommandInfo> commands,
                               QWidget* parent)
    : QDialog(parent), m_settings(settings), m_commands(std::move(commands)) {
    setWindowTitle(tr("Settings"));
    // Never bigger than the screen it opens on; its pages scroll, so it can be made smaller still.
    const QScreen* screen = parent != nullptr && parent->screen() != nullptr ? parent->screen() : QGuiApplication::primaryScreen();
    const QRect room = screen != nullptr ? screen->availableGeometry() : QRect(0, 0, 1280, 800);
    resize(std::min(880, room.width() * 85 / 100), std::min(620, room.height() * 85 / 100));
    setMinimumSize(480, 320);
    setSizeGripEnabled(true);

    auto* outer = new QHBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(0);

    m_menu = new QListWidget(this);
    m_menu->setObjectName(QStringLiteral("settingsMenu"));
    m_menu->setFixedWidth(210);
    m_menu->setIconSize(QSize(18, 18));
    outer->addWidget(m_menu);

    auto* right = new QVBoxLayout;
    right->setContentsMargins(24, 20, 24, 16);
    right->setSpacing(14);
    m_title = new QLabel(this);
    m_title->setObjectName(QStringLiteral("settingsTitle"));
    right->addWidget(m_title);
    m_pages = new QStackedWidget(this);
    right->addWidget(m_pages, 1);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Save"));
    buttons->button(QDialogButtonBox::Cancel)->setText(tr("Cancel"));
    connect(buttons, &QDialogButtonBox::accepted, this, &SettingsDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &SettingsDialog::reject);
    right->addWidget(buttons);
    outer->addLayout(right, 1);

    addPage(QStringLiteral("eye"), tr("Display"), displayPage());
    addPage(QStringLiteral("sun"), tr("Appearance"), appearancePage());
    addPage(QStringLiteral("file"), tr("Language"), languagePage());
    addPage(QStringLiteral("ruler-measure"), tr("Units"), unitsPage());
    addPage(QStringLiteral("pencil"), tr("Sketch"), sketchPage());
    addPage(QStringLiteral("drawing"), tr("Drawings"), drawingPage());
    addPage(QStringLiteral("pointer"), tr("Mouse"), mousePage());
    addPage(QStringLiteral("settings"), tr("Keyboard Shortcuts"), shortcutsPage());

    connect(m_menu, &QListWidget::currentRowChanged, this, [this](int row) {
        if (row < 0) {
            return;
        }
        m_pages->setCurrentIndex(row);
        m_title->setText(m_menu->item(row)->text());
    });
    m_menu->setCurrentRow(0);
}

void SettingsDialog::addPage(const QString& icon, const QString& title, QWidget* page) {
    // The same colour selected or not: the selected row is light, not the accent.
    m_menu->addItem(new QListWidgetItem(Icons::get(icon, Theme::foreground()), title));
    // A page scrolls rather than making the dialog taller than the screen (and the window jump
    // about as wrapped hints change its height while it is resized).
    if (page->findChild<QTabWidget*>(QString(), Qt::FindDirectChildrenOnly) != nullptr) {
        m_pages->addWidget(page);
        return;
    }
    auto* scroll = new QScrollArea(m_pages);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setWidget(page);
    m_pages->addWidget(scroll);
}

QWidget* SettingsDialog::displayPage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_quality = new QComboBox(page);
    m_quality->addItems({tr("Low (fast)"), tr("Medium"), tr("High (smooth curves)")});
    m_quality->setCurrentIndex(m_settings.quality);
    form->addRow(tr("Display quality:"), m_quality);
    form->addRow(QString(), hint(tr("Higher quality splits round faces more finely. Large "
                                    "assemblies turn more slowly with it."), page));
    m_smoothing = new QCheckBox(tr("Smooth edges"), page);
    m_smoothing->setChecked(m_settings.smoothing);
    form->addRow(QString(), m_smoothing);
    m_contextBar = new QCheckBox(tr("Show a small toolbar next to what was clicked"), page);
    m_contextBar->setChecked(m_settings.contextBar);
    form->addRow(QString(), m_contextBar);
    m_hidePlanes = new QCheckBox(tr("Hide the base planes once the part has a sketch"), page);
    m_hidePlanes->setChecked(m_settings.hidePlanes);
    form->addRow(QString(), m_hidePlanes);
    form->addRow(QString(), hint(tr("A plane shows again while it is selected in the tree."), page));
    m_cubeCorner = new QComboBox(page);
    m_cubeCorner->addItems({tr("Bottom left"), tr("Bottom right"), tr("Top left"), tr("Top right"), tr("Hidden")});
    m_cubeCorner->setCurrentIndex(std::clamp(m_settings.cubeCorner, 0, 4));
    form->addRow(tr("View cube:"), m_cubeCorner);
    m_viewBar = new QComboBox(page);
    m_viewBar->addItems({tr("At the top"), tr("At the bottom"), tr("Hidden")});
    m_viewBar->setCurrentIndex(std::clamp(m_settings.viewBar, 0, 2));
    form->addRow(tr("Bar of view buttons:"), m_viewBar);
    form->addRow(QString(), hint(tr("Hidden, its views stay on Ctrl+1 to Ctrl+7 and on the view cube."), page));
    return page;
}

QWidget* SettingsDialog::appearancePage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_scheme = new QComboBox(page);
    for (const QString& id : Theme::schemeIds()) {
        m_scheme->addItem(Theme::schemeName(id), id);
    }
    m_scheme->setCurrentIndex(std::max(0, m_scheme->findData(m_settings.scheme)));
    form->addRow(tr("Colour scheme:"), m_scheme);
    form->addRow(QString(), hint(tr("The black-and-white schemes use no colour at all. The "
                                    "others mark the active tool and the selection with one "
                                    "colour; icons stay monochrome in all of them."), page));
    m_ribbonLabels = new QComboBox(page);
    m_ribbonLabels->addItem(tr("Icons only (names in their tooltips)"));
    m_ribbonLabels->addItem(tr("Icons with their names beside them"));
    m_ribbonLabels->addItem(tr("Larger icons with their names under them"));
    m_ribbonLabels->setCurrentIndex(std::clamp(m_settings.ribbonLabels, 0, 2));
    form->addRow(tr("Toolbar:"), m_ribbonLabels);
    return page;
}

QWidget* SettingsDialog::languagePage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_language = new QComboBox(page);
    m_language->addItem(tr("Follow the system"), QStringLiteral("auto"));
    for (const QString& code : TableTranslator::available()) {
        m_language->addItem(TableTranslator::nativeName(code), code);
    }
    m_language->setCurrentIndex(std::max(0, m_language->findData(m_settings.language)));
    form->addRow(tr("Program language:"), m_language);
    form->addRow(QString(), hint(tr("A change of language takes effect when the program is "
                                    "started again."), page));
    return page;
}

QWidget* SettingsDialog::unitsPage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_units = new QComboBox(page);
    m_units->addItem(tr("Metric (millimetres)"));
    m_units->addItem(tr("Imperial (inches)"));
    m_units->setCurrentIndex(m_settings.imperial ? 1 : 0);
    form->addRow(tr("Lengths:"), m_units);
    form->addRow(QString(), hint(tr("Only what is shown and typed changes. Files stay in millimetres, "
                                    "angles in degrees and mass in grams and kilograms."), page));
    m_standard = new QComboBox(page);
    m_standard->addItem(QStringLiteral("ISO"));
    m_standard->addItem(QStringLiteral("DIN"));
    m_standard->setCurrentIndex(m_settings.standard == 1 ? 1 : 0);
    form->addRow(tr("Standard:"), m_standard);
    form->addRow(QString(), hint(tr("Screws, nuts and other parts from the toolbox are named and sized "
                                    "by this standard."), page));
    return page;
}

QWidget* SettingsDialog::sketchPage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_gridSnap = new QCheckBox(tr("Snap sketch points to the grid"), page);
    m_gridSnap->setChecked(m_settings.gridSnap);
    form->addRow(m_gridSnap);
    form->addRow(hint(tr("The grid follows the zoom: the closer, the finer the step."), page));
    m_fitFirstDimension =
        new QCheckBox(tr("The first dimension of a new part scales the sketch and fits the view"), page);
    m_fitFirstDimension->setChecked(m_settings.fitFirstDimension);
    form->addRow(m_fitFirstDimension);
    form->addRow(hint(tr("Whatever size the first shape was drawn at, it takes the size of its "
                         "first dimension and fills the view."), page));
    return page;
}

QWidget* SettingsDialog::drawingPage() {
    auto* page = new QWidget(this);
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* tabs = new QTabWidget(page);
    outer->addWidget(tabs);
    // Each part of the drawings' settings its own tab, scrolling on a small screen.
    const auto section = [&](const QString& title) {
        auto* scroll = new QScrollArea(tabs);
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto* inner = new QWidget(scroll);
        scroll->setWidget(inner);
        QFormLayout* f = pageLayout(inner);
        f->setContentsMargins(4, 12, 12, 4);
        tabs->addTab(scroll, title);
        return f;
    };
    QFormLayout* form = section(tr("Standard"));
    m_drawingStandard = new QComboBox(page);
    m_drawingStandard->addItem(tr("ISO (international)"));
    m_drawingStandard->addItem(tr("ASME (America)"));
    m_drawingStandard->addItem(tr("DIN (Germany)"));
    m_drawingStandard->addItem(tr("STN / ČSN (Slovakia, Czechia)"));
    m_drawingStandard->addItem(tr("JIS (Japan)"));
    m_drawingStandard->setCurrentIndex(m_settings.drawingStandard);
    form->addRow(tr("Standard:"), m_drawingStandard);
    form->addRow(QString(), hint(tr("Line widths, dashes, lettering, the frame and the title block of new drawings "
                                    "follow it. Each sheet can be set to another one."), page));
    const auto ownWidth = [page](double value, double top, const QString& standard) {
        auto* spin = new QDoubleSpinBox(page);
        spin->setRange(0.0, top);
        spin->setDecimals(2);
        spin->setSingleStep(0.05);
        spin->setSuffix(QStringLiteral(" mm"));
        spin->setSpecialValueText(standard);
        spin->setValue(value);
        return spin;
    };
    form->addRow(QString(), hint(tr("ISO 128 and ISO 3098 for lines and lettering, ISO 129-1 for dimensions, ISO 5457 and "
                                    "ISO 7200 for the frame and title block; ASME Y14.2 and Y14.5; DIN 15 and DIN 406; "
                                    "STN 01 3130 / ČSN 01 3130; JIS B 0001. Every setting on the other tabs left at "
                                    "\"By the standard\" follows it."),
                                 page));
    form = section(tr("Lines and Lettering"));
    m_drawingThick = ownWidth(m_settings.drawingLineThick, 2.0, tr("By the standard"));
    form->addRow(tr("Visible edges:"), m_drawingThick);
    m_drawingThin = ownWidth(m_settings.drawingLineThin, 1.0, tr("By the standard"));
    form->addRow(tr("Thin lines:"), m_drawingThin);
    m_drawingText = ownWidth(m_settings.drawingTextHeight, 10.0, tr("By the standard"));
    form->addRow(tr("Lettering:"), m_drawingText);
    m_drawingFrame = ownWidth(m_settings.drawingFrameWidth, 2.0, tr("By the standard"));
    form->addRow(tr("Frame and title block:"), m_drawingFrame);
    m_drawingCaption = ownWidth(m_settings.drawingCaptionHeight, 10.0, tr("By the standard"));
    form->addRow(tr("View captions:"), m_drawingCaption);
    m_drawingTitle = ownWidth(m_settings.drawingTitleHeight, 20.0, tr("By the standard"));
    form->addRow(tr("Drawing title:"), m_drawingTitle);
    form->addRow(QString(), hint(tr("Line widths in ISO 128 come in groups: 0.25 / 0.5, 0.35 / 0.7, 0.5 / 1.0 mm for "
                                    "thin / thick lines. Lettering (ISO 3098): 2.5, 3.5, 5, 7, 10 mm."),
                                 page));
    form = section(tr("Dimensions"));
    m_drawingDecimal = new QComboBox(page);
    m_drawingDecimal->addItem(tr("By the standard"));
    m_drawingDecimal->addItem(tr("Comma (12,5)"));
    m_drawingDecimal->addItem(tr("Point (12.5)"));
    m_drawingDecimal->setCurrentIndex(m_settings.drawingDecimal);
    form->addRow(tr("Decimal sign:"), m_drawingDecimal);
    m_drawingArrows = new QComboBox(page);
    m_drawingArrows->addItem(tr("By the standard"));
    m_drawingArrows->addItem(tr("Filled arrowheads"));
    m_drawingArrows->addItem(tr("Open arrowheads"));
    m_drawingArrows->addItem(tr("Oblique strokes"));
    m_drawingArrows->addItem(tr("Dots"));
    m_drawingArrows->setCurrentIndex(m_settings.drawingArrows);
    form->addRow(tr("Dimension line ends:"), m_drawingArrows);
    m_drawingArrowLength = ownWidth(m_settings.drawingArrowLength, 10.0, tr("By the standard"));
    form->addRow(tr("Arrowhead length:"), m_drawingArrowLength);
    m_drawingExtensionGap = ownWidth(m_settings.drawingExtensionGap, 10.0, tr("By the standard"));
    form->addRow(tr("Extension line gap:"), m_drawingExtensionGap);
    m_drawingExtensionOver = ownWidth(m_settings.drawingExtensionOver, 10.0, tr("By the standard"));
    form->addRow(tr("Extension line past the dimension line:"), m_drawingExtensionOver);
    m_drawingTextGap = ownWidth(m_settings.drawingTextGap, 10.0, tr("By the standard"));
    form->addRow(tr("Text over its line:"), m_drawingTextGap);
    m_drawingTextPlacement = new QComboBox(page);
    m_drawingTextPlacement->addItem(tr("By the standard"));
    m_drawingTextPlacement->addItem(tr("Over the line, turned with it (ISO)"));
    m_drawingTextPlacement->addItem(tr("Level, in a break of the line (ASME)"));
    m_drawingTextPlacement->setCurrentIndex(std::clamp(m_settings.drawingTextPlacement, 0, 2));
    form->addRow(tr("Dimension text:"), m_drawingTextPlacement);
    form = section(tr("Sheet and Views"));
    m_drawingProjection = new QComboBox(page);
    m_drawingProjection->addItem(tr("As the standard has it"));
    m_drawingProjection->addItem(tr("First angle (the view from above below)"));
    m_drawingProjection->addItem(tr("Third angle (the view from above above)"));
    m_drawingProjection->setCurrentIndex(m_settings.drawingProjection);
    form->addRow(tr("Projection:"), m_drawingProjection);
    m_drawingFormat = new QComboBox(page);
    for (const char* format : {"A4", "A3", "A2", "A1", "A0"}) {
        m_drawingFormat->addItem(QString::fromLatin1(format));
    }
    m_drawingFormat->setCurrentIndex(m_settings.drawingFormat);
    form->addRow(tr("Paper:"), m_drawingFormat);
    m_drawingLandscape = new QCheckBox(tr("Landscape"), page);
    m_drawingLandscape->setChecked(m_settings.drawingLandscape);
    form->addRow(m_drawingLandscape);
    m_drawingIsometric = new QCheckBox(tr("Add an isometric view to the standard views"), page);
    m_drawingIsometric->setChecked(m_settings.drawingIsometric);
    form->addRow(m_drawingIsometric);
    m_drawingHidden = new QCheckBox(tr("Show hidden edges in new views"), page);
    m_drawingHidden->setChecked(m_settings.drawingHiddenLines);
    form->addRow(m_drawingHidden);
    m_drawingTangent = new QCheckBox(tr("Show tangent edges in new views"), page);
    m_drawingTangent->setChecked(m_settings.drawingTangentLines);
    form->addRow(m_drawingTangent);
    m_drawingHatch = new QCheckBox(tr("Hatch cut faces by their material (ISO 128-50)"), page);
    m_drawingHatch->setChecked(m_settings.drawingHatchByMaterial);
    form->addRow(m_drawingHatch);
    m_drawingPartsList = new QCheckBox(tr("A parts list over the title block of an assembly's drawing"), page);
    m_drawingPartsList->setChecked(m_settings.drawingPartsList);
    form->addRow(m_drawingPartsList);
    form = section(tr("Title Block"));
    m_drawingCompany = new QLineEdit(m_settings.drawingCompany, page);
    form->addRow(tr("Company:"), m_drawingCompany);
    m_drawingAuthor = new QLineEdit(m_settings.drawingAuthor, page);
    form->addRow(tr("Drawn by:"), m_drawingAuthor);
    m_drawingTolerance = new QLineEdit(m_settings.drawingTolerance, page);
    m_drawingTolerance->setPlaceholderText(QStringLiteral("ISO 2768-mK"));
    form->addRow(tr("General tolerances:"), m_drawingTolerance);
    form->addRow(QString(), hint(tr("What the title block of a new drawing starts with."), page));
    {
        // The templates in the user's folder for them, and one chosen elsewhere.
        auto* row = new QWidget(page);
        auto* line = new QHBoxLayout(row);
        line->setContentsMargins(0, 0, 0, 0);
        m_drawingTemplate = new QComboBox(row);
        m_drawingTemplate->addItem(tr("None (the settings above)"), QString());
        const QDir folder(Settings::templatesFolder());
        for (const QFileInfo& file : folder.entryInfoList({QStringLiteral("*.ctrl3ddrt")}, QDir::Files, QDir::Name)) {
            m_drawingTemplate->addItem(file.completeBaseName(), file.absoluteFilePath());
        }
        if (!m_settings.drawingTemplate.isEmpty() && m_drawingTemplate->findData(m_settings.drawingTemplate) < 0) {
            m_drawingTemplate->addItem(QFileInfo(m_settings.drawingTemplate).completeBaseName(), m_settings.drawingTemplate);
        }
        m_drawingTemplate->setCurrentIndex(std::max(0, m_drawingTemplate->findData(m_settings.drawingTemplate)));
        auto* browse = new QPushButton(tr("Browse..."), row);
        line->addWidget(m_drawingTemplate, 1);
        line->addWidget(browse);
        connect(browse, &QPushButton::clicked, this, [this] {
            const QString chosen = QFileDialog::getOpenFileName(this, tr("Drawing Template"), Settings::templatesFolder(),
                                                                tr("Drawing templates (*.ctrl3ddrt)"));
            if (!chosen.isEmpty()) {
                if (m_drawingTemplate->findData(chosen) < 0) {
                    m_drawingTemplate->addItem(QFileInfo(chosen).completeBaseName(), chosen);
                }
                m_drawingTemplate->setCurrentIndex(m_drawingTemplate->findData(chosen));
            }
        });
        form->addRow(tr("Template:"), row);
        form->addRow(QString(), hint(tr("New drawings start from it: paper, title block, lines and what is drawn on the sheet. "
                                        "Make one with File › Save as Template."),
                                     page));
    }
    form = section(tr("Export"));
    {
        auto* row = new QWidget(page);
        auto* line = new QHBoxLayout(row);
        line->setContentsMargins(0, 0, 0, 0);
        m_dwgConverter = new QLineEdit(m_settings.dwgConverter, row);
        const QString found = QString::fromStdString(ctrl3d::geom::dwgConverter());
        m_dwgConverter->setPlaceholderText(found.isEmpty() || !m_settings.dwgConverter.isEmpty() ? tr("none found") : found);
        auto* browse = new QPushButton(tr("Browse..."), row);
        line->addWidget(m_dwgConverter, 1);
        line->addWidget(browse);
        connect(browse, &QPushButton::clicked, this, [this] {
            const QString chosen = QFileDialog::getOpenFileName(this, tr("DWG Converter"));
            if (!chosen.isEmpty()) {
                m_dwgConverter->setText(chosen);
            }
        });
        form->addRow(tr("DWG converter:"), row);
        form->addRow(QString(), hint(tr("DWG is written through the free ODA File Converter or LibreDWG's dxf2dwg; "
                                        "empty looks for them where they are usually installed."),
                                     page));
    }
    return page;
}

SettingsDialog::BindingRow SettingsDialog::bindingRow(const MouseBinding& binding) {
    BindingRow row;
    row.button = new QComboBox(this);
    row.button->addItem(tr("Middle button (wheel)"), static_cast<int>(Qt::MiddleButton));
    row.button->addItem(tr("Right button"), static_cast<int>(Qt::RightButton));
    row.modifier = new QComboBox(this);
    row.modifier->addItem(tr("no key"), static_cast<int>(Qt::NoModifier));
    row.modifier->addItem(QStringLiteral("Ctrl"), static_cast<int>(Qt::ControlModifier));
    row.modifier->addItem(QStringLiteral("Shift"), static_cast<int>(Qt::ShiftModifier));
    row.modifier->addItem(QStringLiteral("Alt"), static_cast<int>(Qt::AltModifier));
    showBinding(row, binding);
    return row;
}

void SettingsDialog::showBinding(const BindingRow& row, const MouseBinding& binding) {
    row.button->setCurrentIndex(std::max(0, row.button->findData(static_cast<int>(binding.button))));
    row.modifier->setCurrentIndex(
        std::max(0, row.modifier->findData(static_cast<int>(binding.modifier))));
}

MouseBinding SettingsDialog::bindingOf(const BindingRow& row) {
    MouseBinding binding;
    binding.button = static_cast<Qt::MouseButton>(row.button->currentData().toInt());
    binding.modifier = static_cast<Qt::KeyboardModifier>(row.modifier->currentData().toInt());
    return binding;
}

QWidget* SettingsDialog::mousePage() {
    auto* page = new QWidget(this);
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(12);

    auto* buttonsBox = new QGroupBox(tr("Buttons in the 3D view"), page);
    auto* buttonsForm = new QFormLayout(buttonsBox);
    const auto addBinding = [&](const QString& label, BindingRow& row, const MouseBinding& binding) {
        row = bindingRow(binding);
        auto* line = new QHBoxLayout;
        line->addWidget(row.button, 2);
        line->addWidget(new QLabel(QStringLiteral("+"), buttonsBox));
        line->addWidget(row.modifier, 1);
        buttonsForm->addRow(label, line);
    };
    addBinding(tr("Rotate:"), m_rotate, m_settings.rotate);
    addBinding(tr("Pan:"), m_pan, m_settings.pan);
    addBinding(tr("Zoom by dragging:"), m_zoom, m_settings.zoom);
    buttonsForm->addRow(hint(tr("The left button selects and draws. A double click with the "
                                "middle button shows the whole model. In a sketch the right button "
                                "ends a chain of lines."), buttonsBox));
    outer->addWidget(buttonsBox);

    auto* speedBox = new QGroupBox(tr("Speed and wheel"), page);
    auto* speedForm = new QFormLayout(speedBox);
    m_rotateSpeed = new QDoubleSpinBox(speedBox);
    m_rotateSpeed->setRange(0.05, 2.0);
    m_rotateSpeed->setSingleStep(0.05);
    m_rotateSpeed->setDecimals(2);
    m_rotateSpeed->setSuffix(tr(" ° per pixel"));
    m_rotateSpeed->setValue(m_settings.rotateSpeed);
    speedForm->addRow(tr("Rotation speed:"), m_rotateSpeed);
    m_wheelStep = new QSpinBox(speedBox);
    m_wheelStep->setRange(2, 60);
    m_wheelStep->setSuffix(QStringLiteral(" %"));
    m_wheelStep->setValue(m_settings.wheelStep);
    speedForm->addRow(tr("Wheel step:"), m_wheelStep);
    m_invertWheel = new QCheckBox(tr("Reverse the wheel direction"), speedBox);
    m_invertWheel->setChecked(m_settings.invertWheel);
    speedForm->addRow(m_invertWheel);
    m_zoomToCursor = new QCheckBox(tr("Zoom towards the place under the cursor"), speedBox);
    m_zoomToCursor->setChecked(m_settings.zoomToCursor);
    speedForm->addRow(m_zoomToCursor);
    outer->addWidget(speedBox);

    auto* defaults = new QPushButton(tr("Default mouse settings"), page);
    connect(defaults, &QPushButton::clicked, this, [this] {
        const Settings standard;
        showBinding(m_rotate, standard.rotate);
        showBinding(m_pan, standard.pan);
        showBinding(m_zoom, standard.zoom);
        m_rotateSpeed->setValue(standard.rotateSpeed);
        m_wheelStep->setValue(standard.wheelStep);
        m_invertWheel->setChecked(standard.invertWheel);
        m_zoomToCursor->setChecked(standard.zoomToCursor);
    });
    auto* line = new QHBoxLayout;
    line->addWidget(defaults);
    line->addStretch(1);
    outer->addLayout(line);
    outer->addStretch(1);
    return page;
}

QWidget* SettingsDialog::shortcutsPage() {
    auto* page = new QWidget(this);
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(10);

    m_filter = new QLineEdit(page);
    m_filter->setPlaceholderText(tr("Search for a command…"));
    m_filter->setClearButtonEnabled(true);
    outer->addWidget(m_filter);

    m_shortcuts = new QTreeWidget(page);
    m_shortcuts->setColumnCount(3);
    m_shortcuts->setHeaderLabels({tr("Command"), tr("Shortcut"), tr("Default")});
    m_shortcuts->setRootIsDecorated(false);
    m_shortcuts->setUniformRowHeights(true);
    m_shortcuts->header()->setStretchLastSection(false);
    m_shortcuts->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_shortcuts->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_shortcuts->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    outer->addWidget(m_shortcuts, 1);

    auto* line = new QHBoxLayout;
    line->addWidget(new QLabel(tr("New shortcut:"), page));
    m_sequence = new QKeySequenceEdit(page);
    m_sequence->setEnabled(false);
    line->addWidget(m_sequence, 1);
    auto* clear = new QPushButton(tr("Clear"), page);
    auto* standard = new QPushButton(tr("Default"), page);
    auto* all = new QPushButton(tr("Restore all"), page);
    line->addWidget(clear);
    line->addWidget(standard);
    line->addWidget(all);
    outer->addLayout(line);
    outer->addWidget(hint(tr("Select a command, click the field and press the keys. A single "
                             "letter without Ctrl is a shortcut too (for example L for a line)."), page));

    fillShortcuts();

    connect(m_filter, &QLineEdit::textChanged, this, [this](const QString& text) {
        for (int i = 0; i < m_shortcuts->topLevelItemCount(); ++i) {
            QTreeWidgetItem* item = m_shortcuts->topLevelItem(i);
            item->setHidden(!text.isEmpty() && !item->text(0).contains(text, Qt::CaseInsensitive) &&
                            !item->text(1).contains(text, Qt::CaseInsensitive));
        }
    });
    connect(m_shortcuts, &QTreeWidget::itemSelectionChanged, this, &SettingsDialog::shortcutSelected);
    connect(m_sequence, &QKeySequenceEdit::editingFinished, this, [this] {
        // One key press is one shortcut; chords of several are cut to the first.
        const QKeySequence typed = m_sequence->keySequence();
        setSelectedShortcut(typed.isEmpty() ? typed : QKeySequence(typed[0]));
    });
    connect(clear, &QPushButton::clicked, this, [this] { setSelectedShortcut(QKeySequence()); });
    connect(standard, &QPushButton::clicked, this, [this] {
        const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
        if (chosen.isEmpty()) {
            return;
        }
        const QString id = chosen.front()->data(0, kIdRole).toString();
        for (const CommandInfo& command : m_commands) {
            if (command.id == id) {
                setSelectedShortcut(command.standard);
            }
        }
    });
    connect(all, &QPushButton::clicked, this, [this] {
        for (CommandInfo& command : m_commands) {
            command.current = command.standard;
        }
        fillShortcuts();
    });
    return page;
}

void SettingsDialog::fillShortcuts() {
    m_shortcuts->clear();
    for (const CommandInfo& command : m_commands) {
        auto* item = new QTreeWidgetItem(m_shortcuts);
        item->setText(0, command.title);
        item->setText(1, command.current.toString(QKeySequence::NativeText));
        item->setText(2, command.standard.toString(QKeySequence::NativeText));
        item->setData(0, kIdRole, command.id);
    }
    m_shortcuts->sortItems(0, Qt::AscendingOrder);
    if (m_sequence != nullptr) {
        m_sequence->clear();
        m_sequence->setEnabled(false);
    }
}

void SettingsDialog::shortcutSelected() {
    const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
    m_sequence->setEnabled(!chosen.isEmpty());
    if (chosen.isEmpty()) {
        m_sequence->clear();
        return;
    }
    const QString id = chosen.front()->data(0, kIdRole).toString();
    for (const CommandInfo& command : m_commands) {
        if (command.id == id) {
            m_sequence->setKeySequence(command.current);
        }
    }
}

void SettingsDialog::setSelectedShortcut(const QKeySequence& sequence) {
    const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
    if (chosen.isEmpty()) {
        return;
    }
    const QString id = chosen.front()->data(0, kIdRole).toString();
    for (CommandInfo& command : m_commands) {
        if (command.id == id) {
            command.current = sequence;
        }
    }
    chosen.front()->setText(1, sequence.toString(QKeySequence::NativeText));
    m_sequence->setKeySequence(sequence);
}

void SettingsDialog::accept() {
    // Two drags must not share a button and key, and two commands a shortcut.
    const MouseBinding rotate = bindingOf(m_rotate), pan = bindingOf(m_pan), zoom = bindingOf(m_zoom);
    if (rotate == pan || rotate == zoom || pan == zoom) {
        m_menu->setCurrentRow(5);
        QMessageBox::warning(this, tr("Settings"),
                             tr("Rotate, pan and zoom must each have a different button or a "
                                "different key."));
        return;
    }
    for (std::size_t i = 0; i < m_commands.size(); ++i) {
        if (m_commands[i].current.isEmpty()) {
            continue;
        }
        for (std::size_t j = i + 1; j < m_commands.size(); ++j) {
            if (m_commands[i].current == m_commands[j].current) {
                m_menu->setCurrentRow(6);
                QMessageBox::warning(
                    this, tr("Settings"),
                    tr("Two commands have the shortcut %1: “%2” and “%3”. Change or clear one of "
                       "them.")
                        .arg(m_commands[i].current.toString(QKeySequence::NativeText),
                             m_commands[i].title, m_commands[j].title));
                return;
            }
        }
    }
    QDialog::accept();
}

Settings SettingsDialog::result() const {
    Settings settings = m_settings;
    settings.quality = m_quality->currentIndex();
    settings.smoothing = m_smoothing->isChecked();
    settings.scheme = m_scheme->currentData().toString();
    settings.language = m_language->currentData().toString();
    settings.gridSnap = m_gridSnap->isChecked();
    settings.imperial = m_units->currentIndex() == 1;
    settings.standard = m_standard->currentIndex() == 1 ? 1 : 0;
    settings.contextBar = m_contextBar->isChecked();
    settings.hidePlanes = m_hidePlanes->isChecked();
    settings.cubeCorner = m_cubeCorner->currentIndex();
    settings.viewBar = m_viewBar->currentIndex();
    settings.fitFirstDimension = m_fitFirstDimension->isChecked();
    settings.drawingStandard = m_drawingStandard->currentIndex();
    settings.ribbonLabels = m_ribbonLabels->currentIndex();
    settings.drawingFrameWidth = m_drawingFrame->value();
    settings.drawingCaptionHeight = m_drawingCaption->value();
    settings.drawingTitleHeight = m_drawingTitle->value();
    settings.drawingArrowLength = m_drawingArrowLength->value();
    settings.drawingExtensionGap = m_drawingExtensionGap->value();
    settings.drawingExtensionOver = m_drawingExtensionOver->value();
    settings.drawingTextGap = m_drawingTextGap->value();
    settings.drawingTextPlacement = m_drawingTextPlacement->currentIndex();
    settings.drawingHatchByMaterial = m_drawingHatch->isChecked();
    settings.drawingPartsList = m_drawingPartsList->isChecked();
    settings.drawingProjection = m_drawingProjection->currentIndex();
    settings.drawingFormat = m_drawingFormat->currentIndex();
    settings.drawingLandscape = m_drawingLandscape->isChecked();
    settings.drawingHiddenLines = m_drawingHidden->isChecked();
    settings.drawingTangentLines = m_drawingTangent->isChecked();
    settings.drawingIsometric = m_drawingIsometric->isChecked();
    settings.drawingCompany = m_drawingCompany->text().trimmed();
    settings.dwgConverter = m_dwgConverter->text().trimmed();
    settings.drawingTemplate = m_drawingTemplate->currentData().toString();
    settings.drawingAuthor = m_drawingAuthor->text().trimmed();
    settings.drawingTolerance = m_drawingTolerance->text().trimmed();
    settings.drawingLineThick = m_drawingThick->value();
    settings.drawingLineThin = m_drawingThin->value();
    settings.drawingTextHeight = m_drawingText->value();
    settings.drawingDecimal = m_drawingDecimal->currentIndex();
    settings.drawingArrows = m_drawingArrows->currentIndex();
    settings.rotate = bindingOf(m_rotate);
    settings.pan = bindingOf(m_pan);
    settings.zoom = bindingOf(m_zoom);
    settings.rotateSpeed = m_rotateSpeed->value();
    settings.wheelStep = m_wheelStep->value();
    settings.invertWheel = m_invertWheel->isChecked();
    settings.zoomToCursor = m_zoomToCursor->isChecked();
    settings.shortcuts.clear();
    for (const CommandInfo& command : m_commands) {
        if (command.current != command.standard) {
            settings.shortcuts[command.id] = command.current;
        }
    }
    return settings;
}
