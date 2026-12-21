#include "Theme.h"

#include <QApplication>
#include <QCoreApplication>
#include <QPalette>
#include <QStyleFactory>

namespace {

struct Scheme {
    const char* id;
    const char* name;  // translated for display
    bool dark;
    const char* background;
    const char* panel;
    const char* raised;  // buttons and input fields
    const char* foreground;
    const char* border;
    const char* disabled;
    const char* accent;
    const char* accentText;
};

// The first two are the plain black-and-white ones: their accent is the
// text colour itself, so the active tool shows by inversion.
const Scheme kSchemes[] = {
    {"light", QT_TRANSLATE_NOOP("Theme", "Light (black and white)"), false, "#ffffff", "#f3f3f3", "#ffffff",
     "#111111", "#c9c9c9", "#9b9b9b", "#111111", "#ffffff"},
    {"dark", QT_TRANSLATE_NOOP("Theme", "Dark (black and white)"), true, "#1c1c1c", "#262626", "#303030",
     "#ededed", "#444444", "#6f6f6f", "#ededed", "#1c1c1c"},
    {"graphite", QT_TRANSLATE_NOOP("Theme", "Graphite"), true, "#24272b", "#2f3338", "#3a3f45",
     "#e4e7ea", "#484e55", "#7b838c", "#3d8bd9", "#ffffff"},
    {"steel", QT_TRANSLATE_NOOP("Theme", "Steel"), false, "#f7f8fa", "#e7eaee", "#ffffff",
     "#1d2530", "#b9c0c9", "#8e97a3", "#2f6fb5", "#ffffff"},
    {"midnight", QT_TRANSLATE_NOOP("Theme", "Midnight"), true, "#151b26", "#1d2533", "#273144",
     "#dfe6f2", "#34425a", "#6c7b93", "#4aa3c7", "#0d1118"},
    {"sand", QT_TRANSLATE_NOOP("Theme", "Sand"), false, "#fbf9f4", "#efebe2", "#ffffff",
     "#2a2520", "#cbc4b6", "#9c9486", "#a8672c", "#ffffff"},
};

const Scheme* g_scheme = &kSchemes[0];

}  // namespace

QStringList Theme::schemeIds() {
    QStringList ids;
    for (const Scheme& scheme : kSchemes) {
        ids << QString::fromLatin1(scheme.id);
    }
    return ids;
}

QString Theme::schemeName(const QString& id) {
    for (const Scheme& scheme : kSchemes) {
        if (id == QLatin1String(scheme.id)) {
            return QCoreApplication::translate("Theme", scheme.name);
        }
    }
    return id;
}

Theme::Mode Theme::mode() { return g_scheme->dark ? Mode::Dark : Mode::Light; }

QColor Theme::background() { return QColor(g_scheme->background); }
QColor Theme::panel()      { return QColor(g_scheme->panel); }
QColor Theme::foreground() { return QColor(g_scheme->foreground); }
QColor Theme::border()     { return QColor(g_scheme->border); }
QColor Theme::disabled()   { return QColor(g_scheme->disabled); }
QColor Theme::accent()     { return QColor(g_scheme->accent); }
QColor Theme::accentText() { return QColor(g_scheme->accentText); }
QColor Theme::active()     { return QColor(0xF2, 0x8C, 0x28); }  // what is on: orange in every scheme

void Theme::apply(QApplication& app, const QString& schemeId) {
    g_scheme = &kSchemes[0];
    for (const Scheme& scheme : kSchemes) {
        if (schemeId == QLatin1String(scheme.id)) {
            g_scheme = &scheme;
        }
    }
    const QColor raised(g_scheme->raised);

    app.setStyle(QStyleFactory::create("Fusion"));

    QPalette palette;
    palette.setColor(QPalette::Window, panel());
    palette.setColor(QPalette::WindowText, foreground());
    palette.setColor(QPalette::Base, background());
    palette.setColor(QPalette::AlternateBase, panel());
    palette.setColor(QPalette::Text, foreground());
    palette.setColor(QPalette::Button, raised);
    palette.setColor(QPalette::ButtonText, foreground());
    palette.setColor(QPalette::ToolTipBase, background());
    palette.setColor(QPalette::ToolTipText, foreground());
    palette.setColor(QPalette::Highlight, accent());
    palette.setColor(QPalette::HighlightedText, accentText());
    palette.setColor(QPalette::PlaceholderText, disabled());
    palette.setColor(QPalette::Disabled, QPalette::WindowText, disabled());
    palette.setColor(QPalette::Disabled, QPalette::Text, disabled());
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, disabled());
    app.setPalette(palette);

    // %1 background, %2 panel, %3 text, %4 border, %5 disabled, %6 accent,
    // %7 text on the accent, %8 buttons and fields.
    const QString qss = QString::fromLatin1(R"(
        QMainWindow, QMenuBar, QStatusBar, QDialog { background: %2; color: %3; }
        QMenuBar::item { padding: 4px 10px; }
        QMenuBar::item:selected, QMenu::item:selected { background: %6; color: %7; }
        QMenu { background: %1; color: %3; border: 1px solid %4; padding: 4px 0; }
        QMenu::item { padding: 5px 24px 5px 24px; }
        QMenu::separator { height: 1px; background: %4; margin: 4px 0; }
        QTabWidget::pane { border: 0; border-top: 1px solid %4; background: %2; }
        QTabBar::tab { background: %2; color: %3; padding: 6px 14px; border: 0; }
        QTabBar::tab:selected { border-bottom: 2px solid %6; font-weight: 600; }
        QTabBar::tab:hover:!selected { border-bottom: 2px solid %4; }
        QToolBar { background: %2; border: 0; spacing: 2px; padding: 2px; }
        QToolButton { color: %3; border: 1px solid transparent; border-radius: 4px; padding: 4px 6px; }
        QToolButton:hover { border-color: %4; background: %8; }
        QToolButton:pressed { background: %6; color: %7; border-color: %6; }
        QToolButton:checked { background: transparent; color: %3; border: 1px solid transparent; }
        QToolButton:checked:hover { border-color: %4; background: %8; }
        QToolButton:disabled { color: %5; }
        QToolBar#ribbonBar { padding: 3px 6px 3px 12px; spacing: 1px; }
        QToolBar#ribbonBar QToolButton { padding: 3px 5px; }
        QWidget#propertyGrid { font-size: 8.5pt; }
        QWidget#propertyGrid QLineEdit, QWidget#propertyGrid QAbstractSpinBox, QWidget#propertyGrid QComboBox {
            min-height: 18px; padding: 1px 4px; }
        QTreeWidget, QListWidget, QTableWidget { background: %1; color: %3; border: 0; outline: 0; }
        QTreeWidget::item, QListWidget::item { padding: 2px 0; }
        QTreeWidget::item:selected, QListWidget::item:selected, QTableWidget::item:selected {
            background: %6; color: %7; }
        QHeaderView::section { background: %2; color: %3; border: 0; border-bottom: 1px solid %4;
                               padding: 4px 6px; }
        QSplitter::handle { background: %4; }
        QSplitter::handle:horizontal { width: 1px; }
        QStatusBar { border-top: 1px solid %4; }
        QLineEdit, QAbstractSpinBox, QComboBox, QKeySequenceEdit {
            background: %8; color: %3; border: 1px solid %4; border-radius: 4px; padding: 3px 6px;
            selection-background-color: %6; selection-color: %7; }
        QLineEdit:focus, QAbstractSpinBox:focus, QComboBox:focus { border-color: %6; }
        QLineEdit:disabled, QAbstractSpinBox:disabled, QComboBox:disabled, QKeySequenceEdit:disabled {
            background: %2; color: %5; }
        QCheckBox:disabled, QRadioButton:disabled, QLabel:disabled { color: %5; }
        QComboBox QAbstractItemView { background: %1; color: %3; border: 1px solid %4;
                                      selection-background-color: %6; selection-color: %7; }
        QPushButton { background: %8; color: %3; border: 1px solid %4; border-radius: 4px;
                      padding: 5px 14px; min-width: 64px; }
        QPushButton:hover { border-color: %6; }
        QPushButton:default { border-color: %6; }
        QPushButton:pressed { background: %6; color: %7; }
        QPushButton:disabled { color: %5; }
        QGroupBox { border: 1px solid %4; border-radius: 6px; margin-top: 10px; padding: 10px 8px 8px 8px; }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: %3; }
        QScrollBar:vertical { background: %2; width: 12px; margin: 0; }
        QScrollBar:horizontal { background: %2; height: 12px; margin: 0; }
        QScrollBar::handle { background: %4; border-radius: 4px; min-height: 24px; min-width: 24px;
                             margin: 2px; }
        QScrollBar::handle:hover { background: %5; }
        QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
        QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }
        QToolTip { background: %1; color: %3; border: 1px solid %4; padding: 4px; }
        QListWidget#settingsMenu { background: %2; border-right: 1px solid %4; padding: 6px 0; }
        QListWidget#settingsMenu::item { padding: 9px 16px; border-left: 3px solid transparent; }
        QListWidget#settingsMenu::item:selected { background: %1; color: %3;
                                                  border-left: 3px solid %6; font-weight: 600; }
        QFrame#contextBar { background: %2; border: 1px solid %4; border-radius: 6px; }
        QLabel#settingsTitle { font-size: 16px; font-weight: 600; }
        QLabel#settingsHint { color: %5; }
    )")
        .arg(background().name(), panel().name(), foreground().name(), border().name(),
             disabled().name(), accent().name(), accentText().name(), raised.name());
    app.setStyleSheet(qss);
}
