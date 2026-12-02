#include "Theme.h"

#include <QApplication>
#include <QPalette>
#include <QString>
#include <QStyleFactory>

Theme::Mode Theme::s_mode = Theme::Mode::Light;

Theme::Mode Theme::mode() { return s_mode; }

QColor Theme::background() { return s_mode == Mode::Light ? QColor("#ffffff") : QColor("#1c1c1c"); }
QColor Theme::panel()      { return s_mode == Mode::Light ? QColor("#f3f3f3") : QColor("#262626"); }
QColor Theme::foreground() { return s_mode == Mode::Light ? QColor("#111111") : QColor("#ededed"); }
QColor Theme::border()     { return s_mode == Mode::Light ? QColor("#c9c9c9") : QColor("#444444"); }
QColor Theme::disabled()   { return s_mode == Mode::Light ? QColor("#9b9b9b") : QColor("#6f6f6f"); }

void Theme::apply(QApplication& app, Mode mode) {
    s_mode = mode;

    app.setStyle(QStyleFactory::create("Fusion"));

    QPalette palette;
    palette.setColor(QPalette::Window, panel());
    palette.setColor(QPalette::WindowText, foreground());
    palette.setColor(QPalette::Base, background());
    palette.setColor(QPalette::AlternateBase, panel());
    palette.setColor(QPalette::Text, foreground());
    palette.setColor(QPalette::Button, panel());
    palette.setColor(QPalette::ButtonText, foreground());
    palette.setColor(QPalette::ToolTipBase, background());
    palette.setColor(QPalette::ToolTipText, foreground());
    palette.setColor(QPalette::Highlight, foreground());
    palette.setColor(QPalette::HighlightedText, background());
    palette.setColor(QPalette::PlaceholderText, disabled());
    palette.setColor(QPalette::Disabled, QPalette::WindowText, disabled());
    palette.setColor(QPalette::Disabled, QPalette::Text, disabled());
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, disabled());
    app.setPalette(palette);

    const QString qss = QString::fromLatin1(R"(
        QMainWindow, QMenuBar, QStatusBar { background: %2; color: %3; }
        QMenuBar::item:selected, QMenu::item:selected { background: %3; color: %1; }
        QMenu { background: %1; color: %3; border: 1px solid %4; }
        QTabWidget::pane { border: 0; border-top: 1px solid %4; background: %2; }
        QTabBar::tab { background: %2; color: %3; padding: 5px 14px; border: 0; }
        QTabBar::tab:selected { border-bottom: 2px solid %3; font-weight: 600; }
        QToolBar { background: %2; border: 0; spacing: 2px; padding: 2px; }
        QToolButton { color: %3; border: 1px solid transparent; border-radius: 4px; padding: 4px 6px; }
        QToolButton:hover { border-color: %4; }
        QToolButton:pressed, QToolButton:checked { background: %3; color: %1; }
        QToolButton:disabled { color: %5; }
        QTreeWidget, QListWidget { background: %1; color: %3; border: 0; }
        QTreeWidget::item:selected, QListWidget::item:selected { background: %3; color: %1; }
        QSplitter::handle { background: %4; }
        QSplitter::handle:horizontal { width: 1px; }
        QStatusBar { border-top: 1px solid %4; }
    )")
        .arg(background().name(), panel().name(), foreground().name(),
             border().name(), disabled().name());
    app.setStyleSheet(qss);
}
