#pragma once

#include <memory>
#include <vector>

#include <QMainWindow>
#include <QString>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/Kernel.h"

class QAction;
class QStackedWidget;
class QTabWidget;
class QToolBar;
class QTreeWidget;
class Viewport;

// Main window with the layout common in mechanical CAD programs:
//   top     command ribbon with tabs
//   left    feature tree (replaced by the property panel during a command)
//   centre  3D view with the view toolbar above it
//   right   task pane (library, materials, appearances)
//   bottom  status bar
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);

private:
    void buildMenus();
    QWidget* buildRibbon();
    QWidget* buildViewArea();
    QWidget* buildTaskPane();
    void refreshTree();
    void refreshIcons();
    void updateTitle();

    // Creates an action with a Tabler icon that follows the theme.
    QAction* makeAction(const QString& icon, const QString& text, const QString& tip = {});
    // Same, wired to a "not implemented yet" status message.
    QAction* makeStub(const QString& icon, const QString& text, const QString& milestone);
    QToolBar* addRibbonTab(const QString& title);

    void newPart();
    void showTestBox();
    void exportStep();
    void toggleTheme();

    QString displayName(const ctrl3d::core::Feature& feature) const;

    ctrl3d::core::Document m_document;
    std::unique_ptr<ctrl3d::geom::Kernel> m_kernel;
    ctrl3d::geom::Shape m_shape;

    QTabWidget* m_ribbon = nullptr;
    QStackedWidget* m_leftPanel = nullptr;
    QTreeWidget* m_tree = nullptr;
    Viewport* m_viewport = nullptr;
    QAction* m_themeAction = nullptr;

    struct IconAction {
        QAction* action;
        QString icon;
    };
    std::vector<IconAction> m_iconActions;
};
