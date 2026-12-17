#pragma once

#include <vector>

#include <QDialog>
#include <QKeySequence>
#include <QString>

#include "Settings.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QKeySequenceEdit;
class QLabel;
class QLineEdit;
class QListWidget;
class QSpinBox;
class QStackedWidget;
class QTreeWidget;
class QTreeWidgetItem;

// A command of the main window, for the keyboard shortcuts page.
struct CommandInfo {
    QString id;
    QString title;
    QKeySequence current;
    QKeySequence standard;  // what it has when the user changed nothing
};

// The settings window: a menu of sections on the left, the chosen section
// on the right. Nothing is applied until it is accepted.
class SettingsDialog : public QDialog {
    Q_OBJECT

public:
    SettingsDialog(const Settings& settings, std::vector<CommandInfo> commands,
                   QWidget* parent = nullptr);

    // The settings as edited. Call after the dialog was accepted.
    Settings result() const;

    void accept() override;

private:
    QWidget* displayPage();
    QWidget* appearancePage();
    QWidget* languagePage();
    QWidget* unitsPage();
    QWidget* sketchPage();
    QWidget* drawingPage();
    QWidget* mousePage();
    QWidget* shortcutsPage();
    void addPage(const QString& icon, const QString& title, QWidget* page);

    struct BindingRow {
        QComboBox* button = nullptr;
        QComboBox* modifier = nullptr;
    };
    BindingRow bindingRow(const MouseBinding& binding);
    static MouseBinding bindingOf(const BindingRow& row);
    static void showBinding(const BindingRow& row, const MouseBinding& binding);

    void fillShortcuts();
    void shortcutSelected();
    void setSelectedShortcut(const QKeySequence& sequence);

    Settings m_settings;
    std::vector<CommandInfo> m_commands;

    QListWidget* m_menu = nullptr;
    QStackedWidget* m_pages = nullptr;
    QLabel* m_title = nullptr;

    QComboBox* m_quality = nullptr;
    QCheckBox* m_smoothing = nullptr;
    QComboBox* m_scheme = nullptr;
    QComboBox* m_language = nullptr;
    QCheckBox* m_gridSnap = nullptr;
    QComboBox* m_units = nullptr;
    QComboBox* m_standard = nullptr;
    QCheckBox* m_contextBar = nullptr;
    QCheckBox* m_hidePlanes = nullptr;
    QComboBox* m_cubeCorner = nullptr;
    QComboBox* m_viewBar = nullptr;
    QCheckBox* m_fitFirstDimension = nullptr;
    QComboBox* m_drawingStandard = nullptr;
    QComboBox* m_drawingProjection = nullptr;
    QComboBox* m_drawingFormat = nullptr;
    QCheckBox* m_drawingLandscape = nullptr;
    QCheckBox* m_drawingHidden = nullptr;
    QCheckBox* m_drawingTangent = nullptr;
    QCheckBox* m_drawingIsometric = nullptr;
    QLineEdit* m_drawingCompany = nullptr;
    QLineEdit* m_dwgConverter = nullptr;
    QComboBox* m_drawingTemplate = nullptr;
    QLineEdit* m_drawingAuthor = nullptr;
    QLineEdit* m_drawingTolerance = nullptr;
    QDoubleSpinBox* m_drawingThick = nullptr;
    QDoubleSpinBox* m_drawingThin = nullptr;
    QDoubleSpinBox* m_drawingText = nullptr;
    QComboBox* m_drawingDecimal = nullptr;
    QComboBox* m_drawingArrows = nullptr;
    QComboBox* m_ribbonLabels = nullptr;
    QDoubleSpinBox* m_drawingFrame = nullptr;
    QDoubleSpinBox* m_drawingCaption = nullptr;
    QDoubleSpinBox* m_drawingTitle = nullptr;
    QDoubleSpinBox* m_drawingArrowLength = nullptr;
    QDoubleSpinBox* m_drawingExtensionGap = nullptr;
    QDoubleSpinBox* m_drawingExtensionOver = nullptr;
    QDoubleSpinBox* m_drawingTextGap = nullptr;
    QComboBox* m_drawingTextPlacement = nullptr;
    QCheckBox* m_drawingHatch = nullptr;
    QCheckBox* m_drawingPartsList = nullptr;

    BindingRow m_rotate, m_pan, m_zoom;
    QDoubleSpinBox* m_rotateSpeed = nullptr;
    QSpinBox* m_wheelStep = nullptr;
    QCheckBox* m_invertWheel = nullptr;
    QCheckBox* m_zoomToCursor = nullptr;

    QLineEdit* m_filter = nullptr;
    QTreeWidget* m_shortcuts = nullptr;
    QKeySequenceEdit* m_sequence = nullptr;
};
