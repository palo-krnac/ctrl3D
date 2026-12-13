#pragma once

#include <QDialog>
#include <QString>

#include <functional>
#include <string>

#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/geom/DrawingModel.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QTableWidget;
class TitleBlockPreview;

// The title block editor: its boxes (what each shows, its caption, place, size and lettering),
// layouts after the standards to start from (ISO 7200, ASME Y14.1, a simple one), a logo, and
// templates of one's own saved to and opened from files.
class TitleBlockDialog : public QDialog {
    Q_OBJECT

public:
    using Draw = std::function<ctrl3d::geom::SheetPicture(const ctrl3d::core::Drawing&)>;
    using Caption = std::function<QString(const std::string&)>;

    TitleBlockDialog(const ctrl3d::core::Sheet& sheet, Draw draw, Caption caption, QWidget* parent = nullptr);

    ctrl3d::core::TitleLayout layout() const;
    // Whether the layout is to be the one of new drawings too.
    bool forNewDrawings() const;

private:
    void showLayout(const ctrl3d::core::TitleLayout& layout);
    void addRow(const ctrl3d::core::TitleCell& cell);
    void refresh();
    void choose(int row);
    void moveCell(int row, double dx, double dy);
    void loadLogo();
    void openTemplate();
    void saveTemplate();

    ctrl3d::core::Sheet m_sheet;
    Draw m_draw;
    Caption m_caption;
    QComboBox* m_preset = nullptr;
    QLineEdit* m_name = nullptr;
    QDoubleSpinBox* m_width = nullptr;
    QDoubleSpinBox* m_height = nullptr;
    QTableWidget* m_cells = nullptr;
    QCheckBox* m_default = nullptr;
    TitleBlockPreview* m_preview = nullptr;
    // The logo as kept in the layout.
    std::string m_logoPng, m_logoRgb;
    int m_logoWidth = 0, m_logoHeight = 0;
    bool m_filling = false;
};
