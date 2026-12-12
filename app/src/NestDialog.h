#pragma once

#include <QDialog>
#include <QString>

#include <vector>

#include "ctrl3d/core/Nesting.h"
#include "ctrl3d/geom/Kernel.h"

class DrawingWidget;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTableWidget;

// Nesting flat parts on stock sheets for a laser, plasma or water jet: the parts and how many of
// each, the sheets in stock, the gap and margin; the sheets as laid out, how much of each is
// used, and DXF files for the machine and a PDF of the layout.
class NestDialog : public QDialog {
    Q_OBJECT

public:
    NestDialog(ctrl3d::geom::Kernel& kernel, QWidget* parent = nullptr);
    // Puts a part file in the list (or one more of it, when it is there).
    void addPart(const QString& path);

private:
    void addFiles();
    void addStock(double width, double height, int count);
    void run();
    void showSheet(int index);
    void saveDxf();
    void savePdf();
    void remember() const;
    std::vector<ctrl3d::core::NestStock> stock() const;

    ctrl3d::geom::Kernel& m_kernel;
    QTableWidget* m_parts = nullptr;
    QTableWidget* m_stock = nullptr;
    QComboBox* m_process = nullptr;
    QDoubleSpinBox* m_gap = nullptr;
    QDoubleSpinBox* m_margin = nullptr;
    QComboBox* m_turns = nullptr;
    QDoubleSpinBox* m_seconds = nullptr;
    QCheckBox* m_labels = nullptr;
    QPushButton* m_dxf = nullptr;
    QPushButton* m_pdf = nullptr;
    QLabel* m_summary = nullptr;
    DrawingWidget* m_view = nullptr;

    // The parts as read, in the order of the list, and the last result.
    struct Entry {
        QString path;
        ctrl3d::core::NestPart part;
        double thickness = 0.0;
        QString material;
    };
    std::vector<Entry> m_entries;
    std::vector<ctrl3d::core::NestPart> m_nested;
    std::vector<ctrl3d::core::NestStock> m_nestedStock;
    ctrl3d::core::NestResult m_result;
    bool m_done = false;
};
