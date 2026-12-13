#include "TitleBlockDialog.h"

#include <QBuffer>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>

#include "DrawingWidget.h"
#include "ctrl3d/io/DocumentFile.h"

using ctrl3d::core::TitleCell;
using ctrl3d::core::TitleLayout;
using ctrl3d::geom::DrawingItem;

namespace {

enum Column { Field, CaptionColumn, X, Y, Width, Height, Lettering, Centred, Columns };

}  // namespace

// The title block as it will be printed; a click picks a box, dragging moves it by whole mm.
class TitleBlockPreview : public QWidget {
public:
    explicit TitleBlockPreview(QWidget* parent) : QWidget(parent) {
        setMinimumSize(520, 150);
        setMouseTracking(false);
    }

    std::function<void(int)> picked;
    std::function<void(int, double, double)> moved;  // the box and its new corner

    void show(const ctrl3d::geom::SheetPicture& picture, const TitleLayout& layout, int chosen) {
        m_picture = picture;
        m_layout = layout;
        m_chosen = chosen;
        // The block's corner: the lowest left point of the title block's lines.
        double x0 = std::numeric_limits<double>::max(), y0 = x0, x1 = -x0, y1 = -x0;
        for (const DrawingItem& item : m_picture.items) {
            if (item.layer != "TITLE") {
                continue;
            }
            for (const auto& p : item.points) {
                x0 = std::min(x0, p[0]);
                y0 = std::min(y0, p[1]);
                x1 = std::max(x1, p[0]);
                y1 = std::max(y1, p[1]);
            }
        }
        if (x0 > x1) {
            x0 = y0 = 0.0;
            x1 = layout.width;
            y1 = layout.height;
        }
        m_box = {x0, y0, x1, y1};
        update();
    }

protected:
    double scale() const {
        const double m = 12.0;
        return std::max(0.1, std::min((width() - 2 * m) / std::max(1.0, m_box[2] - m_box[0]),
                                      (height() - 2 * m) / std::max(1.0, m_box[3] - m_box[1])));
    }
    QPointF origin() const {
        const double s = scale();
        const double w = (m_box[2] - m_box[0]) * s, h = (m_box[3] - m_box[1]) * s;
        const double left = (width() - w) / 2.0, top = (height() - h) / 2.0;
        return {left - m_box[0] * s, top + m_box[3] * s};
    }
    // A point of the widget in mm from the block's corner.
    QPointF toBlock(const QPointF& at) const {
        const double s = scale();
        const QPointF o = origin();
        return {(at.x() - o.x()) / s - m_box[0], (o.y() - at.y()) / s - m_box[1]};
    }
    QRectF cellRect(const TitleCell& cell) const {
        const double s = scale();
        const QPointF o = origin();
        const double x = o.x() + (m_box[0] + cell.x) * s, y = o.y() - (m_box[1] + cell.y + cell.height) * s;
        return {x, y, cell.width * s, cell.height * s};
    }

    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.fillRect(rect(), Qt::white);
        painter.setRenderHint(QPainter::Antialiasing);
        DrawingWidget::paintSheet(painter, m_picture, scale(), origin(), 0, {}, {}, 0, 0,
                                  [](const DrawingItem& item) { return item.layer == "TITLE"; });
        if (m_chosen >= 0 && m_chosen < static_cast<int>(m_layout.cells.size())) {
            const QRectF r = cellRect(m_layout.cells[static_cast<std::size_t>(m_chosen)]);
            painter.fillRect(r, QColor(40, 120, 220, 50));
            painter.setPen(QPen(QColor(40, 120, 220), 2));
            painter.drawRect(r);
        }
    }

    void mousePressEvent(QMouseEvent* event) override {
        const QPointF at = toBlock(event->position());
        // The smallest box under the mouse, so boxes within boxes can be had.
        int best = -1;
        double area = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < m_layout.cells.size(); ++i) {
            const TitleCell& c = m_layout.cells[i];
            if (at.x() >= c.x && at.x() <= c.x + c.width && at.y() >= c.y && at.y() <= c.y + c.height &&
                c.width * c.height < area) {
                best = static_cast<int>(i);
                area = c.width * c.height;
            }
        }
        m_chosen = best;
        m_grab = at;
        if (best >= 0) {
            m_start = {m_layout.cells[static_cast<std::size_t>(best)].x, m_layout.cells[static_cast<std::size_t>(best)].y};
        }
        if (picked) {
            picked(best);
        }
        update();
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (!(event->buttons() & Qt::LeftButton) || m_chosen < 0 || !moved) {
            return;
        }
        const QPointF at = toBlock(event->position());
        const double x = std::round(m_start.x() + at.x() - m_grab.x()), y = std::round(m_start.y() + at.y() - m_grab.y());
        const TitleCell& c = m_layout.cells[static_cast<std::size_t>(m_chosen)];
        if (x != c.x || y != c.y) {
            moved(m_chosen, x, y);
        }
    }

private:
    ctrl3d::geom::SheetPicture m_picture;
    TitleLayout m_layout;
    std::array<double, 4> m_box{0, 0, 180, 36};
    int m_chosen = -1;
    QPointF m_grab, m_start;
};

TitleBlockDialog::TitleBlockDialog(const ctrl3d::core::Sheet& sheet, Draw draw, Caption caption, QWidget* parent)
    : QDialog(parent), m_sheet(sheet), m_draw(std::move(draw)), m_caption(std::move(caption)) {
    setWindowTitle(tr("Title Block Editor"));
    m_sheet.views.clear();
    m_sheet.annotations.clear();
    m_sheet.partsList = false;

    auto* layout = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel(tr("Start from:"), this));
    m_preset = new QComboBox(this);
    m_preset->addItem(tr("Choose a standard..."));
    for (const TitleLayout& preset : ctrl3d::core::titleLayoutPresets()) {
        m_preset->addItem(QString::fromStdString(preset.name));
    }
    top->addWidget(m_preset, 1);
    top->addSpacing(12);
    top->addWidget(new QLabel(tr("Name:"), this));
    m_name = new QLineEdit(this);
    top->addWidget(m_name, 1);
    top->addSpacing(12);
    top->addWidget(new QLabel(tr("Size:"), this));
    const auto size = [this](double maximum) {
        auto* spin = new QDoubleSpinBox(this);
        spin->setRange(10.0, maximum);
        spin->setDecimals(1);
        spin->setSuffix(QStringLiteral(" mm"));
        return spin;
    };
    m_width = size(400.0);
    m_height = size(200.0);
    top->addWidget(m_width);
    top->addWidget(new QLabel(QStringLiteral("×"), this));
    top->addWidget(m_height);
    layout->addLayout(top);

    m_preview = new TitleBlockPreview(this);
    layout->addWidget(m_preview, 2);

    m_cells = new QTableWidget(0, Columns, this);
    m_cells->setHorizontalHeaderLabels({tr("Shows"), tr("Caption"), tr("X"), tr("Y"), tr("Width"), tr("Height"),
                                        tr("Lettering"), tr("Centred")});
    m_cells->horizontalHeader()->setSectionResizeMode(Field, QHeaderView::Stretch);
    m_cells->horizontalHeader()->setSectionResizeMode(CaptionColumn, QHeaderView::Stretch);
    m_cells->verticalHeader()->setVisible(false);
    m_cells->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_cells->setSelectionMode(QAbstractItemView::SingleSelection);
    m_cells->setToolTip(tr("Places in mm from the lower left corner of the title block. Lettering 0: the standard's. "
                           "A caption \"-\" prints none."));
    layout->addWidget(m_cells, 3);

    auto* buttons = new QHBoxLayout;
    auto* add = new QPushButton(tr("Add Box"), this);
    auto* remove = new QPushButton(tr("Remove Box"), this);
    auto* logo = new QPushButton(tr("Logo..."), this);
    auto* noLogo = new QPushButton(tr("Remove Logo"), this);
    auto* open = new QPushButton(tr("Open Template..."), this);
    auto* save = new QPushButton(tr("Save Template..."), this);
    for (QPushButton* button : {add, remove, logo, noLogo, open, save}) {
        button->setAutoDefault(false);
        buttons->addWidget(button);
    }
    buttons->addStretch(1);
    layout->addLayout(buttons);

    m_default = new QCheckBox(tr("Use for new drawings"), this);
    layout->addWidget(m_default);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    layout->addWidget(box);
    connect(box, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, this, &QDialog::reject);

    connect(m_preset, &QComboBox::activated, this, [this](int index) {
        if (index <= 0) {
            return;
        }
        const auto presets = ctrl3d::core::titleLayoutPresets();
        showLayout(presets[static_cast<std::size_t>(index - 1)]);
        m_preset->setCurrentIndex(0);
    });
    connect(m_width, &QDoubleSpinBox::valueChanged, this, [this] { refresh(); });
    connect(m_height, &QDoubleSpinBox::valueChanged, this, [this] { refresh(); });
    connect(m_name, &QLineEdit::editingFinished, this, [this] { refresh(); });
    connect(m_cells, &QTableWidget::itemChanged, this, [this] { refresh(); });
    connect(m_cells, &QTableWidget::currentCellChanged, this, [this](int row) {
        if (!m_filling) {
            refresh();
        }
        (void)row;
    });
    connect(add, &QPushButton::clicked, this, [this] {
        TitleCell cell;
        cell.width = 30.0;
        cell.height = 9.0;
        // At the top left, where the standard layouts keep nothing over the block.
        cell.y = std::max(0.0, m_height->value() - cell.height);
        cell.field = "remark";
        addRow(cell);
        m_cells->selectRow(m_cells->rowCount() - 1);
        refresh();
    });
    connect(remove, &QPushButton::clicked, this, [this] {
        const int row = m_cells->currentRow();
        if (row >= 0) {
            m_cells->removeRow(row);
            refresh();
        }
    });
    connect(logo, &QPushButton::clicked, this, &TitleBlockDialog::loadLogo);
    connect(noLogo, &QPushButton::clicked, this, [this] {
        m_logoPng.clear();
        m_logoRgb.clear();
        m_logoWidth = m_logoHeight = 0;
        refresh();
    });
    connect(open, &QPushButton::clicked, this, &TitleBlockDialog::openTemplate);
    connect(save, &QPushButton::clicked, this, &TitleBlockDialog::saveTemplate);
    m_preview->picked = [this](int row) { choose(row); };
    m_preview->moved = [this](int row, double x, double y) {
        m_filling = true;
        static_cast<QDoubleSpinBox*>(m_cells->cellWidget(row, X))->setValue(x);
        static_cast<QDoubleSpinBox*>(m_cells->cellWidget(row, Y))->setValue(y);
        m_filling = false;
        refresh();
    };

    const TitleLayout own =
        sheet.titleBlock.layout.cells.empty() ? ctrl3d::core::defaultTitleLayout(sheet.standard) : sheet.titleBlock.layout;
    m_logoPng = sheet.titleBlock.layout.logoPng;
    m_logoRgb = sheet.titleBlock.layout.logoRgb;
    m_logoWidth = sheet.titleBlock.layout.logoWidth;
    m_logoHeight = sheet.titleBlock.layout.logoHeight;
    showLayout(own);
    resize(980, 640);
}

void TitleBlockDialog::showLayout(const TitleLayout& layout) {
    m_filling = true;
    m_name->setText(QString::fromStdString(layout.name));
    m_width->setValue(layout.width);
    m_height->setValue(layout.height);
    m_cells->setRowCount(0);
    for (const TitleCell& cell : layout.cells) {
        addRow(cell);
    }
    if (!layout.logoPng.empty()) {
        m_logoPng = layout.logoPng;
        m_logoRgb = layout.logoRgb;
        m_logoWidth = layout.logoWidth;
        m_logoHeight = layout.logoHeight;
    }
    m_filling = false;
    refresh();
}

void TitleBlockDialog::addRow(const TitleCell& cell) {
    const bool was = m_filling;
    m_filling = true;
    const int row = m_cells->rowCount();
    m_cells->insertRow(row);
    auto* field = new QComboBox(m_cells);
    field->setEditable(true);
    field->setInsertPolicy(QComboBox::NoInsert);
    const std::vector<std::pair<QString, QString>> keys{
        {m_caption("title"), "title"},           {m_caption("number"), "number"},
        {m_caption("revision"), "revision"},     {m_caption("material"), "material"},
        {m_caption("mass"), "mass"},             {m_caption("company"), "company"},
        {m_caption("drawnBy"), "drawnBy"},       {m_caption("checkedBy"), "checkedBy"},
        {m_caption("approvedBy"), "approvedBy"}, {m_caption("date"), "date"},
        {m_caption("tolerance"), "tolerance"},   {m_caption("surface"), "surface"},
        {tr("Scale"), "scale"},                  {tr("Format"), "format"},
        {tr("Sheet"), "sheet"},                  {tr("Projection symbol"), "projection"},
        {tr("Logo"), "logo"},                    {tr("(empty box)"), ""}};
    int found = -1;
    for (const auto& [text, key] : keys) {
        field->addItem(text, key);
        if (key.toStdString() == cell.field) {
            found = field->count() - 1;
        }
    }
    if (found >= 0) {
        field->setCurrentIndex(found);
    } else {
        field->setCurrentIndex(-1);
        field->setEditText(QString::fromStdString(cell.field));
    }
    field->setToolTip(tr("A field of the title block, or a name of one's own for a field filled in the panel."));
    m_cells->setCellWidget(row, Field, field);
    connect(field, &QComboBox::currentTextChanged, this, [this] { refresh(); });
    auto* caption = new QTableWidgetItem(QString::fromStdString(cell.caption));
    caption->setToolTip(tr("Empty: the field's own caption; \"-\": none."));
    m_cells->setItem(row, CaptionColumn, caption);
    const auto number = [this, row](int column, double value, double minimum, double maximum) {
        auto* spin = new QDoubleSpinBox(m_cells);
        spin->setRange(minimum, maximum);
        spin->setDecimals(1);
        spin->setSingleStep(column == Lettering ? 0.5 : 1.0);
        spin->setFrame(false);
        spin->setValue(value);
        m_cells->setCellWidget(row, column, spin);
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this] {
            if (!m_filling) {
                refresh();
            }
        });
    };
    number(X, cell.x, 0.0, 400.0);
    number(Y, cell.y, 0.0, 200.0);
    number(Width, cell.width, 1.0, 400.0);
    number(Height, cell.height, 1.0, 200.0);
    number(Lettering, cell.textHeight, 0.0, 20.0);
    auto* centred = new QTableWidgetItem;
    centred->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    centred->setCheckState(cell.centred ? Qt::Checked : Qt::Unchecked);
    m_cells->setItem(row, Centred, centred);
    m_filling = was;
}

TitleLayout TitleBlockDialog::layout() const {
    TitleLayout layout;
    layout.name = m_name->text().trimmed().toStdString();
    if (layout.name.empty()) {
        layout.name = tr("Own").toStdString();
    }
    layout.width = m_width->value();
    layout.height = m_height->value();
    for (int row = 0; row < m_cells->rowCount(); ++row) {
        TitleCell cell;
        const auto* field = static_cast<QComboBox*>(m_cells->cellWidget(row, Field));
        const int index = field->currentIndex();
        if (index >= 0 && field->itemText(index) == field->currentText()) {
            cell.field = field->itemData(index).toString().toStdString();
        } else {
            cell.field = field->currentText().trimmed().toStdString();
        }
        const auto value = [&](int column) { return static_cast<QDoubleSpinBox*>(m_cells->cellWidget(row, column))->value(); };
        cell.x = value(X);
        cell.y = value(Y);
        cell.width = value(Width);
        cell.height = value(Height);
        cell.textHeight = value(Lettering);
        cell.caption = m_cells->item(row, CaptionColumn) ? m_cells->item(row, CaptionColumn)->text().toStdString() : std::string();
        cell.centred = m_cells->item(row, Centred) && m_cells->item(row, Centred)->checkState() == Qt::Checked;
        layout.cells.push_back(std::move(cell));
    }
    layout.logoPng = m_logoPng;
    layout.logoRgb = m_logoRgb;
    layout.logoWidth = m_logoWidth;
    layout.logoHeight = m_logoHeight;
    return layout;
}

bool TitleBlockDialog::forNewDrawings() const { return m_default->isChecked(); }

void TitleBlockDialog::refresh() {
    if (m_filling || !m_draw) {
        return;
    }
    ctrl3d::core::Drawing drawing;
    drawing.sheets = {m_sheet};
    drawing.sheets.front().titleBlock.layout = layout();
    m_preview->show(m_draw(drawing), drawing.sheets.front().titleBlock.layout, m_cells->currentRow());
}

void TitleBlockDialog::choose(int row) {
    if (row >= 0) {
        m_cells->selectRow(row);
        m_cells->scrollToItem(m_cells->item(row, CaptionColumn));
    } else {
        m_cells->clearSelection();
        m_cells->setCurrentCell(-1, -1);
    }
}

void TitleBlockDialog::loadLogo() {
    const QString path = QFileDialog::getOpenFileName(this, tr("Logo"), QString(), tr("Pictures (*.png *.jpg *.jpeg *.bmp *.svg)"));
    if (path.isEmpty()) {
        return;
    }
    QImage image(path);
    if (image.isNull()) {
        QMessageBox::warning(this, tr("Logo"), tr("The picture could not be read."));
        return;
    }
    // Small enough to keep in the drawing file, sharp enough to print.
    if (image.width() > 600 || image.height() > 300) {
        image = image.scaled(600, 300, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    }
    // Transparent parts on white paper.
    QImage flat(image.size(), QImage::Format_RGB888);
    flat.fill(Qt::white);
    {
        QPainter painter(&flat);
        painter.drawImage(0, 0, image);
    }
    QByteArray png;
    QBuffer buffer(&png);
    buffer.open(QIODevice::WriteOnly);
    flat.save(&buffer, "PNG");
    QByteArray rgb;
    rgb.reserve(flat.width() * flat.height() * 3);
    for (int y = 0; y < flat.height(); ++y) {
        rgb.append(reinterpret_cast<const char*>(flat.constScanLine(y)), flat.width() * 3);
    }
    m_logoPng = png.toBase64().toStdString();
    m_logoRgb = rgb.toBase64().toStdString();
    m_logoWidth = flat.width();
    m_logoHeight = flat.height();
    // A box for it, when there is none yet.
    bool boxed = false;
    for (const TitleCell& cell : layout().cells) {
        boxed = boxed || cell.field == "logo";
    }
    if (!boxed) {
        QMessageBox::information(this, tr("Logo"), tr("Choose \"Logo\" for one of the boxes to show it."));
    }
    refresh();
}

void TitleBlockDialog::openTemplate() {
    const QString path = QFileDialog::getOpenFileName(this, tr("Open Template"), QString(), tr("Title blocks (*.ctrl3dtitle)"));
    if (path.isEmpty()) {
        return;
    }
    QFile file(path);
    TitleLayout read;
    std::string error;
    if (!file.open(QIODevice::ReadOnly) ||
        !ctrl3d::io::titleLayoutFromJson(file.readAll().toStdString(), read, error)) {
        QMessageBox::warning(this, tr("Open Template"),
                             tr("The template could not be read:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    m_logoPng.clear();
    m_logoRgb.clear();
    m_logoWidth = m_logoHeight = 0;
    showLayout(read);
}

void TitleBlockDialog::saveTemplate() {
    QString path = QFileDialog::getSaveFileName(this, tr("Save Template"), m_name->text() + QStringLiteral(".ctrl3dtitle"),
                                                tr("Title blocks (*.ctrl3dtitle)"));
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QStringLiteral(".ctrl3dtitle"))) {
        path += QStringLiteral(".ctrl3dtitle");
    }
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate) ||
        file.write(QByteArray::fromStdString(ctrl3d::io::titleLayoutToJson(layout()))) < 0) {
        QMessageBox::warning(this, tr("Save Template"), tr("The template could not be saved."));
    }
}
