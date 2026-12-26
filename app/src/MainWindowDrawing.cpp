// The drawing window: a drawing document shown in DrawingWidget instead of the 3D view, its
// sheets and views in the tree, their properties in the panel and the Drawing tab of the ribbon.
#include "MainWindow.h"

#include "ctrl3d/core/Gear.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <set>

#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDate>
#include <QDialog>
#include <QDir>
#include <QStandardPaths>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QSpinBox>
#include <QHeaderView>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMessageBox>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPrintDialog>
#include <QPrinter>
#include <QPushButton>
#include <QRegularExpression>
#include <QStackedWidget>
#include <QStatusBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QSplitter>
#include <QToolBar>
#include <QTreeWidget>

#include "DrawingWidget.h"
#include "Icons.h"
#include "TitleBlockDialog.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/DxfImport.h"
#include "ctrl3d/io/DocumentFile.h"

namespace {
// "A B", "A,B,C(M)" or "A|B": the datums of a geometric tolerance, at most three.
std::vector<std::string> splitDatums(const std::string& text) {
    std::vector<std::string> out;
    std::string word;
    const auto flush = [&] {
        if (!word.empty() && out.size() < 3) {
            out.push_back(word);
        }
        word.clear();
    };
    for (const char c : text) {
        if (c == ' ' || c == ',' || c == '|' || c == ';') {
            flush();
        } else {
            word += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        }
    }
    flush();
    return out;
}
}  // namespace

using ctrl3d::core::Document;
using ctrl3d::core::DocumentType;
using ctrl3d::core::Drawing;
using ctrl3d::core::DrawingStandard;
using ctrl3d::core::DrawingView;
using ctrl3d::core::Projection;
using ctrl3d::core::Sheet;
using ctrl3d::core::SheetFormat;
using ctrl3d::core::ViewId;
using ctrl3d::core::ViewSide;

namespace {

constexpr int kSheetRole = Qt::UserRole + 1;
constexpr int kAnnotationRole = Qt::UserRole + 2;

const std::vector<const char*>& orientationNames() {
    static const std::vector<const char*> names{"front", "back", "top", "bottom", "left", "right",
                                                "isometric", "dimetric", "trimetric"};
    return names;
}

QString orientationText(const std::string& name) {
    if (name == "front") return MainWindow::tr("Front");
    if (name == "back") return MainWindow::tr("Back");
    if (name == "top") return MainWindow::tr("Top");
    if (name == "bottom") return MainWindow::tr("Bottom");
    if (name == "left") return MainWindow::tr("Left");
    if (name == "right") return MainWindow::tr("Right");
    if (name == "isometric") return MainWindow::tr("Isometric");
    if (name == "dimetric") return MainWindow::tr("Dimetric");
    if (name == "trimetric") return MainWindow::tr("Trimetric");
    return MainWindow::tr("Custom");
}

QString standardText(DrawingStandard standard) {
    switch (standard) {
        case DrawingStandard::ISO: return QStringLiteral("ISO");
        case DrawingStandard::ASME: return QStringLiteral("ASME");
        case DrawingStandard::DIN: return QStringLiteral("DIN");
        case DrawingStandard::STN: return QStringLiteral("STN / ČSN");
        case DrawingStandard::JIS: return QStringLiteral("JIS");
    }
    return {};
}

// The fields of the title block in the order the panel lists them.
const std::vector<const char*>& titleKeys() {
    static const std::vector<const char*> keys{"title", "number", "revision", "material", "mass", "company",
                                               "drawnBy", "checkedBy", "approvedBy", "date", "tolerance",
                                               "surface"};
    return keys;
}

QString titleCaption(const std::string& key) {
    if (key == "title") return MainWindow::tr("Title");
    if (key == "number") return MainWindow::tr("Drawing number");
    if (key == "revision") return MainWindow::tr("Revision");
    if (key == "material") return MainWindow::tr("Material");
    if (key == "mass") return MainWindow::tr("Mass");
    if (key == "company") return MainWindow::tr("Company");
    if (key == "drawnBy") return MainWindow::tr("Drawn by");
    if (key == "checkedBy") return MainWindow::tr("Checked by");
    if (key == "approvedBy") return MainWindow::tr("Approved by");
    if (key == "date") return MainWindow::tr("Date");
    if (key == "tolerance") return MainWindow::tr("General tolerances");
    if (key == "surface") return MainWindow::tr("Surface finish");
    return QString::fromStdString(key);
}

// The captions printed in the title block, in the language of the window; the scale, the
// projection, the format and the sheet number get theirs too.
std::map<std::string, std::string> titleCaptions() {
    std::map<std::string, std::string> captions;
    for (const char* key : titleKeys()) {
        captions[key] = titleCaption(key).toStdString();
    }
    captions["scale"] = MainWindow::tr("Scale").toStdString();
    captions["item"] = MainWindow::tr("Item").toStdString();
    captions["quantity"] = MainWindow::tr("Qty").toStdString();
    captions["partName"] = MainWindow::tr("Name").toStdString();
    captions["file"] = MainWindow::tr("Drawing number / file").toStdString();
    captions["bendNumber"] = MainWindow::tr("No.").toStdString();
    captions["bendDirection"] = MainWindow::tr("Direction").toStdString();
    captions["bendAngle"] = MainWindow::tr("Angle").toStdString();
    captions["bendRadius"] = MainWindow::tr("Radius").toStdString();
    captions["bendUp"] = MainWindow::tr("UP").toStdString();
    captions["bendDown"] = MainWindow::tr("DOWN").toStdString();
    captions["holeTag"] = MainWindow::tr("Hole").toStdString();
    captions["holeX"] = "X";
    captions["holeY"] = "Y";
    captions["holeSize"] = MainWindow::tr("Size").toStdString();
    captions["projection"] = MainWindow::tr("Projection").toStdString();
    captions["format"] = MainWindow::tr("Format").toStdString();
    captions["sheet"] = MainWindow::tr("Sheet").toStdString();
    captions["revLetter"] = MainWindow::tr("Rev.").toStdString();
    captions["revDescription"] = MainWindow::tr("Description").toStdString();
    captions["revDate"] = MainWindow::tr("Date").toStdString();
    captions["revBy"] = MainWindow::tr("Approved").toStdString();
    captions["fitSize"] = MainWindow::tr("Size").toStdString();
    captions["fitClass"] = MainWindow::tr("Fit").toStdString();
    captions["fitUpper"] = MainWindow::tr("Upper dev.").toStdString();
    captions["fitLower"] = MainWindow::tr("Lower dev.").toStdString();
    return captions;
}

// Views laid out by the standard layout carry English names: given the window's language here.
void nameViews(Sheet& sheet) {
    for (DrawingView& view : sheet.views) {
        std::string lower = view.name;
        std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
        if (std::find_if(orientationNames().begin(), orientationNames().end(),
                         [&](const char* name) { return lower == name; }) != orientationNames().end()) {
            view.name = orientationText(lower).toStdString();
        }
    }
}

QComboBox* scaleCombo(double numerator, double denominator, bool sheetScale, QWidget* parent) {
    auto* combo = new QComboBox(parent);
    if (sheetScale) {
        combo->addItem(MainWindow::tr("As the sheet"), QVariant());
    }
    int current = -1;
    for (const auto& scale : ctrl3d::core::standardScales()) {
        combo->addItem(QString::fromStdString(ctrl3d::core::scaleText(scale[0], scale[1])),
                       QVariant(QList<QVariant>{scale[0], scale[1]}));
        if (std::abs(scale[0] / scale[1] - numerator / denominator) < 1e-9) {
            current = combo->count() - 1;
        }
    }
    if (current < 0 && numerator > 0.0) {
        // A scale of its own: listed as it is.
        combo->addItem(QString::fromStdString(ctrl3d::core::scaleText(numerator, denominator)),
                       QVariant(QList<QVariant>{numerator, denominator}));
        current = combo->count() - 1;
    }
    combo->setCurrentIndex(sheetScale && numerator <= 0.0 ? 0 : std::max(0, current));
    return combo;
}

QDoubleSpinBox* millimetres(double value, double low, double high, QWidget* parent) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(low, high);
    spin->setDecimals(1);
    spin->setSuffix(QStringLiteral(" mm"));
    spin->setValue(value);
    spin->setKeyboardTracking(false);
    return spin;
}

}  // namespace

// ---------------------------------------------------------------------------
// Building

void MainWindow::connectDrawingWidget() {
    connect(m_drawingWidget, &DrawingWidget::viewSelected, this, [this](ViewId id) {
        m_drawingView = id;
        refreshDrawingTree();
        drawingProperties();
    });
    connect(m_drawingWidget, &DrawingWidget::viewMoved, this, [this](ViewId id, ctrl3d::core::Point2 position) {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(id)) {
            view->position = position;
            commitDrawing(std::move(drawing), tr("Move view"));
        }
    });
    connect(m_drawingWidget, &DrawingWidget::viewOffsetChanged, this, [this](ViewId id, double offset) {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(id)) {
            view->offset = offset;
            commitDrawing(std::move(drawing), tr("Move view"));
        }
    });
    connect(m_drawingWidget, &DrawingWidget::placed, this,
            [this](ctrl3d::core::Point2 middle, ViewSide side, double offset) {
                if (!m_pendingView.active) {
                    return;
                }
                m_pendingView.active = false;
                m_drawingWidget->stopPlacing();
                Drawing drawing = m_document.drawing();
                if (m_pendingView.sheet >= static_cast<int>(drawing.sheets.size())) {
                    return;
                }
                DrawingView view = m_pendingView.view;
                view.id = drawing.nextViewId++;
                if (view.projected()) {
                    view.side = side;
                    view.offset = offset;
                } else {
                    view.position = middle;
                }
                drawing.sheets[static_cast<std::size_t>(m_pendingView.sheet)].views.push_back(view);
                m_drawingView = view.id;
                const QString name = view.kind == ctrl3d::core::ViewKind::Auxiliary ? tr("Auxiliary View")
                                     : view.kind == ctrl3d::core::ViewKind::Section ? tr("Section view")
                                     : view.kind == ctrl3d::core::ViewKind::Detail ? tr("Detail view")
                                     : view.kind == ctrl3d::core::ViewKind::Flat   ? tr("Flat pattern view")
                                     : view.projected()                           ? tr("Projected view")
                                                                                  : tr("Model view");
                commitDrawing(std::move(drawing), name);
                statusBar()->clearMessage();
            });
    connect(m_drawingWidget, &DrawingWidget::placingCancelled, this, [this] {
        m_pendingView.active = false;
        statusBar()->clearMessage();
    });
    connect(m_drawingWidget, &DrawingWidget::contextMenuRequested, this, &MainWindow::showDrawingMenu);
    connect(m_drawingWidget, &DrawingWidget::viewDoubleClicked, this, &MainWindow::openViewModel);
    connect(m_drawingWidget, &DrawingWidget::deleteRequested, this, &MainWindow::removeDrawingView);
    connect(m_drawingWidget, &DrawingWidget::sheetChosen, this, [this](int index) {
        if (index != m_sheet) {
            m_sheet = index;
            m_drawingView = 0;
            refreshDrawing();
            refreshDrawingTree();
            drawingProperties();
        }
    });
    connect(m_drawingWidget, &DrawingWidget::addSheetRequested, this, &MainWindow::addSheet);
    connect(m_drawingWidget, &DrawingWidget::sectionRequested, this,
            [this](ViewId parent, ctrl3d::core::Point2 a, ctrl3d::core::Point2 b, bool flip) {
                DrawingView view;
                view.kind = ctrl3d::core::ViewKind::Section;
                view.parent = parent;
                view.cut = {a, b};
                view.flip = flip;
                view.letter = ctrl3d::core::nextViewLetter(m_document.drawing());
                view.name = tr("Section %1–%1").arg(QString::fromStdString(view.letter)).toStdString();
                placeNewView(view);
            });
    connect(m_drawingWidget, &DrawingWidget::sectionPathRequested, this,
            [this](ViewId parent, std::vector<ctrl3d::core::Point2> points, bool flip, bool half, bool aligned) {
                if (points.size() < 2) {
                    return;
                }
                DrawingView view;
                view.kind = ctrl3d::core::ViewKind::Section;
                view.parent = parent;
                view.cut = {points.front(), points.back()};
                view.jogs.assign(points.begin() + 1, points.end() - 1);
                view.flip = flip;
                view.half = half;
                view.aligned = aligned;
                view.letter = ctrl3d::core::nextViewLetter(m_document.drawing());
                view.name = (half ? tr("Half Section %1–%1") : aligned ? tr("Aligned Section %1–%1") : tr("Offset Section %1–%1"))
                                .arg(QString::fromStdString(view.letter))
                                .toStdString();
                placeNewView(view);
            });
    connect(m_drawingWidget, &DrawingWidget::auxiliaryRequested, this,
            [this](ViewId parent, ctrl3d::core::Point2 a, ctrl3d::core::Point2 b, bool flip) {
                DrawingView view;
                view.kind = ctrl3d::core::ViewKind::Auxiliary;
                view.parent = parent;
                view.cut = {a, b};
                view.flip = flip;
                view.letter = ctrl3d::core::nextViewLetter(m_document.drawing());
                view.name = tr("View %1").arg(QString::fromStdString(view.letter)).toStdString();
                placeNewView(view);
            });
    connect(m_drawingWidget, &DrawingWidget::breakRequested, this, [this](ViewId id, bool alongY, double from, double to) {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(id)) {
            view->breaks.push_back({alongY, from, to});
            m_drawingView = id;
            commitDrawing(std::move(drawing), tr("Break view"));
        }
    });
    connect(m_drawingWidget, &DrawingWidget::brokenOutRequested, this, [this](ViewId id, std::vector<ctrl3d::core::Point2> outline) {
        Drawing drawing = m_document.drawing();
        DrawingView* view = drawing.findView(id);
        if (view == nullptr) {
            return;
        }
        if (view->kind != ctrl3d::core::ViewKind::Model && view->kind != ctrl3d::core::ViewKind::Auxiliary) {
            statusBar()->showMessage(tr("A broken-out section goes on a model view, not a section or a detail."), 5000);
            return;
        }
        bool ok = false;
        const double depth = QInputDialog::getDouble(this, tr("Broken-out Section"),
                                                     tr("Depth from the front of the model (mm):"), m_lastBrokenOutDepth, 0.01,
                                                     100000.0, 2, &ok);
        if (!ok) {
            return;
        }
        m_lastBrokenOutDepth = depth;
        view->brokenOuts.push_back({std::move(outline), depth});
        m_drawingView = id;
        commitDrawing(std::move(drawing), tr("Broken-out section"));
    });
    connect(m_drawingWidget, &DrawingWidget::cropRequested, this, [this](ViewId id, std::vector<ctrl3d::core::Point2> outline) {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(id)) {
            view->crop = std::move(outline);
            m_drawingView = id;
            commitDrawing(std::move(drawing), tr("Crop view"));
        }
    });
    connect(m_drawingWidget, &DrawingWidget::weldBeadRequested, this,
            [this](ViewId id, std::vector<ctrl3d::core::Point2> path, bool section) {
                Drawing drawing = m_document.drawing();
                const auto sheet = drawing.sheetOf(id);
                if (!sheet) {
                    return;
                }
                ctrl3d::core::Annotation bead;
                bead.kind = ctrl3d::core::AnnotationKind::WeldBead;
                bead.view = id;
                bead.points = std::move(path);
                bead.place = bead.points.front();
                bead.weldSection = section;
                bead.upper = m_lastWeldWidth;
                bead.id = drawing.nextAnnotationId++;
                drawing.sheets[*sheet].annotations.push_back(bead);
                commitDrawing(std::move(drawing), tr("Weld bead"));
            });
    connect(m_drawingWidget, &DrawingWidget::sketchRequested, this,
            [this](ctrl3d::core::SketchShape shape, ViewId view, std::vector<ctrl3d::core::Point2> points, bool closed) {
                using ctrl3d::core::SketchShape;
                Drawing drawing = m_document.drawing();
                if (points.empty() || static_cast<std::size_t>(m_sheet) >= drawing.sheets.size()) {
                    return;
                }
                // On a view: in its plane, moving with it.
                const auto frame = m_drawingWidget->picture().frames.find(view);
                if (view == 0 || drawing.sheetOf(view) != static_cast<std::size_t>(m_sheet) ||
                    frame == m_drawingWidget->picture().frames.end()) {
                    view = 0;
                }
                const auto plane = [&](const ctrl3d::core::Point2& p) {
                    return view == 0 ? p : frame->second.fromPaper(p.x, p.y);
                };
                const double scale = view == 0 ? 1.0 : frame->second.scale;
                ctrl3d::core::Annotation made;
                made.kind = ctrl3d::core::AnnotationKind::Sketch;
                made.view = view;
                made.shape = shape;
                made.line = m_lastSketchLine;
                made.closed = closed;
                switch (shape) {
                    case SketchShape::Line:
                    case SketchShape::Polyline:
                    case SketchShape::Rectangle:
                        for (const auto& p : points) {
                            made.points.push_back(plane(p));
                        }
                        if (std::hypot(points.back().x - points.front().x, points.back().y - points.front().y) < 1e-6 && !closed) {
                            return;  // nothing drawn
                        }
                        made.place = made.points.front();
                        break;
                    case SketchShape::Circle:
                    case SketchShape::Arc: {
                        if (points.size() < 2) {
                            return;
                        }
                        made.centre = plane(points[0]);
                        made.place = made.centre;
                        const double r = std::hypot(points[1].x - points[0].x, points[1].y - points[0].y);
                        if (r < 1e-6) {
                            return;
                        }
                        made.radius = r / scale;
                        if (shape == SketchShape::Arc && points.size() >= 3) {
                            made.upper = std::atan2(points[1].y - points[0].y, points[1].x - points[0].x) * 180.0 / 3.14159265358979323846;
                            made.lower = std::atan2(points[2].y - points[0].y, points[2].x - points[0].x) * 180.0 / 3.14159265358979323846;
                        }
                        break;
                    }
                    case SketchShape::Text: {
                        bool ok = false;
                        const QString text = QInputDialog::getMultiLineText(this, tr("Text"), tr("Text (properties: $PRP:\"Name\"):"),
                                                                            QString(), &ok);
                        if (!ok || text.trimmed().isEmpty()) {
                            return;
                        }
                        made.text = text.toStdString();
                        made.place = plane(points[0]);
                        made.line = ctrl3d::core::PaperLine::Thin;
                        break;
                    }
                }
                made.id = drawing.nextAnnotationId++;
                drawing.sheets[static_cast<std::size_t>(m_sheet)].annotations.push_back(made);
                commitDrawing(std::move(drawing), tr("Draw"));
            });
    connect(m_drawingWidget, &DrawingWidget::hideCentreRequested, this, [this](ViewId id, ctrl3d::core::Point2 middle) {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(id)) {
            view->hiddenCentres.push_back(middle);
            commitDrawing(std::move(drawing), tr("Hide centre"));
        }
    });
    connect(m_drawingWidget, &DrawingWidget::detailRequested, this,
            [this](ViewId parent, ctrl3d::core::Point2 centre, double radius) {
                DrawingView view;
                view.kind = ctrl3d::core::ViewKind::Detail;
                view.parent = parent;
                view.detailCentre = centre;
                view.detailRadius = radius;
                view.letter = ctrl3d::core::nextViewLetter(m_document.drawing());
                view.name = tr("Detail %1").arg(QString::fromStdString(view.letter)).toStdString();
                placeNewView(view);
            });
    connect(m_drawingWidget, &DrawingWidget::annotationPlaced, this, [this](const ctrl3d::core::Annotation& placed) {
        Drawing drawing = m_document.drawing();
        const auto sheet = drawing.sheetOf(placed.view);
        if (!sheet) {
            return;
        }
        ctrl3d::core::Annotation annotation = placed;
        annotation.id = drawing.nextAnnotationId++;
        drawing.sheets[*sheet].annotations.push_back(annotation);
        m_drawingAnnotation = annotation.id;
        m_drawingView = 0;
        commitDrawing(std::move(drawing), tr("Dimension"));
    });
    connect(m_drawingWidget, &DrawingWidget::annotationsPlaced, this,
            [this](const std::vector<ctrl3d::core::Annotation>& placed, const QString& name) {
                if (placed.empty()) {
                    return;
                }
                Drawing drawing = m_document.drawing();
                const auto sheet = drawing.sheetOf(placed.front().view);
                if (!sheet) {
                    return;
                }
                for (ctrl3d::core::Annotation annotation : placed) {
                    annotation.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(annotation);
                    m_drawingAnnotation = annotation.id;
                }
                m_drawingView = 0;
                commitDrawing(std::move(drawing), name);
            });
    connect(m_drawingWidget, &DrawingWidget::symbolRequested, this,
            [this](DrawingWidget::Tool tool, ViewId view, bool leader, ctrl3d::core::Point2 at, ctrl3d::core::Point2 place) {
                Drawing drawing = m_document.drawing();
                const auto sheet = drawing.sheetOf(view);
                if (!sheet) {
                    return;
                }
                ctrl3d::core::Annotation symbol;
                symbol.view = view;
                symbol.place = place;
                if (leader) {
                    symbol.points = {at};
                }
                QString name;
                if (tool == DrawingWidget::Tool::HoleCallout) {
                    if (!m_drawingBuilder) {
                        refreshDrawingBuilder();
                    }
                    auto note = m_drawingBuilder->holeCalloutNote(drawing, view, {at.x, at.y}, place);
                    if (!note) {
                        statusBar()->showMessage(tr("There is no hole seen end on there."), 4000);
                        return;
                    }
                    note->id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(*note);
                    m_drawingAnnotation = note->id;
                    commitDrawing(std::move(drawing), tr("Hole callout"));
                    return;
                }
                if (tool == DrawingWidget::Tool::HoleTable) {
                    symbol.kind = ctrl3d::core::AnnotationKind::HoleTable;
                    name = tr("Hole table");
                } else if (tool == DrawingWidget::Tool::Balloon) {
                    symbol.kind = ctrl3d::core::AnnotationKind::Balloon;
                    symbol.text = std::to_string(ctrl3d::core::nextBalloonNumber(drawing.sheets[*sheet]));
                    name = tr("Balloon");
                } else if (tool == DrawingWidget::Tool::Datum) {
                    bool ok = false;
                    const QString letter = QInputDialog::getText(this, tr("Datum"), tr("Letter of the datum:"), QLineEdit::Normal,
                                                                 QString::fromStdString(ctrl3d::core::nextDatumLetter(drawing.sheets[*sheet])),
                                                                 &ok);
                    if (!ok || letter.trimmed().isEmpty()) {
                        return;
                    }
                    symbol.kind = ctrl3d::core::AnnotationKind::Datum;
                    symbol.text = letter.trimmed().toUpper().toStdString();
                    name = tr("Datum");
                } else if (tool == DrawingWidget::Tool::RevisionMark) {
                    const auto& revisions = drawing.sheets[*sheet].revisions;
                    bool ok = false;
                    const QString letter = QInputDialog::getText(
                        this, tr("Revision Mark"), tr("Revision:"), QLineEdit::Normal,
                        QString::fromStdString(revisions.empty() ? std::string("A") : revisions.back().letter), &ok);
                    if (!ok || letter.trimmed().isEmpty()) {
                        return;
                    }
                    symbol.kind = ctrl3d::core::AnnotationKind::RevisionMark;
                    symbol.text = letter.trimmed().toUpper().toStdString();
                    name = tr("Revision mark");
                } else if (tool == DrawingWidget::Tool::Weld) {
                    symbol.kind = ctrl3d::core::AnnotationKind::Weld;
                    if (m_lastWeld.weldArrow.kind == ctrl3d::core::WeldKind::None &&
                        m_lastWeld.weldOther.kind == ctrl3d::core::WeldKind::None) {
                        m_lastWeld.weldArrow.kind = ctrl3d::core::WeldKind::Fillet;
                        m_lastWeld.weldArrow.size = "a5";
                    }
                    symbol.weldArrow = m_lastWeld.weldArrow;
                    symbol.weldOther = m_lastWeld.weldOther;
                    symbol.allAround = m_lastWeld.allAround;
                    symbol.fieldWeld = m_lastWeld.fieldWeld;
                    symbol.text = m_lastWeld.text;
                    if (!askWeld(symbol)) {
                        return;
                    }
                    m_lastWeld = symbol;
                    name = tr("Welding symbol");
                } else if (tool == DrawingWidget::Tool::Geometric) {
                    symbol.kind = ctrl3d::core::AnnotationKind::Geometric;
                    symbol.characteristic = m_lastGeometric.characteristic;
                    symbol.upper = m_lastGeometric.upper;
                    symbol.zoneDiameter = m_lastGeometric.zoneDiameter;
                    symbol.modifier = m_lastGeometric.modifier;
                    symbol.datums = m_lastGeometric.datums;
                    if (!askGeometricTolerance(symbol)) {
                        return;
                    }
                    m_lastGeometric = symbol;
                    name = tr("Geometric tolerance");
                } else if (tool == DrawingWidget::Tool::Surface) {
                    bool ok = false;
                    const QString text = QInputDialog::getText(this, tr("Surface Finish"), tr("Requirement (e.g. Ra 3,2):"),
                                                               QLineEdit::Normal, m_lastSurface, &ok);
                    if (!ok) {
                        return;
                    }
                    m_lastSurface = text.trimmed();
                    symbol.kind = ctrl3d::core::AnnotationKind::Surface;
                    symbol.text = m_lastSurface.toStdString();
                    name = tr("Surface finish");
                } else {
                    bool ok = false;
                    const QString text = QInputDialog::getMultiLineText(this, tr("Note"), tr("Text of the note:"), QString(), &ok);
                    if (!ok || text.trimmed().isEmpty()) {
                        return;
                    }
                    symbol.kind = ctrl3d::core::AnnotationKind::Note;
                    symbol.text = text.trimmed().toStdString();
                    name = tr("Note");
                }
                symbol.id = drawing.nextAnnotationId++;
                drawing.sheets[*sheet].annotations.push_back(symbol);
                m_drawingAnnotation = symbol.id;
                commitDrawing(std::move(drawing), name);
            });
    connect(m_drawingWidget, &DrawingWidget::annotationSelected, this, [this](ctrl3d::core::AnnotationId id) {
        m_drawingAnnotation = id;
        if (id != 0) {
            m_drawingView = 0;
        }
        refreshDrawingTree();
        drawingProperties();
    });
    connect(m_drawingWidget, &DrawingWidget::annotationMoved, this,
            [this](ctrl3d::core::AnnotationId id, ctrl3d::core::Point2 place) {
                Drawing drawing = m_document.drawing();
                if (ctrl3d::core::Annotation* annotation = drawing.findAnnotation(id)) {
                    annotation->place = place;
                    m_drawingAnnotation = id;
                    commitDrawing(std::move(drawing), tr("Move dimension"));
                }
            });
    connect(m_drawingWidget, &DrawingWidget::annotationDeleteRequested, this, &MainWindow::removeAnnotation);
    connect(m_drawingWidget, &DrawingWidget::annotationDoubleClicked, this, [this](ctrl3d::core::AnnotationId id) {
        m_drawingAnnotation = id;
        drawingProperties();
        // The text field first, to write over the value.
        if (QWidget* field = m_properties->parentWidget()->findChild<QWidget*>(QStringLiteral("annotationText"))) {
            field->setFocus();
        }
    });
    connect(m_drawingWidget, &DrawingWidget::toolFinished, this, [this] {
        for (QAction* action : {m_drawingDimensionAction, m_drawingNoteAction, m_drawingSurfaceAction, m_drawingBalloonAction,
                                m_drawingSectionAction, m_drawingDetailAction, m_drawingAuxiliaryAction, m_drawingBreakAction,
                                m_drawingHoleTableAction, m_drawingOffsetSectionAction, m_drawingHalfSectionAction,
                                m_drawingGeometricAction, m_drawingDatumAction, m_drawingAlignedSectionAction,
                                m_drawingWeldAction, m_drawingRevisionMarkAction, m_drawingHoleCalloutAction,
                                m_drawingChamferAction, m_drawingBrokenOutAction, m_drawingCentreLineAction,
                                m_drawingHideCentreAction, m_drawingCropAction, m_drawingBaselineAction, m_drawingChainAction, m_drawingOrdinateAction}) {
            const QSignalBlocker block(action);
            action->setChecked(false);
        }
        statusBar()->clearMessage();
    });
    connect(m_drawingWidget, &DrawingWidget::hint, this, [this](const QString& text) { statusBar()->showMessage(text); });
    connect(m_drawingWidget, &DrawingWidget::cursorMoved, this, [this](double x, double y) {
        statusBar()->showMessage(tr("x %1 mm   y %2 mm").arg(x, 0, 'f', 1).arg(y, 0, 'f', 1), 2000);
    });
}

void MainWindow::openFiles(const QStringList& paths) {
    for (const QString& path : paths) {
        if (!path.startsWith(QLatin1Char('-')) && QFileInfo::exists(path)) {
            openFile(path);
        }
    }
}

void MainWindow::buildDrawingTab() {
    QToolBar* bar = addRibbonTab(tr("Drawing"));
    m_drawingTab = m_ribbon->count() - 1;
    const auto group = [&](QAction* main, std::vector<QAction*> others) {
        auto* menu = new QMenu(this);
        menu->addAction(main);
        for (QAction* other : others) {
            menu->addAction(other);
        }
        auto* button = new QToolButton(bar);
        button->setDefaultAction(main);
        button->setMenu(menu);
        button->setPopupMode(QToolButton::MenuButtonPopup);
        button->setToolButtonStyle(bar->toolButtonStyle());
        button->setIconSize(bar->iconSize());
        bar->addWidget(button);
    };

    QAction* make = makeAction("drawing-new", "drawing", tr("New Drawing"),
                               tr("A drawing of the open part or assembly: its standard views on a sheet with a "
                                  "frame and a title block"));
    connect(make, &QAction::triggered, this, &MainWindow::newDrawing);
    bar->addAction(make);
    bar->addSeparator();

    QAction* standard = makeAction("drawing-standard-views", "standard-views", tr("Standard Views"),
                                   tr("The front, top and side views of a model and an isometric one, at a scale "
                                      "that fits the sheet"));
    connect(standard, &QAction::triggered, this, &MainWindow::addStandardViews);
    QAction* arrange = makeAction("drawing-arrange-views", "layout-grid", tr("Arrange Views"),
                                  tr("Lays the sheet's views out anew beside the title block, at the largest standard "
                                     "scale at which all fit"));
    connect(arrange, &QAction::triggered, this, [this] {
        if (!isDrawing()) {
            return;
        }
        Drawing drawing = m_document.drawing();
        if (ctrl3d::geom::arrangeViews(*m_drawingBuilder, drawing, static_cast<std::size_t>(m_sheet))) {
            commitDrawing(std::move(drawing), tr("Arrange views"));
        }
    });
    group(standard, {arrange});

    QAction* model = makeAction("drawing-model-view", "model-view", tr("Model View"),
                                tr("A view of a part, an assembly or a STEP file from a direction you choose"));
    connect(model, &QAction::triggered, this, &MainWindow::addModelView);
    bar->addAction(model);

    QAction* projected = makeAction("drawing-projected-view", "projected-view", tr("Projected View"),
                                    tr("A view seen from beside the chosen one and kept in line with it"));
    connect(projected, &QAction::triggered, this, [this] { addProjectedView(); });
    bar->addAction(projected);
    m_drawingSectionAction = makeAction("drawing-section-view", "section-view", tr("Section View"),
                                        tr("A section along a line drawn on a view: what lies behind the cut, the cut "
                                           "faces hatched"));
    m_drawingSectionAction->setCheckable(true);
    m_drawingOffsetSectionAction = makeAction("drawing-offset-section", "offset-section", tr("Offset Section"),
                                              tr("A section along a line that steps through points clicked on a view: "
                                                 "several holes in one section"));
    m_drawingOffsetSectionAction->setCheckable(true);
    m_drawingHalfSectionAction = makeAction("drawing-half-section", "half-section", tr("Half Section"),
                                            tr("Half cut, half whole: for a part alike on both sides of its axis"));
    m_drawingHalfSectionAction->setCheckable(true);
    m_drawingAlignedSectionAction = makeAction("drawing-aligned-section", "aligned-section", tr("Aligned Section"),
                                               tr("A section along two legs at an angle through an axis, the second turned "
                                                  "into line with the first: holes round a flange in one cut"));
    m_drawingAlignedSectionAction->setCheckable(true);
    m_drawingBrokenOutAction = makeAction("drawing-broken-out", "broken-out-section", tr("Broken-out Section"),
                                          tr("Cut a view open inside an outline you draw, down to a depth, to show "
                                             "what is inside (ISO 128-44)"));
    m_drawingBrokenOutAction->setCheckable(true);
    m_drawingCropAction = makeAction("drawing-crop-view", "crop-view", tr("Crop View"),
                                     tr("Keep only the part of a view inside an outline you draw"));
    m_drawingCropAction->setCheckable(true);
    m_drawingDetailAction = makeAction("drawing-detail-view", "detail-view", tr("Detail View"),
                                       tr("What lies in a circle drawn on a view, larger"));
    m_drawingDetailAction->setCheckable(true);
    m_drawingAuxiliaryAction = makeAction("drawing-auxiliary-view", "projected-view", tr("Auxiliary View"),
                                          tr("The model seen square to a slanted edge picked on a view: the slanted face in its true size"));
    m_drawingAuxiliaryAction->setCheckable(true);
    m_drawingBreakAction = makeAction("drawing-break", "break-view", tr("Break View"),
                                      tr("Shortens a long view: the stretch between two points clicked in it is left out"));
    m_drawingBreakAction->setCheckable(true);
    // The kinds of view made from another one under one button.
    group(m_drawingSectionAction, {m_drawingOffsetSectionAction, m_drawingHalfSectionAction, m_drawingAlignedSectionAction,
                                   m_drawingBrokenOutAction, m_drawingCropAction, m_drawingDetailAction,
                                   m_drawingAuxiliaryAction, m_drawingBreakAction});
    QAction* flatView = makeAction("drawing-flat-view", "flat-pattern", tr("Flat Pattern"),
                                   tr("The flat sheet of a sheet-metal part with its bend lines and a table of the bends"));
    connect(flatView, &QAction::triggered, this, &MainWindow::addFlatView);
    bar->addAction(flatView);
    bar->addSeparator();

    m_drawingDimensionAction = makeAction("drawing-dimension", "dimensions", tr("Smart Dimension"),
                                          tr("Dimensions what you pick: an edge its length, a circle its diameter, an "
                                             "arc its radius, two points or edges the distance or the angle between them"));
    m_drawingDimensionAction->setCheckable(true);
    m_drawingBaselineAction = makeAction("drawing-baseline-dimension", "baseline-dimension", tr("Baseline Dimension"),
                                         tr("Dimensions from one base to each point clicked, one line over another"));
    m_drawingBaselineAction->setCheckable(true);
    m_drawingChainAction = makeAction("drawing-chain-dimension", "chain-dimension", tr("Chain Dimension"),
                                      tr("Dimensions from each point clicked to the next, in one line"));
    m_drawingChainAction->setCheckable(true);
    m_drawingOrdinateAction = makeAction("drawing-ordinate-dimension", "ordinate-dimension", tr("Ordinate Dimension"),
                                         tr("How far each point clicked lies from the first, written at the end of a line to it"));
    m_drawingOrdinateAction->setCheckable(true);
    QAction* autoOrdinate = makeAction("drawing-auto-ordinate", "ordinate-dimension", tr("Auto Ordinate"),
                                       tr("Ordinate dimensions for the chosen view: its holes and far edges from its lower "
                                          "left corner"));
    connect(autoOrdinate, &QAction::triggered, this, [this] { autoDimension(true); });
    m_drawingChamferAction = makeAction("drawing-chamfer", "chamfer-dimension", tr("Chamfer Dimension"),
                                        tr("A chamfer's length and angle (2 × 45°): pick its edge, then the edge it cuts"));
    m_drawingChamferAction->setCheckable(true);
    group(m_drawingDimensionAction, {m_drawingBaselineAction, m_drawingChainAction, m_drawingOrdinateAction, autoOrdinate,
                                     m_drawingChamferAction});
    QAction* automatic = makeAction("drawing-auto-dimension", "auto-dimension", tr("Auto Dimension"),
                                    tr("The overall width and height of the chosen view and the diameter of each kind "
                                       "of hole in it"));
    connect(automatic, &QAction::triggered, this, [this] { autoDimension(false); });
    QAction* fromModel = makeAction("drawing-model-dimensions", "auto-dimension", tr("Model Dimensions"),
                                    tr("The dimensions the part was modelled with, in the chosen view: those of the "
                                       "sketches seen square on and the depths of extrusions seen from the side"));
    connect(fromModel, &QAction::triggered, this, &MainWindow::modelDimensions);
    QAction* check = makeAction("drawing-check", "list-check", tr("Check Drawing..."),
                                tr("After the model changed: the dimensions that lost their edges, put back on the nearest ones"));
    connect(check, &QAction::triggered, this, &MainWindow::checkDrawing);
    group(automatic, {fromModel, check});
    m_drawingNoteAction = makeAction("drawing-note", "note", tr("Note"),
                                     tr("Text with a leader pointing at an edge, a circle or a corner"));
    m_drawingNoteAction->setCheckable(true);
    m_drawingSurfaceAction = makeAction("drawing-surface", "surface-finish", tr("Surface Finish"),
                                        tr("The surface texture symbol with its requirement, e.g. Ra 3,2, standing on the "
                                           "edge of the surface"));
    m_drawingSurfaceAction->setCheckable(true);
    m_drawingBalloonAction = makeAction("drawing-balloon", "balloon", tr("Balloon"),
                                        tr("The item number of a part of the parts list, with a leader to the part"));
    m_drawingBalloonAction->setCheckable(true);
    m_drawingHoleTableAction = makeAction("drawing-hole-table", "parts-list", tr("Hole Table"),
                                          tr("Every hole of a view tagged by size, with a table of where each lies from an origin clicked"));
    m_drawingHoleTableAction->setCheckable(true);
    m_drawingGeometricAction = makeAction("drawing-geometric-tolerance", "geometric-tolerance", tr("Geometric Tolerance"),
                                          tr("A tolerance of form, orientation, location or run-out in a frame (ISO 1101)"));
    m_drawingGeometricAction->setCheckable(true);
    m_drawingDatumAction = makeAction("drawing-datum", "datum-feature", tr("Datum Feature"),
                                      tr("A datum's letter in a square on a triangle on the feature (ISO 5459)"));
    m_drawingDatumAction->setCheckable(true);
    m_drawingWeldAction = makeAction("drawing-weld", "weld-symbol", tr("Welding Symbol"),
                                     tr("A weld's symbol on a reference line with an arrow to the joint: its kind, size and "
                                        "length on each side, all round, on site and the process (ISO 2553, AWS A2.4)"));
    m_drawingWeldAction->setCheckable(true);
    m_drawingRevisionMarkAction = makeAction("drawing-revision-mark", "revision-mark", tr("Revision Mark"),
                                             tr("The letter of a revision in a triangle, with a leader to where the drawing was changed"));
    m_drawingRevisionMarkAction->setCheckable(true);
    m_drawingHoleCalloutAction = makeAction("drawing-hole-callout", "hole-callout", tr("Hole Callout"),
                                            tr("The size, depth, thread, counterbore or countersink of a hole and how many "
                                               "alike, read from the model (4× M10 ↧15)"));
    m_drawingHoleCalloutAction->setCheckable(true);
    m_drawingCentreLineAction = makeAction("drawing-centre-line", "centre-line", tr("Centre Line"),
                                           tr("A centre line by hand: along the middle of two edges, or between two holes"));
    m_drawingCentreLineAction->setCheckable(true);
    m_drawingWeldBeadAction = makeAction("drawing-weld-bead", "weld-bead", tr("Weld Bead"),
                                         tr("A weld bead drawn on a view: ripples along the joint you click"));
    m_drawingWeldBeadAction->setCheckable(true);
    m_drawingWeldSectionAction = makeAction("drawing-weld-section", "weld-section", tr("Weld Seen Cut"),
                                            tr("A weld seen cut in a section: the outline you click, filled black"));
    m_drawingWeldSectionAction->setCheckable(true);
    m_drawingHideCentreAction = makeAction("drawing-hide-centre", "hide-centre", tr("Hide Centre Marks"),
                                           tr("Click automatic centre marks and centre lines to take them away; the view's "
                                              "panel brings them back"));
    m_drawingHideCentreAction->setCheckable(true);
    QAction* autoBalloons = makeAction("drawing-auto-balloons", "auto-balloons", tr("Auto Balloons"),
                                       tr("A balloon on every part of the chosen assembly view that has none yet, "
                                          "in rows and columns round the view"));
    connect(autoBalloons, &QAction::triggered, this, [this] {
        if (!isDrawing()) {
            return;
        }
        Drawing drawing = m_document.drawing();
        const std::size_t sheet = static_cast<std::size_t>(m_sheet);
        if (sheet >= drawing.sheets.size()) {
            return;
        }
        // The chosen view, else the first on the sheet that shows an assembly.
        ViewId view = drawing.sheetOf(m_drawingView) == sheet ? m_drawingView : 0;
        if (view == 0) {
            for (const DrawingView& each : drawing.sheets[sheet].views) {
                if (drawing.viewSource(each).ends_with(".ctrl3dasm")) {
                    view = each.id;
                    break;
                }
            }
        }
        const auto balloons = view != 0 ? m_drawingBuilder->autoBalloons(drawing, view) : std::vector<ctrl3d::core::Annotation>{};
        if (balloons.empty()) {
            statusBar()->showMessage(tr("Choose a view of an assembly: every part in it has a balloon already, or it shows none."), 6000);
            return;
        }
        for (ctrl3d::core::Annotation balloon : balloons) {
            balloon.id = drawing.nextAnnotationId++;
            drawing.sheets[sheet].annotations.push_back(balloon);
        }
        commitDrawing(std::move(drawing), tr("Auto balloons"));
    });
    group(m_drawingNoteAction, {m_drawingHoleCalloutAction, m_drawingCentreLineAction, m_drawingHideCentreAction,
                                m_drawingSurfaceAction, m_drawingGeometricAction,
                                m_drawingDatumAction, m_drawingWeldAction, m_drawingWeldBeadAction, m_drawingWeldSectionAction,
                                m_drawingRevisionMarkAction,
                                m_drawingBalloonAction,
                                autoBalloons,
                                m_drawingHoleTableAction});
    // Drawing by hand on the sheet or a view.
    struct SketchTool {
        const char* id;
        const char* icon;
        QString name, tip;
        DrawingWidget::Tool tool;
    };
    const std::vector<SketchTool> sketchTools{
        {"drawing-sketch-line", "line", tr("Line"), tr("A line drawn by hand: on a view it moves with the view, else on the sheet"),
         DrawingWidget::Tool::SketchLine},
        {"drawing-sketch-polyline", "polyline", tr("Polyline"), tr("Lines through the points you click, open or closed"),
         DrawingWidget::Tool::SketchPolyline},
        {"drawing-sketch-rectangle", "rectangle", tr("Rectangle"), tr("A rectangle by two opposite corners"),
         DrawingWidget::Tool::SketchRectangle},
        {"drawing-sketch-circle", "circle", tr("Circle"), tr("A circle by its middle and a point on it"), DrawingWidget::Tool::SketchCircle},
        {"drawing-sketch-arc", "arc", tr("Arc"), tr("An arc by its middle, its start and its end"), DrawingWidget::Tool::SketchArc},
        {"drawing-sketch-text", "text-tool", tr("Text"), tr("Text on the sheet, in a frame if you like; properties linked in by $PRP"),
         DrawingWidget::Tool::SketchText},
    };
    std::vector<QAction*> sketchActions;
    for (const SketchTool& each : sketchTools) {
        QAction* action = makeAction(each.id, each.icon, each.name, each.tip);
        action->setCheckable(true);
        sketchActions.push_back(action);
        m_drawingSketchTools.push_back({action, static_cast<int>(each.tool)});
    }
    group(sketchActions.front(), {sketchActions.begin() + 1, sketchActions.end()});
    QAction* parts = makeAction("drawing-parts-list", "parts-list", tr("Parts List"),
                                tr("Shows or hides the parts list of the sheet over its title block: the parts of the "
                                   "model, alike ones counted"));
    connect(parts, &QAction::triggered, this, [this] {
        Drawing drawing = m_document.drawing();
        Sheet& sheet = drawing.sheets[static_cast<std::size_t>(m_sheet)];
        sheet.partsList = !sheet.partsList;
        if (sheet.partsList && m_drawingView != 0) {
            sheet.listView = m_drawingView;
        }
        commitDrawing(std::move(drawing), tr("Parts list"));
    });
    QAction* editParts = makeAction("drawing-edit-parts-list", "parts-list", tr("Edit Parts List..."),
                                    tr("The parts list's columns (properties of the parts, columns of one's own), its order "
                                       "and numbering, its lines written over or left out and lines of its own"));
    connect(editParts, &QAction::triggered, this, [this] {
        if (isDrawing()) {
            editPartsList(m_sheet);
        }
    });
    QAction* table = makeAction("drawing-table", "table", tr("Table"),
                                tr("A table of one's own on the sheet: rows and columns of text, properties linked in"));
    connect(table, &QAction::triggered, this, [this] {
        if (!isDrawing()) {
            return;
        }
        Drawing drawing = m_document.drawing();
        Sheet& sheet = drawing.sheets[static_cast<std::size_t>(m_sheet)];
        int next = 1;
        for (const Sheet& each : drawing.sheets) {
            for (const auto& other : each.tables) {
                next = std::max(next, other.id + 1);
            }
        }
        ctrl3d::core::DrawingTable made;
        made.id = next;
        made.at = {25.0, 20.0 + 25.0 * static_cast<double>(sheet.tables.size())};
        made.widths = {25.0, 40.0, 40.0};
        made.cells = {{tr("No.").toStdString(), tr("Description").toStdString(), tr("Note").toStdString()}, {"1", "", ""}, {"2", "", ""}};
        sheet.tables.push_back(made);
        commitDrawing(std::move(drawing), tr("Add table"));
        editTable(next);
    });
    QAction* gearTable = makeAction("drawing-gear-table", "gear", tr("Gear Table"),
                                    tr("The gear data table (ISO 1340) of the gear on the sheet, in its upper right corner: "
                                       "module, teeth, profile, shift, diameters, span, accuracy, mate; it follows the part"));
    connect(gearTable, &QAction::triggered, this, [this] {
        if (!isDrawing()) {
            return;
        }
        Drawing drawing = m_document.drawing();
        Sheet& sheet = drawing.sheets[static_cast<std::size_t>(m_sheet)];
        if (sheet.views.empty()) {
            statusBar()->showMessage(tr("Place a view of the gear on the sheet first."), 5000);
            return;
        }
        const auto size = sheet.size();
        auto made = ctrl3d::core::gear::tableOf(m_drawingBuilder->modelProperties(drawing.viewSource(sheet.views.front())),
                                                size[0], size[1]);
        if (!made) {
            statusBar()->showMessage(tr("The part on this sheet is not a gear made by the Gear Designer."), 5000);
            return;
        }
        int next = 1;
        for (const Sheet& each : drawing.sheets) {
            for (const auto& other : each.tables) {
                next = std::max(next, other.id + 1);
            }
        }
        made->id = next;
        made->cells.front().front() = tr("Gear data").toStdString();
        sheet.tables.push_back(*made);
        commitDrawing(std::move(drawing), tr("Gear table"));
    });
    QAction* layers = makeAction("drawing-layers", "stack-2", tr("Layers..."),
                                 tr("The drawing's layers: colour, line width, shown, printed; layers of your own"));
    connect(layers, &QAction::triggered, this, &MainWindow::editLayers);
    QAction* underlay = makeAction("drawing-underlay", "file-import", tr("Insert DXF/DWG..."),
                                   tr("Lay a DXF or DWG drawing on the sheet: a company's title block, an old drawing"));
    connect(underlay, &QAction::triggered, this, &MainWindow::insertUnderlay);
    group(parts, {editParts, table, gearTable, layers, underlay});
    // One tool at a time: checking one unchecks the others.
    std::vector<std::pair<QAction*, DrawingWidget::Tool>> tools{
        {m_drawingDimensionAction, DrawingWidget::Tool::Dimension}, {m_drawingNoteAction, DrawingWidget::Tool::Note},
        {m_drawingSurfaceAction, DrawingWidget::Tool::Surface}, {m_drawingBalloonAction, DrawingWidget::Tool::Balloon},
        {m_drawingSectionAction, DrawingWidget::Tool::Section}, {m_drawingDetailAction, DrawingWidget::Tool::Detail},
        {m_drawingAuxiliaryAction, DrawingWidget::Tool::Auxiliary}, {m_drawingBreakAction, DrawingWidget::Tool::Break},
        {m_drawingHoleTableAction, DrawingWidget::Tool::HoleTable},
        {m_drawingGeometricAction, DrawingWidget::Tool::Geometric},
        {m_drawingDatumAction, DrawingWidget::Tool::Datum},
        {m_drawingWeldAction, DrawingWidget::Tool::Weld},
        {m_drawingRevisionMarkAction, DrawingWidget::Tool::RevisionMark},
        {m_drawingHoleCalloutAction, DrawingWidget::Tool::HoleCallout},
        {m_drawingChamferAction, DrawingWidget::Tool::Chamfer},
        {m_drawingBrokenOutAction, DrawingWidget::Tool::BrokenOut},
        {m_drawingCentreLineAction, DrawingWidget::Tool::CentreLine},
        {m_drawingWeldBeadAction, DrawingWidget::Tool::WeldBead},
        {m_drawingWeldSectionAction, DrawingWidget::Tool::WeldSection},
        {m_drawingHideCentreAction, DrawingWidget::Tool::HideCentre},
        {m_drawingCropAction, DrawingWidget::Tool::CropView},
        {m_drawingAlignedSectionAction, DrawingWidget::Tool::AlignedSection},
        {m_drawingOffsetSectionAction, DrawingWidget::Tool::OffsetSection},
        {m_drawingHalfSectionAction, DrawingWidget::Tool::HalfSection},
        {m_drawingBaselineAction, DrawingWidget::Tool::Baseline},
        {m_drawingChainAction, DrawingWidget::Tool::Chain},
        {m_drawingOrdinateAction, DrawingWidget::Tool::Ordinate}};
    for (const auto& [action, tool] : m_drawingSketchTools) {
        tools.push_back({action, static_cast<DrawingWidget::Tool>(tool)});
    }
    for (const auto& [action, tool] : tools) {
        connect(action, &QAction::toggled, this, [this, tools, action, tool](bool on) {
            if (on) {
                for (const auto& [other, ignored] : tools) {
                    if (other != action) {
                        const QSignalBlocker block(other);
                        other->setChecked(false);
                    }
                }
                m_drawingWidget->setTool(tool);
            } else if (m_drawingWidget->tool() == tool) {
                m_drawingWidget->setTool(DrawingWidget::Tool::None);
                statusBar()->clearMessage();
            }
        });
    }
    bar->addSeparator();

    QAction* hidden = makeAction("drawing-hidden-lines", "hidden-lines", tr("Hidden Edges"),
                                 tr("Shows or hides the hidden edges of the chosen view"));
    connect(hidden, &QAction::triggered, this, [this] {
        Drawing drawing = m_document.drawing();
        if (DrawingView* view = drawing.findView(m_drawingView)) {
            view->hiddenLines = !view->hiddenLines;
            commitDrawing(std::move(drawing), tr("Hidden edges"));
        } else {
            statusBar()->showMessage(tr("Choose a view first."), 4000);
        }
    });

    QAction* sheet = makeAction("drawing-sheet", "sheet", tr("Sheet"),
                                tr("The paper, scale, standard, projection and title block of the sheet"));
    connect(sheet, &QAction::triggered, this, &MainWindow::editSheet);

    QAction* addSheetAction = makeAction("drawing-add-sheet", "file-plus", tr("Add Sheet"));
    connect(addSheetAction, &QAction::triggered, this, &MainWindow::addSheet);
    bar->addSeparator();

    QAction* pdf = makeAction("drawing-export-pdf", "file-export", tr("PDF…"), tr("Writes all sheets into a PDF"));
    connect(pdf, &QAction::triggered, this, [this] { exportDrawing(QStringLiteral("pdf")); });
    QAction* dxf = makeAction("drawing-export-dxf", "file-export", tr("DXF…"),
                              tr("Writes the sheet shown into a DXF for other CAD programs"));
    connect(dxf, &QAction::triggered, this, [this] { exportDrawing(QStringLiteral("dxf")); });
    QAction* dwg = makeAction("drawing-export-dwg", "file-export", tr("DWG…"),
                              tr("Writes the sheet shown into a DWG for AutoCAD, through the ODA File Converter or LibreDWG"));
    connect(dwg, &QAction::triggered, this, [this] { exportDrawing(QStringLiteral("dwg")); });
    QAction* svg = makeAction("drawing-export-svg", "file-export", tr("SVG…"), tr("Writes the sheet shown into an SVG"));
    connect(svg, &QAction::triggered, this, [this] { exportDrawing(QStringLiteral("svg")); });
    QAction* print = makeAction("drawing-print", "printer", tr("Print"), tr("Prints the sheets at their real size"));
    print->setShortcut(QKeySequence::Print);
    connect(print, &QAction::triggered, this, &MainWindow::printDrawing);
    // The ways out in one button: PDF first, the others in its menu.
    auto* outMenu = new QMenu(this);
    outMenu->addAction(pdf);
    outMenu->addAction(dxf);
    outMenu->addAction(dwg);
    outMenu->addAction(svg);
    outMenu->addSeparator();
    outMenu->addAction(print);
    QAction* out = makeAction("drawing-export", "file-export", tr("Export"), tr("PDF, DXF, DWG or SVG of the drawing, or print it"));
    out->setMenu(outMenu);
    connect(out, &QAction::triggered, pdf, &QAction::trigger);
    bar->addAction(out);
    if (auto* button = qobject_cast<QToolButton*>(bar->widgetForAction(out))) {
        button->setPopupMode(QToolButton::MenuButtonPopup);
    }
    bar->addAction(print);
    m_drawingActions = {standard, arrange, autoBalloons, autoOrdinate, model, projected, m_drawingSectionAction, m_drawingOffsetSectionAction,
                        m_drawingHalfSectionAction, m_drawingAlignedSectionAction, m_drawingDetailAction, m_drawingAuxiliaryAction,
                        m_drawingBreakAction, m_drawingHoleTableAction, m_drawingGeometricAction,
                        m_drawingDatumAction, m_drawingWeldAction, m_drawingRevisionMarkAction,
                        m_drawingHoleCalloutAction, m_drawingChamferAction, m_drawingBrokenOutAction,
                        m_drawingCentreLineAction, m_drawingHideCentreAction, m_drawingCropAction, flatView, m_drawingDimensionAction, m_drawingBaselineAction,
                        m_drawingChainAction, m_drawingOrdinateAction, automatic, m_drawingNoteAction,
                        m_drawingSurfaceAction, m_drawingBalloonAction, parts, hidden, sheet, addSheetAction, pdf, dxf, dwg, svg, print, out};
    // Hidden edges and the sheet's properties are in the menus and the panel; their commands stay for shortcuts.
    addAction(hidden);
    addAction(sheet);
    addAction(addSheetAction);  // the "+" under the paper does it too
}

// ---------------------------------------------------------------------------
// Showing

void MainWindow::refreshDrawing() {
    if (!m_drawingBuilder) {
        refreshDrawingBuilder();
    }
    const Drawing& drawing = m_document.drawing();
    m_sheet = std::clamp(m_sheet, 0, static_cast<int>(drawing.sheets.size()) - 1);
    if (m_drawingView != 0 && drawing.sheetOf(m_drawingView) != std::optional<std::size_t>(m_sheet)) {
        m_drawingView = 0;
    }
    const ctrl3d::geom::SheetPicture picture = m_drawingBuilder->draw(drawing, static_cast<std::size_t>(m_sheet));
    QStringList names;
    for (const Sheet& sheet : drawing.sheets) {
        names << QString::fromStdString(sheet.name);
    }
    m_drawingWidget->setSheet(picture, drawing, m_sheet);
    m_drawingWidget->setSheetNames(names, m_sheet);
    m_drawingWidget->setSelectedView(m_drawingView);
    if (m_drawingAnnotation != 0 && drawing.findAnnotation(m_drawingAnnotation) == nullptr) {
        m_drawingAnnotation = 0;
    }
    m_drawingWidget->setSelectedAnnotation(m_drawingAnnotation);
    if (!picture.warnings.empty()) {
        statusBar()->showMessage(QString::fromStdString(picture.warnings.front()), 8000);
    } else if (!picture.lost.empty()) {
        statusBar()->showMessage(tr("%n dimension(s) lost their edges (the model changed): drawn in amber - Check Drawing puts them back",
                                    nullptr, static_cast<int>(picture.lost.size())),
                                 10000);
    }
}

void MainWindow::refreshDrawingTree() {
    m_refreshing = true;
    m_tree->clear();
    m_items.clear();
    const Drawing& drawing = m_document.drawing();
    auto* root = new QTreeWidgetItem(m_tree);
    root->setText(0, QString::fromStdString(m_document.name()));
    root->setIcon(0, Icons::forTree("drawing"));
    root->setFlags(root->flags() & ~Qt::ItemIsSelectable);
    QTreeWidgetItem* chosen = nullptr;
    for (std::size_t s = 0; s < drawing.sheets.size(); ++s) {
        const Sheet& sheet = drawing.sheets[s];
        auto* sheetItem = new QTreeWidgetItem(root);
        sheetItem->setText(0, QStringLiteral("%1 (%2, %3)")
                                  .arg(QString::fromStdString(sheet.name),
                                       QString::fromLatin1(ctrl3d::core::toString(sheet.format)),
                                       QString::fromStdString(ctrl3d::core::scaleText(sheet.scaleNumerator,
                                                                                      sheet.scaleDenominator))));
        sheetItem->setIcon(0, Icons::forTree("sheet"));
        sheetItem->setData(0, kSheetRole, static_cast<int>(s));
        if (static_cast<int>(s) == m_sheet && m_drawingView == 0 && m_drawingAnnotation == 0) {
            chosen = sheetItem;
        }
        // Projected views under the view they come from.
        std::map<ViewId, QTreeWidgetItem*> items;
        std::function<void(ViewId, QTreeWidgetItem*)> add = [&](ViewId parent, QTreeWidgetItem* under) {
            for (const DrawingView& view : sheet.views) {
                if (view.parent != parent) {
                    continue;
                }
                auto* item = new QTreeWidgetItem(under);
                QString text = QString::fromStdString(view.name);
                using ctrl3d::core::ViewKind;
                if (view.kind == ViewKind::Section) {
                    text = tr("Section %1–%1").arg(QString::fromStdString(view.letter));
                } else if (view.kind == ViewKind::Detail) {
                    text = tr("Detail %1").arg(QString::fromStdString(view.letter));
                } else if (view.kind == ViewKind::Auxiliary) {
                    text = tr("View %1").arg(QString::fromStdString(view.letter));
                } else if (text.isEmpty() || view.kind == ViewKind::Flat) {
                    text = view.kind == ViewKind::Flat ? tr("Flat pattern")
                           : view.projected()          ? tr("Projected view %1").arg(view.id)
                                                       : tr("View %1").arg(view.id);
                }
                if (view.parent == 0) {
                    text += QStringLiteral("  ·  ") + QFileInfo(QString::fromStdString(view.source)).fileName();
                }
                item->setText(0, text);
                item->setIcon(0, Icons::forTree(view.kind == ViewKind::Section  ? "section-view"
                                                : view.kind == ViewKind::Detail ? "detail-view"
                                                : view.kind == ViewKind::Flat   ? "flat-pattern"
                                                : view.projected()              ? "projected-view"
                                                                                : "model-view"));
                item->setData(0, Qt::UserRole, view.id);
                item->setData(0, kSheetRole, static_cast<int>(s));
                if (view.id == m_drawingView && m_drawingAnnotation == 0) {
                    chosen = item;
                }
                add(view.id, item);
                for (const ctrl3d::core::Annotation& annotation : sheet.annotations) {
                    if (annotation.view != view.id) {
                        continue;
                    }
                    auto* note = new QTreeWidgetItem(item);
                    const QString written = QString::fromStdString(ctrl3d::core::dimensionText(annotation, sheet.numbers()))
                                                .replace(QLatin1Char('\n'), QLatin1Char(' '));
                    note->setText(0, annotation.kind == ctrl3d::core::AnnotationKind::HoleTable ? tr("Hole table")
                                     : annotation.kind == ctrl3d::core::AnnotationKind::WeldBead
                                         ? (annotation.weldSection ? tr("Weld seen cut") : tr("Weld bead"))
                                     : annotation.kind == ctrl3d::core::AnnotationKind::Sketch
                                         ? (annotation.shape == ctrl3d::core::SketchShape::Text
                                                ? QString::fromStdString(annotation.text).section(QLatin1Char('\n'), 0, 0)
                                                : sketchName(annotation.shape))
                                         : written);
                    note->setIcon(0, Icons::forTree(annotation.kind == ctrl3d::core::AnnotationKind::Note       ? "note"
                                                    : annotation.kind == ctrl3d::core::AnnotationKind::WeldBead
                                                        ? (annotation.weldSection ? "weld-section" : "weld-bead")
                                                    : annotation.kind == ctrl3d::core::AnnotationKind::Sketch
                                                        ? (annotation.shape == ctrl3d::core::SketchShape::Text        ? "text-tool"
                                                           : annotation.shape == ctrl3d::core::SketchShape::Circle    ? "circle"
                                                           : annotation.shape == ctrl3d::core::SketchShape::Arc       ? "arc"
                                                           : annotation.shape == ctrl3d::core::SketchShape::Rectangle ? "rectangle"
                                                           : annotation.shape == ctrl3d::core::SketchShape::Polyline  ? "polyline"
                                                                                                                      : "line")
                                                    : annotation.kind == ctrl3d::core::AnnotationKind::Surface  ? "surface-finish"
                                                    : annotation.kind == ctrl3d::core::AnnotationKind::Balloon  ? "balloon"
                                                    : annotation.kind == ctrl3d::core::AnnotationKind::HoleTable ? "parts-list"
                                                                                                                : "dimensions"));
                    note->setData(0, kAnnotationRole, annotation.id);
                    note->setData(0, kSheetRole, static_cast<int>(s));
                    if (annotation.id == m_drawingAnnotation) {
                        chosen = note;
                    }
                }
            }
        };
        add(0, sheetItem);
    }
    m_tree->expandAll();
    if (chosen != nullptr) {
        chosen->setSelected(true);
    }
    m_refreshing = false;
}

void MainWindow::drawingTreeSelectionChanged() {
    const QList<QTreeWidgetItem*> items = m_tree->selectedItems();
    if (items.isEmpty()) {
        return;
    }
    const QTreeWidgetItem* item = items.front();
    const int sheet = item->data(0, kSheetRole).toInt();
    const ViewId view = item->data(0, Qt::UserRole).isValid() ? item->data(0, Qt::UserRole).toInt() : 0;
    const bool otherSheet = sheet != m_sheet;
    m_sheet = sheet;
    m_drawingView = view;
    m_drawingAnnotation = item->data(0, kAnnotationRole).isValid() ? item->data(0, kAnnotationRole).toInt() : 0;
    m_drawingWidget->setSelectedAnnotation(m_drawingAnnotation);
    if (otherSheet) {
        refreshDrawing();
    } else {
        m_drawingWidget->setSelectedView(view);
    }
    drawingProperties();
}

// ---------------------------------------------------------------------------
// Changing

void MainWindow::commitDrawing(Drawing drawing, const QString& name) {
    m_drawingBuilder->anchorAnnotations(drawing);
    execute(std::make_unique<ctrl3d::core::SetDrawingCommand>(std::move(drawing), name.toStdString()));
}

QString MainWindow::modelFileForDrawing() {
    if (m_document.type() == DocumentType::Part || m_document.type() == DocumentType::Assembly) {
        if (m_filePath.isEmpty() || m_document.modified()) {
            const auto answer = QMessageBox::question(
                this, tr("New Drawing"),
                tr("A drawing shows the saved file of a model. Save %1 now?").arg(QString::fromStdString(m_document.name())),
                QMessageBox::Save | QMessageBox::Cancel, QMessageBox::Save);
            if (answer != QMessageBox::Save || !saveDocument()) {
                return {};
            }
        }
        return m_filePath;
    }
    return QFileDialog::getOpenFileName(this, tr("Model for the Drawing"), QString(),
                                        tr("Parts, assemblies and STEP (*.ctrl3d *.ctrl3dasm *.step *.stp *.STEP *.STP)"));
}

// A drawing with one empty sheet from the chosen template, else from the settings, titled as 'source'.
Drawing MainWindow::freshDrawing(const QString& source) {
    Drawing drawing;
    // From the chosen template, else from the settings.
    bool templated = false;
    if (!m_settings.drawingTemplate.isEmpty()) {
        Document templ;
        std::string error;
        if (ctrl3d::io::load(m_settings.drawingTemplate.toStdString(), templ, error) && templ.type() == DocumentType::Drawing) {
            drawing = ctrl3d::core::fromTemplate(templ.drawing());
            templated = true;
        } else {
            statusBar()->showMessage(tr("The drawing template could not be read; the settings are used instead."), 6000);
        }
    }
    Sheet& sheet = drawing.sheets.front();
    if (templated) {
        sheet.titleBlock.fields["date"] = QDate::currentDate().toString(Qt::ISODate).toStdString();
        sheet.titleBlock.fields["title"] = QFileInfo(source).completeBaseName().toStdString();
    }
    if (!templated) {
        sheet.name = tr("Sheet%1").arg(1).toStdString();
        const auto standard = static_cast<DrawingStandard>(std::clamp(m_settings.drawingStandard, 0, 4));
        sheet.standard = standard;
        sheet.projection = m_settings.drawingProjection == 1   ? Projection::FirstAngle
                           : m_settings.drawingProjection == 2 ? Projection::ThirdAngle
                                                               : ctrl3d::core::defaultProjection(standard);
        sheet.format = static_cast<SheetFormat>(std::clamp(m_settings.drawingFormat, 0, 4));
        sheet.landscape = m_settings.drawingLandscape;
        sheet.titleBlock.captions = titleCaptions();
        if (!m_settings.drawingTitleLayout.isEmpty()) {
            std::string error;
            ctrl3d::io::titleLayoutFromJson(m_settings.drawingTitleLayout.toStdString(), sheet.titleBlock.layout, error);
        }
        sheet.lineThick = m_settings.drawingLineThick;
        sheet.lineThin = m_settings.drawingLineThin;
        sheet.textHeight = m_settings.drawingTextHeight;
        sheet.decimalSign = m_settings.drawingDecimal;
        sheet.arrowKind = m_settings.drawingArrows;
        sheet.frameWidth = m_settings.drawingFrameWidth;
        sheet.captionHeight = m_settings.drawingCaptionHeight;
        sheet.titleHeight = m_settings.drawingTitleHeight;
        sheet.arrowLength = m_settings.drawingArrowLength;
        sheet.extensionGap = m_settings.drawingExtensionGap;
        sheet.extensionOver = m_settings.drawingExtensionOver;
        sheet.textGap = m_settings.drawingTextGap;
        sheet.textPlacement = m_settings.drawingTextPlacement;
        sheet.hatchByMaterial = m_settings.drawingHatchByMaterial;
        auto& fields = sheet.titleBlock.fields;
        fields["date"] = QDate::currentDate().toString(Qt::ISODate).toStdString();
        if (!m_settings.drawingCompany.isEmpty()) fields["company"] = m_settings.drawingCompany.toStdString();
        if (!m_settings.drawingAuthor.isEmpty()) fields["drawnBy"] = m_settings.drawingAuthor.toStdString();
        if (!m_settings.drawingTolerance.isEmpty()) fields["tolerance"] = m_settings.drawingTolerance.toStdString();
        fields["title"] = QFileInfo(source).completeBaseName().toStdString();
        // An assembly's drawing lists its parts, as the settings have it.
        if (m_settings.drawingPartsList && source.endsWith(QStringLiteral(".ctrl3dasm"), Qt::CaseInsensitive)) sheet.partsList = true;
    }
    return drawing;
}

void MainWindow::newDrawing() {
    const QString source = modelFileForDrawing();
    if (source.isEmpty()) {
        return;
    }
    ++m_drawingCounter;
    Document made(DocumentType::Drawing, (tr("Drawing") + QString::number(m_drawingCounter)).toStdString());
    Drawing drawing = freshDrawing(source);
    {
        if (!m_drawingBuilder) {
            refreshDrawingBuilder();
        }
        const auto views = ctrl3d::geom::layoutStandardViews(*m_drawingBuilder, drawing, 0, source.toStdString(),
                                                             m_settings.drawingIsometric);
        if (views.empty()) {
            const std::string why = m_drawingBuilder->modelError(source.toStdString());
            QMessageBox::warning(this, tr("New Drawing"),
                                 tr("The model could not be shown:\n%1")
                                     .arg(why.empty() ? tr("nothing of it is seen") : QString::fromStdString(why)));
        }
        for (Sheet& each : drawing.sheets) {
            nameViews(each);
            for (DrawingView& view : each.views) {
                view.hiddenLines = m_settings.drawingHiddenLines;
                view.tangentLines = m_settings.drawingTangentLines;
            }
        }
    }
    made.setDrawing(std::move(drawing));
    m_sheet = 0;
    m_drawingView = 0;
    addDocument(std::move(made), QString());
    m_ribbon->setCurrentIndex(m_drawingTab);
    statusBar()->showMessage(tr("New drawing. Drag views to move them; double-click one to open its model."), 6000);
}

void MainWindow::nameDrawingViews(Drawing& drawing) const {
    for (Sheet& each : drawing.sheets) nameViews(each);
}

void MainWindow::refreshDrawingBuilder() {
    m_drawingBuilder = std::make_unique<ctrl3d::geom::DrawingBuilder>(
        *m_kernel, [](const std::string& path, Document& out, std::string& error) {
            return ctrl3d::io::load(path, out, error);
        });
    // The views' projections stay on disk: a drawing of a big assembly opens again at once.
    const QString cache = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    if (!cache.isEmpty()) {
        m_drawingBuilder->setProjectionCache(QDir(cache).filePath(QStringLiteral("projections")).toStdString());
    }
}

namespace {

// Asks for a model and the direction it is seen from; false when cancelled.
bool askModelView(QWidget* parent, QString& source, std::string& orientation, bool withOrientation) {
    QDialog dialog(parent);
    dialog.setWindowTitle(withOrientation ? MainWindow::tr("Model View") : MainWindow::tr("Standard Views"));
    auto* form = new QFormLayout(&dialog);
    auto* row = new QHBoxLayout;
    auto* path = new QLineEdit(source, &dialog);
    path->setMinimumWidth(320);
    auto* browse = new QPushButton(MainWindow::tr("Browse…"), &dialog);
    row->addWidget(path, 1);
    row->addWidget(browse);
    form->addRow(MainWindow::tr("Model:"), row);
    QObject::connect(browse, &QPushButton::clicked, &dialog, [&dialog, path] {
        const QString chosen = QFileDialog::getOpenFileName(
            &dialog, MainWindow::tr("Model for the Drawing"), path->text(),
            MainWindow::tr("Parts, assemblies and STEP (*.ctrl3d *.ctrl3dasm *.step *.stp *.STEP *.STP)"));
        if (!chosen.isEmpty()) {
            path->setText(chosen);
        }
    });
    QComboBox* direction = nullptr;
    if (withOrientation) {
        direction = new QComboBox(&dialog);
        for (const char* name : orientationNames()) {
            direction->addItem(orientationText(name), QString::fromLatin1(name));
        }
        direction->setCurrentIndex(std::max(0, direction->findData(QString::fromStdString(orientation))));
        form->addRow(MainWindow::tr("Seen from:"), direction);
    } else {
        direction = new QComboBox(&dialog);
        for (const char* name : {"front", "back", "top", "bottom", "left", "right"}) {
            direction->addItem(orientationText(name), QString::fromLatin1(name));
        }
        form->addRow(MainWindow::tr("Front view shows:"), direction);
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    form->addRow(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted || path->text().trimmed().isEmpty()) {
        return false;
    }
    source = path->text().trimmed();
    orientation = direction->currentData().toString().toStdString();
    return true;
}

// The model the views of a drawing already show, to start the next one with.
QString lastSource(const Drawing& drawing) {
    for (auto sheet = drawing.sheets.rbegin(); sheet != drawing.sheets.rend(); ++sheet) {
        for (auto view = sheet->views.rbegin(); view != sheet->views.rend(); ++view) {
            if (!view->source.empty()) {
                return QString::fromStdString(view->source);
            }
        }
    }
    return {};
}

}  // namespace

void MainWindow::addStandardViews() {
    if (!isDrawing()) {
        newDrawing();
        return;
    }
    QString source = lastSource(m_document.drawing());
    std::string front = "front";
    if (!askModelView(this, source, front, false)) {
        return;
    }
    Drawing drawing = m_document.drawing();
    std::size_t sheet = static_cast<std::size_t>(m_sheet);
    if (!drawing.sheets[sheet].views.empty()) {
        // The sheet has views already: the new ones get a sheet of their own.
        Sheet added = drawing.sheets[sheet];
        added.views.clear();
        added.name = tr("Sheet%1").arg(drawing.sheets.size() + 1).toStdString();
        drawing.sheets.push_back(added);
        sheet = drawing.sheets.size() - 1;
    }
    const auto views = ctrl3d::geom::layoutStandardViews(*m_drawingBuilder, drawing, sheet, source.toStdString(),
                                                         m_settings.drawingIsometric, front);
    if (views.empty()) {
        const std::string why = m_drawingBuilder->modelError(source.toStdString());
        QMessageBox::warning(this, tr("Standard Views"),
                             tr("The model could not be shown:\n%1")
                                 .arg(why.empty() ? tr("nothing of it is seen") : QString::fromStdString(why)));
        return;
    }
    nameViews(drawing.sheets[sheet]);
    for (DrawingView& view : drawing.sheets[sheet].views) {
        view.hiddenLines = m_settings.drawingHiddenLines;
        view.tangentLines = m_settings.drawingTangentLines;
    }
    m_sheet = static_cast<int>(sheet);
    m_drawingView = 0;
    commitDrawing(std::move(drawing), tr("Standard views"));
}

// The size of a view not yet placed, as it will be on the sheet shown (at its scale).
std::optional<std::array<double, 2>> MainWindow::halfSizeOnSheet(DrawingView view) {
    Drawing drawing = m_document.drawing();
    view.id = drawing.nextViewId++;
    drawing.sheets[static_cast<std::size_t>(m_sheet)].views.push_back(view);
    return m_drawingBuilder->viewHalfSize(drawing, drawing.sheets[static_cast<std::size_t>(m_sheet)].views.back());
}

void MainWindow::addModelView() {
    if (!isDrawing()) {
        return;
    }
    QString source = lastSource(m_document.drawing());
    std::string orientation = "isometric";
    if (!askModelView(this, source, orientation, true)) {
        return;
    }
    DrawingView view;
    view.source = source.toStdString();
    view.orientation = *ctrl3d::core::namedOrientation(orientation);
    view.hiddenLines = m_settings.drawingHiddenLines;
    view.tangentLines = m_settings.drawingTangentLines;
    view.name = orientationText(orientation).toStdString();
    const auto half = halfSizeOnSheet(view);
    if (!half) {
        const std::string why = m_drawingBuilder->modelError(view.source);
        QMessageBox::warning(this, tr("Model View"),
                             tr("The model could not be shown:\n%1")
                                 .arg(why.empty() ? tr("nothing of it is seen") : QString::fromStdString(why)));
        return;
    }
    m_pendingView = {true, view, m_sheet};
    m_drawingWidget->startPlacing(*half);
    statusBar()->showMessage(tr("Click where the view goes. Esc cancels."));
}

void MainWindow::placeNewView(const DrawingView& view) {
    const auto half = halfSizeOnSheet(view);
    if (!half) {
        statusBar()->showMessage(tr("The view shows nothing."), 5000);
        return;
    }
    m_pendingView = {true, view, m_sheet};
    m_drawingWidget->startPlacing(*half);
    statusBar()->showMessage(tr("Click where the view goes. Esc cancels."));
}

void MainWindow::addFlatView() {
    if (!isDrawing()) {
        return;
    }
    QString source = lastSource(m_document.drawing());
    if (!source.endsWith(QStringLiteral(".ctrl3d"), Qt::CaseInsensitive)) {
        source.clear();
    }
    source = QFileDialog::getOpenFileName(this, tr("Flat Pattern of a Part"), source, tr("ctrl3CAD parts (*.ctrl3d)"));
    if (source.isEmpty()) {
        return;
    }
    DrawingView view;
    view.kind = ctrl3d::core::ViewKind::Flat;
    view.source = source.toStdString();
    view.name = tr("Flat pattern").toStdString();
    if (!halfSizeOnSheet(view)) {
        QMessageBox::warning(this, tr("Flat Pattern"), tr("%1 is not a sheet that can be laid flat.").arg(QFileInfo(source).fileName()));
        return;
    }
    placeNewView(view);
}

void MainWindow::addProjectedView(ViewId parentId) {
    if (!isDrawing()) {
        return;
    }
    if (parentId == 0) {
        parentId = m_drawingView;
    }
    const Drawing& drawing = m_document.drawing();
    const DrawingView* parent = drawing.findView(parentId);
    if (parent == nullptr) {
        statusBar()->showMessage(tr("Choose the view to project from first."), 5000);
        return;
    }
    if (drawing.sheetOf(parentId) != std::optional<std::size_t>(m_sheet)) {
        m_sheet = static_cast<int>(*drawing.sheetOf(parentId));
        refreshDrawing();
    }
    DrawingView view;
    view.parent = parentId;
    view.hiddenLines = parent->hiddenLines;
    view.tangentLines = parent->tangentLines;
    // Its size beside the parent and below it: the box that follows the mouse uses the one it needs.
    view.side = ViewSide::Right;
    const auto beside = halfSizeOnSheet(view);
    view.side = ViewSide::Below;
    const auto below = halfSizeOnSheet(view);
    if (!beside || !below) {
        statusBar()->showMessage(tr("The view could not be projected."), 5000);
        return;
    }
    m_pendingView = {true, view, m_sheet};
    m_drawingWidget->startPlacing({(*beside)[0], (*below)[1]}, parentId);
    statusBar()->showMessage(tr("Move to the side the view goes and click. Esc cancels."));
}

void MainWindow::editSheet() {
    if (!isDrawing()) {
        return;
    }
    m_drawingView = 0;
    m_drawingWidget->setSelectedView(0);
    refreshDrawingTree();
    drawingProperties();
}

void MainWindow::addSheet() {
    if (!isDrawing()) {
        return;
    }
    Drawing drawing = m_document.drawing();
    Sheet sheet = drawing.sheets.back();
    sheet.views.clear();
    sheet.name = tr("Sheet%1").arg(drawing.sheets.size() + 1).toStdString();
    drawing.sheets.push_back(sheet);
    m_sheet = static_cast<int>(drawing.sheets.size()) - 1;
    m_drawingView = 0;
    commitDrawing(std::move(drawing), tr("Add sheet"));
}

void MainWindow::removeSheet(int index) {
    Drawing drawing = m_document.drawing();
    if (drawing.sheets.size() < 2 || index < 0 || index >= static_cast<int>(drawing.sheets.size())) {
        statusBar()->showMessage(tr("A drawing keeps at least one sheet."), 4000);
        return;
    }
    drawing.sheets.erase(drawing.sheets.begin() + index);
    m_sheet = std::min(index, static_cast<int>(drawing.sheets.size()) - 1);
    m_drawingView = 0;
    commitDrawing(std::move(drawing), tr("Remove sheet"));
}

void MainWindow::removeDrawingView(ViewId id) {
    Drawing drawing = m_document.drawing();
    if (drawing.removeView(id).empty()) {
        return;
    }
    m_drawingView = 0;
    commitDrawing(std::move(drawing), tr("Delete view"));
}

void MainWindow::openViewModel(ViewId id) {
    const Drawing& drawing = m_document.drawing();
    const DrawingView* view = drawing.findView(id);
    if (view == nullptr) {
        return;
    }
    const QString source = QString::fromStdString(drawing.viewSource(*view));
    if (!source.isEmpty() && QFileInfo::exists(source)) {
        openFile(source);
    }
}

void MainWindow::showDrawingMenu(ViewId id, const QPoint& globalPosition) {
    QMenu menu(this);
    if (id != 0) {
        m_drawingView = id;
        m_drawingWidget->setSelectedView(id);
        refreshDrawingTree();
        drawingProperties();
        const DrawingView* view = m_document.drawing().findView(id);
        if (view == nullptr) {
            return;
        }
        menu.addAction(Icons::get("projected-view"), tr("Projected View"), this, [this, id] { addProjectedView(id); });
        menu.addAction(Icons::get("folder-open"), tr("Open Model"), this, [this, id] { openViewModel(id); });
        QAction* hidden = menu.addAction(tr("Hidden Edges"));
        hidden->setCheckable(true);
        hidden->setChecked(view->hiddenLines);
        connect(hidden, &QAction::triggered, this, [this, id](bool on) {
            Drawing drawing = m_document.drawing();
            if (DrawingView* each = drawing.findView(id)) {
                each->hiddenLines = on;
                commitDrawing(std::move(drawing), tr("Hidden edges"));
            }
        });
        QAction* tangent = menu.addAction(tr("Tangent Edges"));
        tangent->setCheckable(true);
        tangent->setChecked(view->tangentLines);
        connect(tangent, &QAction::triggered, this, [this, id](bool on) {
            Drawing drawing = m_document.drawing();
            if (DrawingView* each = drawing.findView(id)) {
                each->tangentLines = on;
                commitDrawing(std::move(drawing), tr("Tangent edges"));
            }
        });
        QAction* centres = menu.addAction(tr("Centre Marks"));
        centres->setCheckable(true);
        centres->setChecked(view->centreMarks);
        connect(centres, &QAction::triggered, this, [this, id](bool on) {
            Drawing drawing = m_document.drawing();
            if (DrawingView* each = drawing.findView(id)) {
                each->centreMarks = on;
                commitDrawing(std::move(drawing), tr("Centre marks"));
            }
        });
        QAction* axes = menu.addAction(tr("Centre Lines"));
        axes->setCheckable(true);
        axes->setChecked(view->centreLines);
        connect(axes, &QAction::triggered, this, [this, id](bool on) {
            Drawing drawing = m_document.drawing();
            if (DrawingView* each = drawing.findView(id)) {
                each->centreLines = on;
                commitDrawing(std::move(drawing), tr("Centre lines"));
            }
        });
        menu.addAction(Icons::get("auto-dimension"), tr("Auto Dimension"), this, &MainWindow::autoDimension);
        menu.addSeparator();
        menu.addAction(Icons::get("trash"), tr("Delete"), this, [this, id] { removeDrawingView(id); });
    } else {
        menu.addAction(Icons::get("model-view"), tr("Model View"), this, &MainWindow::addModelView);
        menu.addAction(Icons::get("standard-views"), tr("Standard Views"), this, &MainWindow::addStandardViews);
        menu.addSeparator();
        menu.addAction(Icons::get("sheet"), tr("Sheet Properties"), this, &MainWindow::editSheet);
        menu.addAction(Icons::get("file-plus"), tr("Add Sheet"), this, &MainWindow::addSheet);
        if (m_document.drawing().sheets.size() > 1) {
            const int sheet = m_sheet;
            menu.addAction(Icons::get("trash"), tr("Delete Sheet"), this, [this, sheet] { removeSheet(sheet); });
        }
    }
    menu.exec(globalPosition);
}

// ---------------------------------------------------------------------------
// Properties

void MainWindow::drawingProperties() {
    // Once the rows are in: the panel as tall as they need, up to two thirds of the column.
    QTimer::singleShot(0, this, [this] {
        if (m_leftSplitter == nullptr || m_properties == nullptr) {
            return;
        }
        const QList<int> sizes = m_leftSplitter->sizes();
        if (sizes.size() != 2) {
            return;
        }
        const int total = sizes[0] + sizes[1];
        const int panel = std::clamp(56 + m_properties->rowCount() * 36, 110, std::max(110, total * 2 / 3));
        m_leftSplitter->setSizes({total - panel, panel});
    });
    QWidget* parent = m_properties->parentWidget();
    while (QLayoutItem* item = m_properties->takeAt(0)) {
        if (QWidget* widget = item->widget()) {
            widget->hide();
            widget->deleteLater();
        }
        delete item;
    }
    // A change goes in after the signal that reported it has returned: the panel is rebuilt by it.
    const auto later = [this](std::function<void(Drawing&)> change, QString name) {
        QMetaObject::invokeMethod(
            this,
            [this, change = std::move(change), name = std::move(name)] {
                Drawing drawing = m_document.drawing();
                change(drawing);
                commitDrawing(std::move(drawing), name);
            },
            Qt::QueuedConnection);
    };
    const Drawing& drawing = m_document.drawing();
    if (m_sheet >= static_cast<int>(drawing.sheets.size())) {
        return;
    }
    const int sheetIndex = m_sheet;

    if (m_drawingAnnotation != 0 && drawing.findAnnotation(m_drawingAnnotation) != nullptr) {
        annotationProperties();
        return;
    }

    if (const DrawingView* view = m_drawingView != 0 ? drawing.findView(m_drawingView) : nullptr) {
        const ViewId id = view->id;
        const auto edit = [id](std::function<void(DrawingView&)> change) {
            return [id, change = std::move(change)](Drawing& changed) {
                if (DrawingView* each = changed.findView(id)) {
                    change(*each);
                }
            };
        };
        auto* name = new QLineEdit(QString::fromStdString(view->name), parent);
        m_properties->addRow(tr("Name:"), name);
        connect(name, &QLineEdit::editingFinished, this, [name, edit, later] {
            const std::string text = name->text().trimmed().toStdString();
            later(edit([text](DrawingView& each) { each.name = text; }), tr("Rename view"));
        });
        auto* label = new QLineEdit(QString::fromStdString(view->label), parent);
        label->setPlaceholderText(tr("e.g. A (1:2)"));
        m_properties->addRow(tr("Label under it:"), label);
        connect(label, &QLineEdit::editingFinished, this, [label, edit, later] {
            const std::string text = label->text().trimmed().toStdString();
            later(edit([text](DrawingView& each) { each.label = text; }), tr("View label"));
        });
        const bool own = !view->projected();  // where it lies is its own
        if (view->kind == ctrl3d::core::ViewKind::Section || view->kind == ctrl3d::core::ViewKind::Detail ||
            view->kind == ctrl3d::core::ViewKind::Auxiliary) {
            auto* letter = new QLineEdit(QString::fromStdString(view->letter), parent);
            letter->setMaxLength(3);
            m_properties->addRow(tr("Letter:"), letter);
            connect(letter, &QLineEdit::editingFinished, this, [letter, edit, later] {
                const std::string text = letter->text().trimmed().toUpper().toStdString();
                if (!text.empty()) {
                    later(edit([text](DrawingView& each) { each.letter = text; }), tr("View letter"));
                }
            });
        }
        if (view->kind == ctrl3d::core::ViewKind::Section || view->kind == ctrl3d::core::ViewKind::Auxiliary) {
            auto* flip = new QCheckBox(tr("Look the other way"), parent);
            flip->setChecked(view->flip);
            m_properties->addRow(flip);
            connect(flip, &QCheckBox::toggled, this, [edit, later](bool on) {
                later(edit([on](DrawingView& each) { each.flip = on; }), tr("Section direction"));
            });
        }
        if (view->kind == ctrl3d::core::ViewKind::Section && !view->half && !view->aligned) {
            // Whole, its cut face alone (removed), or that face turned onto the parent (revolved).
            auto* shows = new QComboBox(parent);
            shows->addItem(tr("The section and what lies behind it"));
            shows->addItem(tr("Only the cut face (removed section)"));
            if (view->jogs.empty()) {
                shows->addItem(tr("The cut face turned onto the view (revolved section)"));
            }
            shows->setCurrentIndex(view->revolved ? 2 : view->profileOnly ? 1 : 0);
            m_properties->addRow(tr("Shows:"), shows);
            connect(shows, &QComboBox::currentIndexChanged, this, [this, edit, later](int index) {
                const std::string next = ctrl3d::core::nextViewLetter(m_document.drawing());
                later(edit([index, next](DrawingView& each) {
                          each.profileOnly = index >= 1;
                          const bool revolved = index == 2;
                          if (revolved && !each.revolved) {
                              each.letter.clear();
                          } else if (!revolved && each.revolved && each.letter.empty()) {
                              each.letter = next;
                          }
                          each.revolved = revolved;
                      }),
                      tr("Section"));
            });
        }
        if (view->kind == ctrl3d::core::ViewKind::Detail) {
            auto* radius = new QDoubleSpinBox(parent);
            radius->setRange(0.1, 10000.0);
            radius->setDecimals(1);
            radius->setSuffix(QStringLiteral(" mm"));
            radius->setValue(view->detailRadius);
            radius->setKeyboardTracking(false);
            m_properties->addRow(tr("Circle radius:"), radius);
            connect(radius, &QDoubleSpinBox::valueChanged, this, [edit, later](double value) {
                later(edit([value](DrawingView& each) { each.detailRadius = value; }), tr("Detail size"));
            });
        }
        if (view->kind == ctrl3d::core::ViewKind::Flat) {
            auto* table = new QCheckBox(tr("Bend table"), parent);
            table->setChecked(view->bendTable);
            m_properties->addRow(table);
            connect(table, &QCheckBox::toggled, this, [edit, later](bool on) {
                later(edit([on](DrawingView& each) { each.bendTable = on; }), tr("Bend table"));
            });
        }
        if (own) {
            if (view->parent == 0) {
                auto* model = new QLabel(QFileInfo(QString::fromStdString(view->source)).fileName(), parent);
                model->setToolTip(QString::fromStdString(view->source));
                m_properties->addRow(tr("Model:"), model);
            }
        }
        if (own && view->kind == ctrl3d::core::ViewKind::Model) {
            auto* direction = new QComboBox(parent);
            const std::string current = ctrl3d::core::orientationName(view->orientation);
            for (const char* each : orientationNames()) {
                direction->addItem(orientationText(each), QString::fromLatin1(each));
            }
            if (current.empty()) {
                direction->addItem(orientationText(""), QString());
            }
            direction->setCurrentIndex(std::max(0, direction->findData(QString::fromStdString(current))));
            m_properties->addRow(tr("Seen from:"), direction);
            connect(direction, &QComboBox::currentIndexChanged, this, [direction, edit, later] {
                const auto orientation = ctrl3d::core::namedOrientation(direction->currentData().toString().toStdString());
                if (orientation) {
                    later(edit([o = *orientation](DrawingView& each) { each.orientation = o; }), tr("View direction"));
                }
            });
        }
        if (own) {
            const auto [width, height] = drawing.sheets[static_cast<std::size_t>(sheetIndex)].size();
            auto* x = millimetres(view->position.x, 0.0, width, parent);
            auto* y = millimetres(view->position.y, 0.0, height, parent);
            m_properties->addRow(tr("Middle x:"), x);
            m_properties->addRow(tr("Middle y:"), y);
            connect(x, &QDoubleSpinBox::valueChanged, this, [edit, later](double value) {
                later(edit([value](DrawingView& each) { each.position.x = value; }), tr("Move view"));
            });
            connect(y, &QDoubleSpinBox::valueChanged, this, [edit, later](double value) {
                later(edit([value](DrawingView& each) { each.position.y = value; }), tr("Move view"));
            });
        } else {
            const DrawingView* from = drawing.findView(view->parent);
            m_properties->addRow(tr("Projected from:"),
                                 new QLabel(from != nullptr && !from->name.empty() ? QString::fromStdString(from->name)
                                                                                   : tr("View %1").arg(view->parent),
                                            parent));
            auto* distance = millimetres(view->offset, 1.0, 2000.0, parent);
            m_properties->addRow(tr("Distance:"), distance);
            connect(distance, &QDoubleSpinBox::valueChanged, this, [edit, later](double value) {
                later(edit([value](DrawingView& each) { each.offset = value; }), tr("Move view"));
            });
        }
        QComboBox* scale = scaleCombo(view->scale > 0.0 ? view->scale : 0.0, 1.0, true, parent);
        m_properties->addRow(tr("Scale:"), scale);
        connect(scale, &QComboBox::currentIndexChanged, this, [scale, edit, later] {
            const QList<QVariant> pair = scale->currentData().toList();
            const double value = pair.size() == 2 ? pair[0].toDouble() / pair[1].toDouble() : 0.0;
            later(edit([value](DrawingView& each) { each.scale = value; }), tr("View scale"));
        });
        auto* hidden = new QCheckBox(tr("Hidden edges"), parent);
        hidden->setChecked(view->hiddenLines);
        m_properties->addRow(hidden);
        connect(hidden, &QCheckBox::toggled, this, [edit, later](bool on) {
            later(edit([on](DrawingView& each) { each.hiddenLines = on; }), tr("Hidden edges"));
        });
        auto* tangent = new QCheckBox(tr("Tangent edges"), parent);
        tangent->setChecked(view->tangentLines);
        m_properties->addRow(tangent);
        connect(tangent, &QCheckBox::toggled, this, [edit, later](bool on) {
            later(edit([on](DrawingView& each) { each.tangentLines = on; }), tr("Tangent edges"));
        });
        if (!view->breaks.empty()) {
            auto* unbreak = new QPushButton(tr("Remove Breaks (%1)").arg(view->breaks.size()), parent);
            m_properties->addRow(unbreak);
            connect(unbreak, &QPushButton::clicked, this, [edit, later] {
                later(edit([](DrawingView& each) { each.breaks.clear(); }), tr("Break view"));
            });
        }
        auto* centres = new QCheckBox(tr("Centre marks"), parent);
        centres->setChecked(view->centreMarks);
        m_properties->addRow(centres);
        connect(centres, &QCheckBox::toggled, this, [edit, later](bool on) {
            later(edit([on](DrawingView& each) { each.centreMarks = on; }), tr("Centre marks"));
        });
        auto* axes = new QCheckBox(tr("Centre lines"), parent);
        axes->setChecked(view->centreLines);
        axes->setToolTip(tr("The axes of holes, shafts and bosses seen from the side (ISO 128-2)"));
        m_properties->addRow(axes);
        connect(axes, &QCheckBox::toggled, this, [edit, later](bool on) {
            later(edit([on](DrawingView& each) { each.centreLines = on; }), tr("Centre lines"));
        });
        auto* overshoot = new QDoubleSpinBox(parent);
        overshoot->setRange(0.0, 20.0);
        overshoot->setDecimals(1);
        overshoot->setSingleStep(0.5);
        overshoot->setSuffix(QStringLiteral(" mm"));
        overshoot->setSpecialValueText(tr("Usual"));
        overshoot->setValue(view->centreOvershoot);
        overshoot->setToolTip(tr("How far centre marks and centre lines reach past circles and outlines, on the paper"));
        m_properties->addRow(tr("Centre lines past:"), overshoot);
        connect(overshoot, &QDoubleSpinBox::editingFinished, this, [overshoot, edit, later] {
            const double past = overshoot->value();
            later(edit([past](DrawingView& each) { each.centreOvershoot = past; }), tr("Centre lines"));
        });
        if (!view->hiddenCentres.empty()) {
            auto* bring = new QPushButton(tr("Show Hidden Centre Marks (%1)").arg(view->hiddenCentres.size()), parent);
            m_properties->addRow(bring);
            connect(bring, &QPushButton::clicked, this, [edit, later] {
                later(edit([](DrawingView& each) { each.hiddenCentres.clear(); }), tr("Show centres"));
            });
        }
        if (view->kind == ctrl3d::core::ViewKind::Section || !view->brokenOuts.empty()) {
            auto* hatching = new QPushButton(tr("Hatching..."), parent);
            hatching->setObjectName(QStringLiteral("hatching"));
            m_properties->addRow(hatching);
            const ViewId id = view->id;
            connect(hatching, &QPushButton::clicked, this, [this, id] { editHatching(id); });
        }
        if (view->kind == ctrl3d::core::ViewKind::Model && m_document.drawing().viewSource(*view).ends_with(".ctrl3dasm")) {
            auto* explode = new QPushButton(view->explode.empty() ? tr("Explode...") : tr("Explode (%1)...").arg(view->explode.size()), parent);
            explode->setObjectName(QStringLiteral("explode"));
            m_properties->addRow(explode);
            const ViewId id = view->id;
            connect(explode, &QPushButton::clicked, this, [this, id] { editExplode(id); });
            auto* positions = new QPushButton(view->alternates.empty() ? tr("Positions...") : tr("Positions (%1)...").arg(view->alternates.size()), parent);
            positions->setObjectName(QStringLiteral("positions"));
            positions->setToolTip(tr("The pose the view shows and other positions drawn over it in double chain lines"));
            m_properties->addRow(positions);
            connect(positions, &QPushButton::clicked, this, [this, id] { editPositions(id); });
        }
        if (view->crop.size() >= 3) {
            auto* uncrop = new QPushButton(tr("Remove Crop"), parent);
            m_properties->addRow(uncrop);
            connect(uncrop, &QPushButton::clicked, this, [edit, later] {
                later(edit([](DrawingView& each) { each.crop.clear(); }), tr("Crop view"));
            });
        }
        if (!view->brokenOuts.empty()) {
            auto* broken = new QPushButton(tr("Remove Broken-out Section (%1)").arg(view->brokenOuts.size()), parent);
            m_properties->addRow(broken);
            connect(broken, &QPushButton::clicked, this, [edit, later] {
                later(edit([](DrawingView& each) {
                          if (!each.brokenOuts.empty()) {
                              each.brokenOuts.pop_back();
                          }
                      }),
                      tr("Remove broken-out section"));
            });
        }
        auto* remove = new QPushButton(Icons::get("trash"), tr("Delete View"), parent);
        m_properties->addRow(remove);
        connect(remove, &QPushButton::clicked, this, [this, id] {
            QMetaObject::invokeMethod(this, [this, id] { removeDrawingView(id); }, Qt::QueuedConnection);
        });
        return;
    }

    // The sheet.
    const Sheet& sheet = drawing.sheets[static_cast<std::size_t>(sheetIndex)];
    const auto onSheet = [sheetIndex](std::function<void(Sheet&)> change) {
        return [sheetIndex, change = std::move(change)](Drawing& changed) {
            if (sheetIndex < static_cast<int>(changed.sheets.size())) {
                change(changed.sheets[static_cast<std::size_t>(sheetIndex)]);
            }
        };
    };
    auto* name = new QLineEdit(QString::fromStdString(sheet.name), parent);
    m_properties->addRow(tr("Sheet:"), name);
    connect(name, &QLineEdit::editingFinished, this, [name, onSheet, later] {
        const std::string text = name->text().trimmed().toStdString();
        if (!text.empty()) {
            later(onSheet([text](Sheet& each) { each.name = text; }), tr("Rename sheet"));
        }
    });
    auto* format = new QComboBox(parent);
    for (int f = 0; f <= static_cast<int>(SheetFormat::Custom); ++f) {
        format->addItem(f == static_cast<int>(SheetFormat::Custom) ? tr("Custom")
                                                                   : QString::fromLatin1(ctrl3d::core::toString(static_cast<SheetFormat>(f))));
    }
    format->setCurrentIndex(static_cast<int>(sheet.format));
    m_properties->addRow(tr("Paper:"), format);
    connect(format, &QComboBox::currentIndexChanged, this, [onSheet, later](int index) {
        later(onSheet([index](Sheet& each) {
                  const auto before = each.size();
                  each.format = static_cast<SheetFormat>(index);
                  if (each.format == SheetFormat::Custom && each.customWidth <= 0.0) {
                      const auto size = ctrl3d::core::sheetSize(SheetFormat::A3, true);
                      each.customWidth = size[0];
                      each.customHeight = size[1];
                      each.landscape = true;
                  }
                  ctrl3d::core::fitViewsToPaper(each, before);
              }),
              tr("Paper"));
    });
    if (sheet.format == SheetFormat::Custom) {
        auto* width = millimetres(sheet.customWidth, 50.0, 5000.0, parent);
        auto* height = millimetres(sheet.customHeight, 50.0, 5000.0, parent);
        m_properties->addRow(tr("Width:"), width);
        m_properties->addRow(tr("Height:"), height);
        connect(width, &QDoubleSpinBox::valueChanged, this, [onSheet, later](double value) {
            later(onSheet([value](Sheet& each) {
                      const auto before = each.size();
                      each.customWidth = value;
                      ctrl3d::core::fitViewsToPaper(each, before);
                  }),
                  tr("Paper"));
        });
        connect(height, &QDoubleSpinBox::valueChanged, this, [onSheet, later](double value) {
            later(onSheet([value](Sheet& each) {
                      const auto before = each.size();
                      each.customHeight = value;
                      ctrl3d::core::fitViewsToPaper(each, before);
                  }),
                  tr("Paper"));
        });
    } else {
        auto* landscape = new QCheckBox(tr("Landscape"), parent);
        landscape->setChecked(sheet.landscape);
        m_properties->addRow(landscape);
        connect(landscape, &QCheckBox::toggled, this, [onSheet, later](bool on) {
            later(onSheet([on](Sheet& each) {
                      const auto before = each.size();
                      each.landscape = on;
                      ctrl3d::core::fitViewsToPaper(each, before);
                  }),
                  tr("Paper"));
        });
    }
    QComboBox* scale = scaleCombo(sheet.scaleNumerator, sheet.scaleDenominator, false, parent);
    m_properties->addRow(tr("Scale:"), scale);
    connect(scale, &QComboBox::currentIndexChanged, this, [scale, onSheet, later] {
        const QList<QVariant> pair = scale->currentData().toList();
        if (pair.size() == 2) {
            const double numerator = pair[0].toDouble(), denominator = pair[1].toDouble();
            later(onSheet([numerator, denominator](Sheet& each) {
                      each.scaleNumerator = numerator;
                      each.scaleDenominator = denominator;
                  }),
                  tr("Sheet scale"));
        }
    });
    auto* standard = new QComboBox(parent);
    for (int s = 0; s <= static_cast<int>(DrawingStandard::JIS); ++s) {
        standard->addItem(standardText(static_cast<DrawingStandard>(s)));
    }
    standard->setCurrentIndex(static_cast<int>(sheet.standard));
    m_properties->addRow(tr("Standard:"), standard);
    connect(standard, &QComboBox::currentIndexChanged, this, [onSheet, later](int index) {
        later(onSheet([index](Sheet& each) {
                  const auto to = static_cast<DrawingStandard>(index);
                  // The projection follows the standard when it was the old standard's own.
                  if (each.projection == ctrl3d::core::defaultProjection(each.standard)) {
                      each.setProjection(ctrl3d::core::defaultProjection(to));
                  }
                  each.standard = to;
              }),
              tr("Drawing standard"));
    });
    auto* projection = new QComboBox(parent);
    projection->addItem(tr("First angle"));
    projection->addItem(tr("Third angle"));
    projection->setCurrentIndex(sheet.projection == Projection::FirstAngle ? 0 : 1);
    m_properties->addRow(tr("Projection:"), projection);
    connect(projection, &QComboBox::currentIndexChanged, this, [onSheet, later](int index) {
        later(onSheet([index](Sheet& each) {
                  each.setProjection(index == 0 ? Projection::FirstAngle : Projection::ThirdAngle);
              }),
              tr("Projection"));
    });
    // One's own over the standard's.
    const auto ownWidth = [&](double value, double top) {
        auto* spin = new QDoubleSpinBox(parent);
        spin->setRange(0.0, top);
        spin->setDecimals(2);
        spin->setSingleStep(0.05);
        spin->setSuffix(QStringLiteral(" mm"));
        spin->setSpecialValueText(tr("By the standard"));
        spin->setValue(value);
        spin->setKeyboardTracking(false);
        return spin;
    };
    auto* thick = ownWidth(sheet.lineThick, 2.0);
    m_properties->addRow(tr("Visible edges:"), thick);
    connect(thick, &QDoubleSpinBox::valueChanged, this, [onSheet, later](double value) {
        later(onSheet([value](Sheet& each) { each.lineThick = value; }), tr("Line widths"));
    });
    auto* thin = ownWidth(sheet.lineThin, 1.0);
    m_properties->addRow(tr("Thin lines:"), thin);
    connect(thin, &QDoubleSpinBox::valueChanged, this, [onSheet, later](double value) {
        later(onSheet([value](Sheet& each) { each.lineThin = value; }), tr("Line widths"));
    });
    auto* lettering = ownWidth(sheet.textHeight, 10.0);
    m_properties->addRow(tr("Lettering:"), lettering);
    connect(lettering, &QDoubleSpinBox::valueChanged, this, [onSheet, later](double value) {
        later(onSheet([value](Sheet& each) { each.textHeight = value; }), tr("Lettering"));
    });
    auto* decimal = new QComboBox(parent);
    decimal->addItem(tr("By the standard"));
    decimal->addItem(tr("Comma (12,5)"));
    decimal->addItem(tr("Point (12.5)"));
    decimal->setCurrentIndex(sheet.decimalSign);
    m_properties->addRow(tr("Decimal sign:"), decimal);
    connect(decimal, &QComboBox::currentIndexChanged, this, [onSheet, later](int index) {
        later(onSheet([index](Sheet& each) { each.decimalSign = index; }), tr("Decimal sign"));
    });
    auto* arrows = new QComboBox(parent);
    arrows->addItem(tr("By the standard"));
    arrows->addItem(tr("Filled arrowheads"));
    arrows->addItem(tr("Open arrowheads"));
    arrows->addItem(tr("Oblique strokes"));
    arrows->addItem(tr("Dots"));
    arrows->setCurrentIndex(sheet.arrowKind);
    m_properties->addRow(tr("Dimension line ends:"), arrows);
    connect(arrows, &QComboBox::currentIndexChanged, this, [onSheet, later](int index) {
        later(onSheet([index](Sheet& each) { each.arrowKind = index; }), tr("Dimension line ends"));
    });
    auto* fits = new QCheckBox(tr("Fit table"), parent);
    fits->setChecked(sheet.fitTable);
    fits->setToolTip(tr("A table of the fits (ISO 286) of the sheet's dimensions with their limit deviations"));
    m_properties->addRow(fits);
    connect(fits, &QCheckBox::toggled, this, [onSheet, later](bool on) {
        later(onSheet([on](Sheet& each) { each.fitTable = on; }), tr("Fit table"));
    });
    auto* byMaterial = new QCheckBox(tr("Hatch by material"), parent);
    byMaterial->setChecked(sheet.hatchByMaterial);
    byMaterial->setToolTip(tr("Cut faces hatched by their material (steel, bronze, aluminium, plastic, rubber, wood) "
                              "instead of all alike (ISO 128-50)"));
    m_properties->addRow(byMaterial);
    connect(byMaterial, &QCheckBox::toggled, this, [onSheet, later](bool on) {
        later(onSheet([on](Sheet& each) { each.hatchByMaterial = on; }), tr("Hatching"));
    });
    auto* partsList = new QCheckBox(tr("Parts list"), parent);
    partsList->setChecked(sheet.partsList);
    m_properties->addRow(partsList);
    connect(partsList, &QCheckBox::toggled, this, [onSheet, later](bool on) {
        later(onSheet([on](Sheet& each) { each.partsList = on; }), tr("Parts list"));
    });
    if (sheet.partsList) {
        auto* edit = new QPushButton(tr("Edit Parts List..."), parent);
        m_properties->addRow(edit);
        connect(edit, &QPushButton::clicked, this, [this, sheetIndex] { editPartsList(static_cast<int>(sheetIndex)); });
    }
    for (const auto& table : sheet.tables) {
        auto* edit = new QPushButton(tr("Table %1...").arg(table.id), parent);
        m_properties->addRow(edit);
        const int id = table.id;
        connect(edit, &QPushButton::clicked, this, [this, id] { editTable(id); });
    }
    auto* heading = new QLabel(QStringLiteral("<b>%1</b>").arg(tr("Title block")), parent);
    m_properties->addRow(heading);
    {
        // Its layout: the standard's, one after a standard, or one's own made in the editor.
        auto* row = new QWidget(parent);
        auto* line = new QHBoxLayout(row);
        line->setContentsMargins(0, 0, 0, 0);
        auto* layouts = new QComboBox(row);
        const auto presets = ctrl3d::core::titleLayoutPresets();
        layouts->addItem(tr("By the standard (%1)").arg(QString::fromStdString(ctrl3d::core::defaultTitleLayout(sheet.standard).name)));
        for (const auto& preset : presets) {
            layouts->addItem(QString::fromStdString(preset.name));
        }
        const auto& own = sheet.titleBlock.layout;
        if (own.cells.empty()) {
            layouts->setCurrentIndex(0);
        } else {
            int index = -1;
            for (std::size_t i = 0; i < presets.size(); ++i) {
                if (presets[i].name == own.name && presets[i].cells.size() == own.cells.size()) {
                    index = static_cast<int>(i) + 1;
                }
            }
            if (index < 0) {
                layouts->addItem(QString::fromStdString(own.name.empty() ? tr("Own").toStdString() : own.name));
                index = layouts->count() - 1;
            }
            layouts->setCurrentIndex(index);
        }
        line->addWidget(layouts, 1);
        auto* edit = new QPushButton(tr("Edit..."), row);
        edit->setToolTip(tr("Title Block Editor: boxes, captions, lettering, a logo and templates"));
        line->addWidget(edit);
        m_properties->addRow(tr("Layout:"), row);
        connect(layouts, &QComboBox::activated, this, [onSheet, later, presets](int index) {
            if (index > static_cast<int>(presets.size())) {
                return;  // one's own, as it is
            }
            later(onSheet([index, presets](Sheet& each) {
                      const auto logo = each.titleBlock.layout;
                      each.titleBlock.layout = index == 0 ? ctrl3d::core::TitleLayout{} : presets[static_cast<std::size_t>(index - 1)];
                      if (index != 0) {
                          each.titleBlock.layout.logoPng = logo.logoPng;
                          each.titleBlock.layout.logoRgb = logo.logoRgb;
                          each.titleBlock.layout.logoWidth = logo.logoWidth;
                          each.titleBlock.layout.logoHeight = logo.logoHeight;
                      }
                  }),
                  tr("Title block layout"));
        });
        connect(edit, &QPushButton::clicked, this, [this] { editTitleBlock(); });
    }
    // The fields: the usual ones, then those of one's own the layout has boxes for.
    std::vector<std::string> keys(titleKeys().begin(), titleKeys().end());
    if (!sheet.titleBlock.layout.cells.empty()) {
        for (const auto& cell : sheet.titleBlock.layout.cells) {
            static const std::set<std::string> made{"", "scale", "format", "sheet", "projection", "logo"};
            if (!made.count(cell.field) && std::find(keys.begin(), keys.end(), cell.field) == keys.end()) {
                keys.push_back(cell.field);
            }
        }
    }
    for (const std::string& key : keys) {
        const auto it = sheet.titleBlock.fields.find(key);
        auto* field = new QLineEdit(it != sheet.titleBlock.fields.end() ? QString::fromStdString(it->second) : QString(), parent);
        if (key == "material" || key == "mass") {
            field->setPlaceholderText(tr("from the model"));
        }
        QString shown = titleCaption(key);
        for (const auto& cell : sheet.titleBlock.layout.cells) {
            if (cell.field == key && !cell.caption.empty() && cell.caption != "-") {
                shown = QString::fromStdString(cell.caption);
            }
        }
        m_properties->addRow(shown + QLatin1Char(':'), field);
        connect(field, &QLineEdit::editingFinished, this, [field, key, onSheet, later, this] {
            const std::string text = field->text().trimmed().toStdString();
            const Drawing& now = m_document.drawing();
            if (m_sheet < static_cast<int>(now.sheets.size())) {
                const auto& fields = now.sheets[static_cast<std::size_t>(m_sheet)].titleBlock.fields;
                const auto found = fields.find(key);
                if ((found == fields.end() ? std::string() : found->second) == text) {
                    return;  // left without a change
                }
            }
            later(onSheet([key, text](Sheet& each) {
                      if (text.empty()) {
                          each.titleBlock.fields.erase(key);
                      } else {
                          each.titleBlock.fields[key] = text;
                      }
                  }),
                  tr("Title block"));
        });
    }
    // The revision table: a row a revision, edited in place.
    m_properties->addRow(new QLabel(QStringLiteral("<b>%1</b>").arg(tr("Revisions")), parent));
    auto* revisions = new QTableWidget(static_cast<int>(sheet.revisions.size()), 4, parent);
    revisions->setObjectName(QStringLiteral("revisionTable"));
    revisions->setHorizontalHeaderLabels({tr("Rev."), tr("Description"), tr("Date"), tr("Approved")});
    revisions->verticalHeader()->setVisible(false);
    revisions->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    revisions->setColumnWidth(0, 40);
    revisions->setMinimumHeight(110);
    for (std::size_t i = 0; i < sheet.revisions.size(); ++i) {
        const auto& r = sheet.revisions[i];
        int column = 0;
        for (const std::string* value : {&r.letter, &r.description, &r.date, &r.by}) {
            revisions->setItem(static_cast<int>(i), column++, new QTableWidgetItem(QString::fromStdString(*value)));
        }
    }
    m_properties->addRow(revisions);
    connect(revisions, &QTableWidget::itemChanged, this, [onSheet, later](QTableWidgetItem* item) {
        const int row = item->row(), column = item->column();
        const std::string text = item->text().trimmed().toStdString();
        later(onSheet([row, column, text](Sheet& each) {
                  if (row < 0 || row >= static_cast<int>(each.revisions.size())) {
                      return;
                  }
                  auto& r = each.revisions[static_cast<std::size_t>(row)];
                  std::string* fields[] = {&r.letter, &r.description, &r.date, &r.by};
                  *fields[column] = text;
              }),
              tr("Revision"));
    });
    auto* revisionButtons = new QWidget(parent);
    auto* revisionLine = new QHBoxLayout(revisionButtons);
    revisionLine->setContentsMargins(0, 0, 0, 0);
    auto* addRevision = new QPushButton(tr("Add Revision"), revisionButtons);
    auto* removeRevision = new QPushButton(tr("Remove"), revisionButtons);
    revisionLine->addWidget(addRevision);
    revisionLine->addWidget(removeRevision);
    m_properties->addRow(revisionButtons);
    connect(addRevision, &QPushButton::clicked, this, [this, onSheet, later] {
        bool ok = false;
        const QString what = QInputDialog::getText(this, tr("Add Revision"), tr("What was changed:"), QLineEdit::Normal, QString(), &ok);
        if (!ok || what.trimmed().isEmpty()) {
            return;
        }
        const std::string description = what.trimmed().toStdString();
        const std::string date = QDate::currentDate().toString(Qt::ISODate).toStdString();
        const std::string by = m_settings.drawingAuthor.toStdString();
        later(onSheet([description, date, by](Sheet& each) {
                  each.revisions.push_back({ctrl3d::core::nextRevisionLetter(each), description, date, by});
              }),
              tr("Add revision"));
    });
    connect(removeRevision, &QPushButton::clicked, this, [revisions, onSheet, later] {
        const int row = revisions->currentRow();
        if (row < 0) {
            return;
        }
        later(onSheet([row](Sheet& each) {
                  if (row < static_cast<int>(each.revisions.size())) {
                      each.revisions.erase(each.revisions.begin() + row);
                  }
              }),
              tr("Remove revision"));
    });
}

void MainWindow::editTitleBlock() {
    if (!isDrawing() || m_sheet < 0 || m_sheet >= static_cast<int>(m_document.drawing().sheets.size())) {
        return;
    }
    if (!m_drawingBuilder) {
        refreshDrawingBuilder();
    }
    const Sheet sheet = m_document.drawing().sheets[static_cast<std::size_t>(m_sheet)];
    TitleBlockDialog dialog(
        sheet, [this](const Drawing& drawing) { return m_drawingBuilder->draw(drawing, 0); },
        [](const std::string& key) { return titleCaption(key); }, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const ctrl3d::core::TitleLayout layout = dialog.layout();
    if (dialog.forNewDrawings()) {
        m_settings.drawingTitleLayout = QString::fromStdString(ctrl3d::io::titleLayoutToJson(layout));
        m_settings.save();
    }
    Drawing drawing = m_document.drawing();
    if (m_sheet < static_cast<int>(drawing.sheets.size())) {
        drawing.sheets[static_cast<std::size_t>(m_sheet)].titleBlock.layout = layout;
        commitDrawing(std::move(drawing), tr("Title block layout"));
    }
}

void MainWindow::autoDimension(bool ordinate) {
    if (!isDrawing()) {
        return;
    }
    const ViewId id = m_drawingView;
    Drawing drawing = m_document.drawing();
    const DrawingView* view = drawing.findView(id);
    if (view == nullptr) {
        statusBar()->showMessage(tr("Choose a view first."), 4000);
        return;
    }
    const ctrl3d::geom::ProjectedView* seen = m_drawingBuilder->viewProjection(drawing, *view);
    const ctrl3d::geom::SheetPicture picture = m_drawingBuilder->draw(drawing, *drawing.sheetOf(id));
    const auto frame = picture.frames.find(id);
    if (seen == nullptr || frame == picture.frames.end()) {
        statusBar()->showMessage(tr("The view shows nothing to dimension."), 4000);
        return;
    }
    const std::size_t sheet = *drawing.sheetOf(id);
    int added = 0;
    const auto& existing = drawing.sheets[*drawing.sheetOf(id)].annotations;
    for (ctrl3d::core::Annotation annotation : ordinate ? ctrl3d::geom::autoOrdinates(*seen, frame->second, id, existing)
                                                        : ctrl3d::geom::autoDimensions(*seen, frame->second, id, existing)) {
        annotation.id = drawing.nextAnnotationId++;
        drawing.sheets[sheet].annotations.push_back(annotation);
        ++added;
    }
    if (added == 0) {
        statusBar()->showMessage(tr("Nothing to dimension in the view."), 4000);
        return;
    }
    commitDrawing(std::move(drawing), ordinate ? tr("Ordinate dimensions") : tr("Auto dimension"));
    statusBar()->showMessage(tr("%1 dimensions added; drag them where they read best.").arg(added), 6000);
}

void MainWindow::modelDimensions() {
    if (!isDrawing()) {
        return;
    }
    Drawing drawing = m_document.drawing();
    std::vector<ViewId> views;
    if (drawing.findView(m_drawingView) != nullptr) {
        views.push_back(m_drawingView);
    } else if (static_cast<std::size_t>(m_sheet) < drawing.sheets.size()) {
        // No view chosen: every view of the sheet.
        for (const DrawingView& view : drawing.sheets[static_cast<std::size_t>(m_sheet)].views) {
            views.push_back(view.id);
        }
    }
    int added = 0;
    for (const ViewId id : views) {
        for (ctrl3d::core::Annotation annotation : m_drawingBuilder->modelDimensions(drawing, id)) {
            annotation.id = drawing.nextAnnotationId++;
            drawing.sheets[*drawing.sheetOf(id)].annotations.push_back(annotation);
            ++added;
        }
    }
    if (added == 0) {
        statusBar()->showMessage(tr("No dimensions of the model to bring in: the view shows an assembly, no sketch square on, "
                                    "or has them already."),
                                 6000);
        return;
    }
    commitDrawing(std::move(drawing), tr("Model dimensions"));
    statusBar()->showMessage(tr("%1 dimensions of the model added; drag them where they read best.").arg(added), 6000);
}

std::vector<std::pair<ctrl3d::core::GeometricCharacteristic, QString>> MainWindow::geometricCharacteristics() const {
    using G = ctrl3d::core::GeometricCharacteristic;
    return {{G::Straightness, tr("Straightness")},
            {G::Flatness, tr("Flatness")},
            {G::Circularity, tr("Roundness")},
            {G::Cylindricity, tr("Cylindricity")},
            {G::LineProfile, tr("Profile of a line")},
            {G::SurfaceProfile, tr("Profile of a surface")},
            {G::Parallelism, tr("Parallelism")},
            {G::Perpendicularity, tr("Perpendicularity")},
            {G::Angularity, tr("Angularity")},
            {G::Position, tr("Position")},
            {G::Concentricity, tr("Concentricity")},
            {G::Symmetry, tr("Symmetry")},
            {G::CircularRunout, tr("Circular run-out")},
            {G::TotalRunout, tr("Total run-out")}};
}

bool MainWindow::askGeometricTolerance(ctrl3d::core::Annotation& tolerance) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Geometric Tolerance"));
    auto* form = new QFormLayout(&dialog);
    auto* characteristic = new QComboBox(&dialog);
    for (const auto& [value, label] : geometricCharacteristics()) {
        characteristic->addItem(QString::fromUtf8(ctrl3d::core::signOf(value)) + QStringLiteral("  ") + label, static_cast<int>(value));
    }
    characteristic->setCurrentIndex(std::max(0, characteristic->findData(static_cast<int>(tolerance.characteristic))));
    form->addRow(tr("Characteristic:"), characteristic);
    auto* value = new QDoubleSpinBox(&dialog);
    value->setRange(0.0001, 100.0);
    value->setDecimals(4);
    value->setSingleStep(0.01);
    value->setSuffix(QStringLiteral(" mm"));
    value->setValue(tolerance.upper > 0.0 ? tolerance.upper : 0.05);
    form->addRow(tr("Tolerance:"), value);
    auto* zone = new QCheckBox(tr("Cylindrical zone (⌀)"), &dialog);
    zone->setChecked(tolerance.zoneDiameter);
    form->addRow(zone);
    auto* modifier = new QComboBox(&dialog);
    modifier->addItem(tr("None"), QString());
    modifier->addItem(tr("Maximum material (M)"), QStringLiteral("M"));
    modifier->addItem(tr("Least material (L)"), QStringLiteral("L"));
    modifier->setCurrentIndex(std::max(0, modifier->findData(QString::fromStdString(tolerance.modifier))));
    form->addRow(tr("Material condition:"), modifier);
    QString datums;
    for (const std::string& datum : tolerance.datums) {
        datums += (datums.isEmpty() ? QString() : QStringLiteral(" ")) + QString::fromStdString(datum);
    }
    auto* datumField = new QLineEdit(datums, &dialog);
    datumField->setPlaceholderText(tr("e.g. A B C"));
    form->addRow(tr("Datums:"), datumField);
    const auto datumsAllowed = [characteristic, datumField] {
        datumField->setEnabled(
            ctrl3d::core::takesDatums(static_cast<ctrl3d::core::GeometricCharacteristic>(characteristic->currentData().toInt())));
    };
    datumsAllowed();
    connect(characteristic, &QComboBox::currentIndexChanged, &dialog, datumsAllowed);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    tolerance.characteristic = static_cast<ctrl3d::core::GeometricCharacteristic>(characteristic->currentData().toInt());
    tolerance.upper = value->value();
    tolerance.zoneDiameter = zone->isChecked();
    tolerance.modifier = modifier->currentData().toString().toStdString();
    tolerance.datums = datumField->isEnabled() ? splitDatums(datumField->text().toStdString()) : std::vector<std::string>{};
    return true;
}

QString MainWindow::sketchName(ctrl3d::core::SketchShape shape) const {
    switch (shape) {
        case ctrl3d::core::SketchShape::Line: return tr("Line");
        case ctrl3d::core::SketchShape::Polyline: return tr("Polyline");
        case ctrl3d::core::SketchShape::Rectangle: return tr("Rectangle");
        case ctrl3d::core::SketchShape::Circle: return tr("Circle");
        case ctrl3d::core::SketchShape::Arc: return tr("Arc");
        case ctrl3d::core::SketchShape::Text: return tr("Text");
    }
    return tr("Line");
}

void MainWindow::saveDrawingTemplate() {
    if (!isDrawing()) {
        QMessageBox::information(this, tr("Save as Template"), tr("Open a drawing to make a template of it."));
        return;
    }
    QString path = QFileDialog::getSaveFileName(this, tr("Save as Template"),
                                                Settings::templatesFolder() + QLatin1Char('/') + QString::fromStdString(m_document.name()),
                                                tr("Drawing templates (*.ctrl3ddrt)"));
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QStringLiteral(".ctrl3ddrt"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".ctrl3ddrt");
    }
    Document templ(DocumentType::Drawing, m_document.name());
    templ.setDrawing(ctrl3d::core::templateOf(m_document.drawing()));
    std::string error;
    if (!ctrl3d::io::save(templ, path.toStdString(), error)) {
        QMessageBox::warning(this, tr("Save as Template"), QString::fromStdString(error));
        return;
    }
    if (QMessageBox::question(this, tr("Save as Template"), tr("Start new drawings from this template?")) == QMessageBox::Yes) {
        m_settings.drawingTemplate = path;
        m_settings.save();
    }
    statusBar()->showMessage(tr("Template saved: %1").arg(QDir::toNativeSeparators(path)), 6000);
}

void MainWindow::editPartsList(int sheetIndex) {
    const Drawing& current = m_document.drawing();
    if (sheetIndex < 0 || static_cast<std::size_t>(sheetIndex) >= current.sheets.size() || current.sheets[sheetIndex].views.empty()) {
        return;
    }
    const Sheet& sheet = current.sheets[static_cast<std::size_t>(sheetIndex)];
    const DrawingView* listed = current.findView(sheet.listView);
    const auto parts = m_drawingBuilder->partsList(current.viewSource(listed != nullptr ? *listed : sheet.views.front()));
    const auto baseName = [](const std::string& file) {
        const auto slash = file.find_last_of("/\\");
        return slash == std::string::npos ? file : file.substr(slash + 1);
    };
    // Each part's own cells, before any edit.
    std::vector<std::map<std::string, std::string>> base;
    std::set<std::string> propertyKeys;
    for (const auto& part : parts) {
        std::map<std::string, std::string> cells{{"item", std::to_string(part.item)}, {"quantity", std::to_string(part.quantity)},
                                                 {"name", part.name}, {"file", baseName(part.file)}, {"material", part.material}};
        for (const auto& [key, value] : part.properties) {
            cells["prop:" + key] = value;
            propertyKeys.insert("prop:" + key);
        }
        base.push_back(std::move(cells));
    }
    std::map<std::string, std::map<std::string, std::string>> edits;
    std::set<std::string> hidden;
    for (const auto& edit : sheet.partsEdits) {
        for (const auto& part : parts) {
            if (edit.file == part.file || edit.file == baseName(part.file)) {
                for (const auto& [key, value] : edit.cells) {
                    edits[part.file][key] = value;
                }
                if (edit.hidden) {
                    hidden.insert(part.file);
                }
            }
        }
    }
    std::vector<std::map<std::string, std::string>> extra = sheet.partsExtra;

    QDialog dialog(this);
    dialog.setWindowTitle(tr("Parts List"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* tabs = new QTabWidget(&dialog);
    layout->addWidget(tabs);
    // The columns.
    auto* columnsPage = new QWidget(&dialog);
    auto* columnsLayout = new QVBoxLayout(columnsPage);
    auto* columns = new QTableWidget(0, 3, columnsPage);
    columns->setHorizontalHeaderLabels({tr("Shows"), tr("Caption"), tr("Width (mm)")});
    columns->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    columns->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    columns->verticalHeader()->hide();
    QStringList keys{QStringLiteral("item"), QStringLiteral("quantity"), QStringLiteral("name"), QStringLiteral("file"),
                     QStringLiteral("material")};
    for (const std::string& key : propertyKeys) {
        keys << QString::fromStdString(key);
    }
    const auto addColumn = [&](const ctrl3d::core::PartsColumn& column) {
        const int row = columns->rowCount();
        columns->insertRow(row);
        auto* key = new QComboBox(columns);
        key->setEditable(true);
        key->addItems(keys);
        key->setCurrentText(QString::fromStdString(column.key));
        key->setToolTip(tr("item, quantity, name, file, material, prop:Name for a property of the parts, or a name of "
                           "your own for a column filled in by hand"));
        columns->setCellWidget(row, 0, key);
        columns->setItem(row, 1, new QTableWidgetItem(QString::fromStdString(column.caption)));
        columns->setItem(row, 2, new QTableWidgetItem(column.width > 0.0 ? QString::number(column.width) : QString()));
    };
    for (const auto& column : sheet.partsColumns.empty() ? ctrl3d::core::defaultPartsColumns() : sheet.partsColumns) {
        addColumn(column);
    }
    columnsLayout->addWidget(columns);
    auto* columnButtons = new QHBoxLayout;
    auto* addCol = new QPushButton(tr("Add Column"), columnsPage);
    auto* removeCol = new QPushButton(tr("Remove"), columnsPage);
    auto* upCol = new QPushButton(tr("Up"), columnsPage);
    auto* downCol = new QPushButton(tr("Down"), columnsPage);
    for (QPushButton* each : {addCol, removeCol, upCol, downCol}) {
        columnButtons->addWidget(each);
    }
    columnButtons->addStretch();
    columnsLayout->addLayout(columnButtons);
    const auto readColumns = [&] {
        std::vector<ctrl3d::core::PartsColumn> read;
        for (int r = 0; r < columns->rowCount(); ++r) {
            auto* key = qobject_cast<QComboBox*>(columns->cellWidget(r, 0));
            ctrl3d::core::PartsColumn column;
            column.key = key != nullptr ? key->currentText().trimmed().toStdString() : std::string();
            column.caption = columns->item(r, 1) != nullptr ? columns->item(r, 1)->text().trimmed().toStdString() : std::string();
            column.width = columns->item(r, 2) != nullptr ? columns->item(r, 2)->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble() : 0.0;
            if (!column.key.empty()) {
                read.push_back(column);
            }
        }
        return read;
    };
    const auto moveColumn = [&](int by) {
        const int from = columns->currentRow();
        const int to = from + by;
        if (from < 0 || to < 0 || to >= columns->rowCount()) {
            return;
        }
        auto all = readColumns();
        if (static_cast<std::size_t>(std::max(from, to)) >= all.size()) {
            return;
        }
        std::swap(all[static_cast<std::size_t>(from)], all[static_cast<std::size_t>(to)]);
        columns->setRowCount(0);
        for (const auto& column : all) {
            addColumn(column);
        }
        columns->setCurrentCell(to, 1);
    };
    connect(addCol, &QPushButton::clicked, &dialog, [&] { addColumn({"note", "", 0.0}); });
    connect(removeCol, &QPushButton::clicked, &dialog, [&] {
        if (columns->currentRow() >= 0) columns->removeRow(columns->currentRow());
    });
    connect(upCol, &QPushButton::clicked, &dialog, [&] { moveColumn(-1); });
    connect(downCol, &QPushButton::clicked, &dialog, [&] { moveColumn(1); });
    auto* order = new QFormLayout;
    auto* sort = new QComboBox(columnsPage);
    sort->setEditable(true);
    sort->addItem(tr("As in the assembly"), QString());
    for (const QString& key : keys) {
        sort->addItem(key, key);
    }
    sort->setCurrentIndex(std::max(0, sort->findData(QString::fromStdString(sheet.partsSort))));
    if (!sheet.partsSort.empty() && sort->currentIndex() == 0) {
        sort->setCurrentText(QString::fromStdString(sheet.partsSort));
    }
    order->addRow(tr("Sorted by:"), sort);
    auto* descending = new QCheckBox(tr("Descending"), columnsPage);
    descending->setChecked(sheet.partsDescending);
    order->addRow(descending);
    auto* level = new QComboBox(columnsPage);
    level->addItem(tr("A sub-assembly as one line"));
    level->addItem(tr("The parts of sub-assemblies instead (numbered anew)"));
    level->addItem(tr("A sub-assembly's line, then its parts as 2.1, 2.2"));
    level->setCurrentIndex(static_cast<int>(sheet.partsLevel));
    order->addRow(tr("Sub-assemblies:"), level);
    auto* renumber = new QCheckBox(tr("Number the items in the order shown (balloons follow)"), columnsPage);
    renumber->setChecked(sheet.partsRenumber);
    order->addRow(renumber);
    columnsLayout->addLayout(order);
    tabs->addTab(columnsPage, tr("Columns and order"));
    // The lines.
    auto* linesPage = new QWidget(&dialog);
    auto* linesLayout = new QVBoxLayout(linesPage);
    linesLayout->addWidget(new QLabel(tr("Write over a cell to change it on the drawing only; the part's files stay as they are."), linesPage));
    auto* lines = new QTableWidget(linesPage);
    lines->verticalHeader()->hide();
    linesLayout->addWidget(lines);
    std::vector<ctrl3d::core::PartsColumn> shown;
    bool filling = false;
    const auto fillLines = [&] {
        filling = true;
        shown = readColumns();
        lines->clear();
        lines->setColumnCount(static_cast<int>(shown.size()) + 1);
        QStringList headers{tr("Shown")};
        for (const auto& column : shown) {
            headers << QString::fromStdString(column.caption.empty() ? column.key : column.caption);
        }
        lines->setHorizontalHeaderLabels(headers);
        lines->setRowCount(static_cast<int>(parts.size() + extra.size()));
        for (std::size_t r = 0; r < parts.size() + extra.size(); ++r) {
            const bool own = r >= parts.size();
            auto* on = new QTableWidgetItem;
            on->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
            on->setCheckState(own || hidden.count(parts[r].file) == 0 ? Qt::Checked : Qt::Unchecked);
            if (own) {
                on->setFlags(Qt::ItemIsEnabled);
                on->setText(tr("own"));
            }
            lines->setItem(static_cast<int>(r), 0, on);
            for (std::size_t c = 0; c < shown.size(); ++c) {
                const std::string& key = shown[c].key;
                std::string value;
                QFont font = lines->font();
                if (own) {
                    const auto found = extra[r - parts.size()].find(key);
                    value = found == extra[r - parts.size()].end() ? std::string() : found->second;
                } else {
                    const auto& changed = edits[parts[r].file];
                    const auto edited = changed.find(key);
                    const auto found = base[r].find(key);
                    value = edited != changed.end() ? edited->second : found == base[r].end() ? std::string() : found->second;
                    font.setBold(edited != changed.end());
                }
                auto* cell = new QTableWidgetItem(QString::fromStdString(value));
                cell->setFont(font);
                lines->setItem(static_cast<int>(r), static_cast<int>(c) + 1, cell);
            }
        }
        lines->resizeColumnsToContents();
        filling = false;
    };
    connect(lines, &QTableWidget::itemChanged, &dialog, [&](QTableWidgetItem* item) {
        if (filling) {
            return;
        }
        const std::size_t r = static_cast<std::size_t>(item->row());
        if (item->column() == 0) {
            if (r < parts.size()) {
                if (item->checkState() == Qt::Checked) hidden.erase(parts[r].file);
                else hidden.insert(parts[r].file);
            }
            return;
        }
        const std::string& key = shown[static_cast<std::size_t>(item->column() - 1)].key;
        const std::string value = item->text().toStdString();
        if (r >= parts.size()) {
            extra[r - parts.size()][key] = value;
            return;
        }
        const auto found = base[r].find(key);
        const std::string original = found == base[r].end() ? std::string() : found->second;
        if (value == original) {
            edits[parts[r].file].erase(key);
        } else {
            edits[parts[r].file][key] = value;
        }
    });
    auto* lineButtons = new QHBoxLayout;
    auto* addLine = new QPushButton(tr("Add Line of Its Own"), linesPage);
    auto* removeLine = new QPushButton(tr("Remove Line"), linesPage);
    auto* resetLine = new QPushButton(tr("Undo Changes of the Line"), linesPage);
    lineButtons->addWidget(addLine);
    lineButtons->addWidget(removeLine);
    lineButtons->addWidget(resetLine);
    lineButtons->addStretch();
    linesLayout->addLayout(lineButtons);
    connect(addLine, &QPushButton::clicked, &dialog, [&] {
        extra.push_back({{"quantity", "1"}});
        fillLines();
        lines->setCurrentCell(lines->rowCount() - 1, 1);
    });
    connect(removeLine, &QPushButton::clicked, &dialog, [&] {
        const int r = lines->currentRow();
        if (r >= static_cast<int>(parts.size()) && r < static_cast<int>(parts.size() + extra.size())) {
            extra.erase(extra.begin() + (r - static_cast<int>(parts.size())));
            fillLines();
        }
    });
    connect(resetLine, &QPushButton::clicked, &dialog, [&] {
        const int r = lines->currentRow();
        if (r >= 0 && r < static_cast<int>(parts.size())) {
            edits.erase(parts[static_cast<std::size_t>(r)].file);
            hidden.erase(parts[static_cast<std::size_t>(r)].file);
            fillLines();
        }
    });
    tabs->addTab(linesPage, tr("Lines"));
    connect(tabs, &QTabWidget::currentChanged, &dialog, [&](int index) {
        if (index == 1) fillLines();
    });
    fillLines();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::Reset, &dialog);
    layout->addWidget(buttons);
    bool reset = false;
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(buttons->button(QDialogButtonBox::Reset), &QPushButton::clicked, &dialog, [&] {
        reset = true;
        dialog.accept();
    });
    dialog.resize(720, 480);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    if (static_cast<std::size_t>(sheetIndex) >= drawing.sheets.size()) {
        return;
    }
    Sheet& changed = drawing.sheets[static_cast<std::size_t>(sheetIndex)];
    changed.partsList = true;
    if (reset) {
        changed.partsColumns.clear();
        changed.partsSort.clear();
        changed.partsDescending = changed.partsRenumber = false;
        changed.partsLevel = ctrl3d::core::PartsLevel::TopLevel;
        changed.partsEdits.clear();
        changed.partsExtra.clear();
    } else {
        auto read = readColumns();
        const auto standard = ctrl3d::core::defaultPartsColumns();
        const bool usual = read.size() == standard.size() &&
                           std::equal(read.begin(), read.end(), standard.begin(), [](const auto& a, const auto& b) {
                               return a.key == b.key && a.caption.empty() && (a.width == b.width || a.width == 0.0);
                           });
        changed.partsColumns = usual ? std::vector<ctrl3d::core::PartsColumn>{} : read;
        {
            const QString text = sort->currentText().trimmed();
            const int index = sort->findText(text);
            changed.partsSort = index == 0 || text.isEmpty() ? std::string()
                                : index > 0             ? sort->itemData(index).toString().toStdString()
                                                        : text.toStdString();
        }
        changed.partsDescending = descending->isChecked();
        changed.partsRenumber = renumber->isChecked();
        changed.partsLevel = static_cast<ctrl3d::core::PartsLevel>(level->currentIndex());
        changed.partsEdits.clear();
        for (const auto& part : parts) {
            const auto found = edits.find(part.file);
            const bool off = hidden.count(part.file) > 0;
            if ((found != edits.end() && !found->second.empty()) || off) {
                ctrl3d::core::PartsEdit edit;
                edit.file = part.file;
                if (found != edits.end()) edit.cells = found->second;
                edit.hidden = off;
                changed.partsEdits.push_back(std::move(edit));
            }
        }
        changed.partsExtra.clear();
        for (auto& line : extra) {
            std::erase_if(line, [](const auto& each) { return each.second.empty(); });
            if (!line.empty()) changed.partsExtra.push_back(line);
        }
    }
    commitDrawing(std::move(drawing), tr("Parts list"));
}

void MainWindow::editTable(int id) {
    const ctrl3d::core::DrawingTable* found = nullptr;
    for (const Sheet& sheet : m_document.drawing().sheets) {
        for (const auto& table : sheet.tables) {
            if (table.id == id) found = &table;
        }
    }
    if (found == nullptr) {
        return;
    }
    const ctrl3d::core::DrawingTable original = *found;
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Table %1").arg(id));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    auto* x = new QDoubleSpinBox(&dialog);
    auto* y = new QDoubleSpinBox(&dialog);
    for (QDoubleSpinBox* each : {x, y}) {
        each->setRange(0.0, 2000.0);
        each->setDecimals(1);
        each->setSuffix(QStringLiteral(" mm"));
    }
    x->setValue(original.at.x);
    y->setValue(original.at.y);
    auto* where = new QWidget(&dialog);
    auto* whereLayout = new QHBoxLayout(where);
    whereLayout->setContentsMargins(0, 0, 0, 0);
    whereLayout->addWidget(x);
    whereLayout->addWidget(y);
    form->addRow(tr("Lower left corner:"), where);
    auto* height = new QDoubleSpinBox(&dialog);
    height->setRange(3.0, 50.0);
    height->setSuffix(QStringLiteral(" mm"));
    height->setValue(original.rowHeight);
    form->addRow(tr("Row height:"), height);
    auto* header = new QCheckBox(tr("First row is the header"), &dialog);
    header->setChecked(original.header);
    form->addRow(header);
    layout->addLayout(form);
    std::size_t n = 0;
    for (const auto& row : original.cells) {
        n = std::max(n, row.size());
    }
    // The first row of the grid holds the columns' widths.
    auto* grid = new QTableWidget(static_cast<int>(original.cells.size()) + 1, static_cast<int>(std::max<std::size_t>(n, 1)), &dialog);
    QStringList rows{tr("Width")};
    for (std::size_t r = 0; r < original.cells.size(); ++r) {
        rows << QString::number(r + 1);
    }
    grid->setVerticalHeaderLabels(rows);
    for (int c = 0; c < grid->columnCount(); ++c) {
        const double width = static_cast<std::size_t>(c) < original.widths.size() ? original.widths[static_cast<std::size_t>(c)] : 25.0;
        grid->setItem(0, c, new QTableWidgetItem(QString::number(width)));
        for (std::size_t r = 0; r < original.cells.size(); ++r) {
            const auto& cells = original.cells[r];
            grid->setItem(static_cast<int>(r) + 1, c,
                          new QTableWidgetItem(static_cast<std::size_t>(c) < cells.size() ? QString::fromStdString(cells[static_cast<std::size_t>(c)]) : QString()));
        }
    }
    grid->setMinimumSize(560, 240);
    layout->addWidget(grid);
    layout->addWidget(new QLabel(tr("$PRP:\"Name\" in a cell writes a property of the sheet's model."), &dialog));
    auto* edit = new QHBoxLayout;
    auto* addRow = new QPushButton(tr("Add Row"), &dialog);
    auto* removeRow = new QPushButton(tr("Remove Row"), &dialog);
    auto* addColumn = new QPushButton(tr("Add Column"), &dialog);
    auto* removeColumn = new QPushButton(tr("Remove Column"), &dialog);
    for (QPushButton* each : {addRow, removeRow, addColumn, removeColumn}) {
        edit->addWidget(each);
    }
    edit->addStretch();
    layout->addLayout(edit);
    connect(addRow, &QPushButton::clicked, &dialog, [grid] {
        grid->insertRow(grid->rowCount());
        grid->setVerticalHeaderItem(grid->rowCount() - 1, new QTableWidgetItem(QString::number(grid->rowCount() - 1)));
    });
    connect(removeRow, &QPushButton::clicked, &dialog, [grid] {
        if (grid->currentRow() > 0 && grid->rowCount() > 2) grid->removeRow(grid->currentRow());
    });
    connect(addColumn, &QPushButton::clicked, &dialog, [grid] {
        grid->insertColumn(grid->columnCount());
        grid->setItem(0, grid->columnCount() - 1, new QTableWidgetItem(QStringLiteral("25")));
    });
    connect(removeColumn, &QPushButton::clicked, &dialog, [grid] {
        if (grid->currentColumn() >= 0 && grid->columnCount() > 1) grid->removeColumn(grid->currentColumn());
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    auto* remove = buttons->addButton(tr("Delete Table"), QDialogButtonBox::DestructiveRole);
    layout->addWidget(buttons);
    bool removed = false;
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(remove, &QPushButton::clicked, &dialog, [&] {
        removed = true;
        dialog.accept();
    });
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    for (Sheet& sheet : drawing.sheets) {
        if (removed) {
            std::erase_if(sheet.tables, [id](const auto& t) { return t.id == id; });
            continue;
        }
        for (auto& table : sheet.tables) {
            if (table.id != id) {
                continue;
            }
            table.at = {x->value(), y->value()};
            table.rowHeight = height->value();
            table.header = header->isChecked();
            table.widths.clear();
            table.cells.clear();
            for (int c = 0; c < grid->columnCount(); ++c) {
                const QTableWidgetItem* cell = grid->item(0, c);
                table.widths.push_back(cell != nullptr ? std::max(3.0, cell->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble()) : 25.0);
            }
            for (int r = 1; r < grid->rowCount(); ++r) {
                std::vector<std::string> cells;
                for (int c = 0; c < grid->columnCount(); ++c) {
                    const QTableWidgetItem* cell = grid->item(r, c);
                    cells.push_back(cell != nullptr ? cell->text().toStdString() : std::string());
                }
                table.cells.push_back(std::move(cells));
            }
        }
    }
    commitDrawing(std::move(drawing), removed ? tr("Remove table") : tr("Change table"));
}

void MainWindow::editPositions(ViewId id) {
    const DrawingView* view = m_document.drawing().findView(id);
    if (view == nullptr) {
        return;
    }
    ctrl3d::core::Document assembly;
    std::string error;
    if (!ctrl3d::io::load(m_document.drawing().viewSource(*view), assembly, error)) {
        QMessageBox::warning(this, tr("Positions"), QString::fromStdString(error));
        return;
    }
    if (assembly.poses().empty()) {
        QMessageBox::information(this, tr("Positions"),
                                 tr("The assembly has no poses. Save poses of its joints in the assembly (Motion) first."));
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Positions"));
    auto* layout = new QFormLayout(&dialog);
    auto* shown = new QComboBox(&dialog);
    shown->addItem(tr("As saved"), QString());
    for (const ctrl3d::core::Pose& pose : assembly.poses()) {
        shown->addItem(QString::fromStdString(pose.name), QString::fromStdString(pose.name));
    }
    shown->setCurrentIndex(std::max(0, shown->findData(QString::fromStdString(view->pose))));
    layout->addRow(tr("The view shows:"), shown);
    auto* list = new QListWidget(&dialog);
    for (const ctrl3d::core::Pose& pose : assembly.poses()) {
        auto* item = new QListWidgetItem(QString::fromStdString(pose.name), list);
        item->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
        const bool on = std::find(view->alternates.begin(), view->alternates.end(), pose.name) != view->alternates.end();
        item->setCheckState(on ? Qt::Checked : Qt::Unchecked);
    }
    layout->addRow(tr("Other positions\n(double chain lines):"), list);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addRow(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    DrawingView* changed = drawing.findView(id);
    if (changed == nullptr) {
        return;
    }
    changed->pose = shown->currentData().toString().toStdString();
    changed->alternates.clear();
    for (int i = 0; i < list->count(); ++i) {
        if (list->item(i)->checkState() == Qt::Checked && list->item(i)->text().toStdString() != changed->pose) {
            changed->alternates.push_back(list->item(i)->text().toStdString());
        }
    }
    commitDrawing(std::move(drawing), tr("Positions"));
}

void MainWindow::editExplode(ViewId id) {
    const DrawingView* view = m_document.drawing().findView(id);
    if (view == nullptr) {
        return;
    }
    const std::string source = m_document.drawing().viewSource(*view);
    ctrl3d::core::Document assembly;
    std::string error;
    if (!ctrl3d::io::load(source, assembly, error)) {
        QMessageBox::warning(this, tr("Explode"), QString::fromStdString(error));
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Explode"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(tr("How far each component is moved in this view, in mm (the assembly stays as it is):"), &dialog));
    const auto& components = assembly.components();
    auto* table = new QTableWidget(static_cast<int>(components.size()), 4, &dialog);
    table->setHorizontalHeaderLabels({tr("Component"), QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    const auto fill = [&](const std::vector<ctrl3d::core::Explode>& steps) {
        for (int r = 0; r < table->rowCount(); ++r) {
            ctrl3d::core::Vec3d offset{0, 0, 0};
            for (const auto& step : steps) {
                if (step.component == components[r].id) {
                    offset = step.offset;
                }
            }
            for (int k = 0; k < 3; ++k) {
                table->setItem(r, k + 1, new QTableWidgetItem(QString::number(offset[k], 'g', 6)));
            }
        }
    };
    for (int r = 0; r < table->rowCount(); ++r) {
        auto* name = new QTableWidgetItem(QString::fromStdString(components[r].name));
        name->setFlags(name->flags() & ~Qt::ItemIsEditable);
        table->setItem(r, 0, name);
    }
    fill(view->explode);
    table->setMinimumSize(420, 220);
    layout->addWidget(table);
    auto* row = new QHBoxLayout;
    auto* factor = new QDoubleSpinBox(&dialog);
    factor->setRange(0.1, 10.0);
    factor->setSingleStep(0.25);
    factor->setValue(1.0);
    factor->setPrefix(QStringLiteral("× "));
    factor->setToolTip(tr("How far apart: times each part's own size"));
    auto* spread = new QPushButton(tr("Spread Apart"), &dialog);
    auto* collapse = new QPushButton(tr("Collapse"), &dialog);
    row->addWidget(new QLabel(tr("Automatic:"), &dialog));
    row->addWidget(factor);
    row->addWidget(spread);
    row->addStretch();
    row->addWidget(collapse);
    layout->addLayout(row);
    auto* lines = new QCheckBox(tr("Explode lines (from where each part sits)"), &dialog);
    lines->setChecked(view->explodeLines);
    layout->addWidget(lines);
    connect(spread, &QPushButton::clicked, &dialog, [&] { fill(m_drawingBuilder->autoExplode(m_document.drawing(), id, factor->value())); });
    connect(collapse, &QPushButton::clicked, &dialog, [&] { fill({}); });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    DrawingView* changed = drawing.findView(id);
    if (changed == nullptr) {
        return;
    }
    changed->explode.clear();
    for (int r = 0; r < table->rowCount(); ++r) {
        ctrl3d::core::Explode step{components[r].id, {0, 0, 0}};
        for (int k = 0; k < 3; ++k) {
            const QTableWidgetItem* cell = table->item(r, k + 1);
            step.offset[k] = cell != nullptr ? cell->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble() : 0.0;
        }
        if (step.offset[0] != 0.0 || step.offset[1] != 0.0 || step.offset[2] != 0.0) {
            changed->explode.push_back(step);
        }
    }
    changed->explodeLines = lines->isChecked();
    commitDrawing(std::move(drawing), tr("Explode"));
}

void MainWindow::editHatching(ViewId id) {
    const DrawingView* view = m_document.drawing().findView(id);
    if (view == nullptr) {
        return;
    }
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Hatching"));
    auto* form = new QFormLayout(&dialog);
    auto* part = new QSpinBox(&dialog);
    part->setRange(0, 99);
    part->setSpecialValueText(tr("All parts"));
    part->setPrefix(tr("Part "));
    form->addRow(tr("For:"), part);
    auto* pattern = new QComboBox(&dialog);
    pattern->addItem(tr("By the sheet"), QString());
    const std::vector<std::pair<QString, QString>> names{
        {tr("General (ISO 128-50)"), "general"}, {tr("Steel"), "steel"},     {tr("Non-ferrous metal"), "non-ferrous"},
        {tr("Light metal"), "light-metal"},       {tr("Plastic"), "plastic"}, {tr("Rubber"), "rubber"},
        {tr("Wood"), "wood"}};
    for (const auto& [label, key] : names) {
        pattern->addItem(label, key);
    }
    form->addRow(tr("Pattern:"), pattern);
    auto* angle = new QDoubleSpinBox(&dialog);
    angle->setRange(-1.0, 180.0);
    angle->setDecimals(1);
    angle->setSuffix(QStringLiteral("°"));
    angle->setSpecialValueText(tr("Usual (45°, the next part 135°)"));
    angle->setValue(-1.0);
    form->addRow(tr("Angle:"), angle);
    auto* spacing = new QDoubleSpinBox(&dialog);
    spacing->setRange(0.0, 50.0);
    spacing->setDecimals(2);
    spacing->setSingleStep(0.5);
    spacing->setSuffix(QStringLiteral(" mm"));
    spacing->setSpecialValueText(tr("Usual"));
    form->addRow(tr("Spacing on paper:"), spacing);
    const auto show = [&] {
        // What the view already has for that part.
        const int solid = part->value() - 1;
        pattern->setCurrentIndex(0);
        angle->setValue(-1.0);
        spacing->setValue(0.0);
        for (const auto& own : view->hatches) {
            if (own.solid == solid) {
                pattern->setCurrentIndex(std::max(0, pattern->findData(QString::fromStdString(own.pattern))));
                angle->setValue(std::isnan(own.angle) ? -1.0 : own.angle);
                spacing->setValue(own.spacing);
            }
        }
    };
    show();
    connect(part, &QSpinBox::valueChanged, &dialog, show);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::Reset, &dialog);
    form->addRow(buttons);
    bool reset = false;
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(buttons->button(QDialogButtonBox::Reset), &QPushButton::clicked, &dialog, [&] {
        reset = true;
        dialog.accept();
    });
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    DrawingView* changed = drawing.findView(id);
    if (changed == nullptr) {
        return;
    }
    if (reset) {
        changed->hatches.clear();
    } else {
        ctrl3d::core::HatchStyle style;
        style.solid = part->value() - 1;
        if (angle->value() >= 0.0) style.angle = angle->value();
        style.spacing = spacing->value() >= 0.2 ? spacing->value() : 0.0;
        style.pattern = pattern->currentData().toString().toStdString();
        std::erase_if(changed->hatches, [&](const ctrl3d::core::HatchStyle& each) { return each.solid == style.solid; });
        if (!std::isnan(style.angle) || style.spacing > 0.0 || !style.pattern.empty()) {
            changed->hatches.push_back(style);
        }
    }
    commitDrawing(std::move(drawing), tr("Hatching"));
}

bool MainWindow::askWeld(ctrl3d::core::Annotation& weld) {
    using ctrl3d::core::WeldContour;
    using ctrl3d::core::WeldKind;
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Welding Symbol"));
    auto* layout = new QVBoxLayout(&dialog);
    const std::vector<std::pair<WeldKind, QString>> kinds{
        {WeldKind::None, tr("None")},           {WeldKind::Fillet, tr("Fillet")},
        {WeldKind::SquareButt, tr("Square butt (I)")}, {WeldKind::V, tr("Single V")},
        {WeldKind::Bevel, tr("Single bevel")},  {WeldKind::Y, tr("Single V with root face (Y)")},
        {WeldKind::BevelY, tr("Single bevel with root face")}, {WeldKind::U, tr("Single U")},
        {WeldKind::J, tr("Single J")},          {WeldKind::Plug, tr("Plug or slot")},
        {WeldKind::Spot, tr("Spot")},           {WeldKind::Seam, tr("Seam")}};
    const std::vector<std::pair<WeldContour, QString>> contours{
        {WeldContour::None, tr("None")}, {WeldContour::Flat, tr("Flat")}, {WeldContour::Convex, tr("Convex")},
        {WeldContour::Concave, tr("Concave")}};
    struct SideFields {
        QComboBox* kind;
        QLineEdit* size;
        QLineEdit* length;
        QComboBox* contour;
    };
    const auto sideBox = [&](const QString& title, const ctrl3d::core::WeldSide& side) {
        auto* box = new QGroupBox(title, &dialog);
        auto* form = new QFormLayout(box);
        SideFields fields{new QComboBox(box), new QLineEdit(QString::fromStdString(side.size), box),
                          new QLineEdit(QString::fromStdString(side.length), box), new QComboBox(box)};
        for (const auto& [value, label] : kinds) fields.kind->addItem(label, static_cast<int>(value));
        fields.kind->setCurrentIndex(std::max(0, fields.kind->findData(static_cast<int>(side.kind))));
        for (const auto& [value, label] : contours) fields.contour->addItem(label, static_cast<int>(value));
        fields.contour->setCurrentIndex(std::max(0, fields.contour->findData(static_cast<int>(side.contour))));
        fields.size->setPlaceholderText(tr("e.g. a5, z6, s8"));
        fields.length->setPlaceholderText(tr("e.g. 50, 4×50 (100)"));
        form->addRow(tr("Weld:"), fields.kind);
        form->addRow(tr("Size:"), fields.size);
        form->addRow(tr("Length:"), fields.length);
        form->addRow(tr("Contour:"), fields.contour);
        layout->addWidget(box);
        return fields;
    };
    const SideFields arrow = sideBox(tr("Arrow side"), weld.weldArrow);
    const SideFields other = sideBox(tr("Other side"), weld.weldOther);
    auto* allAround = new QCheckBox(tr("All round (circle)"), &dialog);
    allAround->setChecked(weld.allAround);
    layout->addWidget(allAround);
    auto* field = new QCheckBox(tr("Site weld (flag)"), &dialog);
    field->setChecked(weld.fieldWeld);
    layout->addWidget(field);
    auto* tailForm = new QFormLayout;
    auto* tail = new QLineEdit(QString::fromStdString(weld.text), &dialog);
    tail->setPlaceholderText(tr("e.g. 135, 111 ISO 5817-C"));
    tailForm->addRow(tr("Process (tail):"), tail);
    layout->addLayout(tailForm);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        if (arrow.kind->currentData().toInt() == 0 && other.kind->currentData().toInt() == 0) {
            QMessageBox::information(&dialog, tr("Welding Symbol"), tr("Choose a weld for one side at least."));
            return;
        }
        dialog.accept();
    });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    const auto read = [](const SideFields& fields) {
        ctrl3d::core::WeldSide side;
        side.kind = static_cast<WeldKind>(fields.kind->currentData().toInt());
        side.size = fields.size->text().trimmed().toStdString();
        side.length = fields.length->text().trimmed().toStdString();
        side.contour = static_cast<WeldContour>(fields.contour->currentData().toInt());
        return side;
    };
    weld.weldArrow = read(arrow);
    weld.weldOther = read(other);
    weld.allAround = allAround->isChecked();
    weld.fieldWeld = field->isChecked();
    weld.text = tail->text().trimmed().toStdString();
    return true;
}

void MainWindow::removeAnnotation(ctrl3d::core::AnnotationId id) {
    Drawing drawing = m_document.drawing();
    for (Sheet& sheet : drawing.sheets) {
        if (std::erase_if(sheet.annotations, [id](const ctrl3d::core::Annotation& a) { return a.id == id; }) > 0) {
            m_drawingAnnotation = 0;
            commitDrawing(std::move(drawing), tr("Delete dimension"));
            return;
        }
    }
}

void MainWindow::annotationProperties() {
    using ctrl3d::core::AnnotationKind;
    using ctrl3d::core::ToleranceKind;
    QWidget* parent = m_properties->parentWidget();
    const Drawing& drawing = m_document.drawing();
    const ctrl3d::core::Annotation* annotation = drawing.findAnnotation(m_drawingAnnotation);
    if (annotation == nullptr) {
        return;
    }
    const ctrl3d::core::AnnotationId id = annotation->id;
    const auto later = [this, id](std::function<void(ctrl3d::core::Annotation&)> change, QString name) {
        QMetaObject::invokeMethod(
            this,
            [this, id, change = std::move(change), name = std::move(name)] {
                Drawing drawing = m_document.drawing();
                if (ctrl3d::core::Annotation* each = drawing.findAnnotation(id)) {
                    change(*each);
                    commitDrawing(std::move(drawing), name);
                }
            },
            Qt::QueuedConnection);
    };
    const auto standard = drawing.sheets[drawing.sheetOfAnnotation(annotation->id).value_or(0)].numbers();
    const QString kind = annotationName(*annotation);
    m_properties->addRow(new QLabel(QStringLiteral("<b>%1</b>").arg(kind), parent));
    const auto lineField = [&](const QString& label, const std::string& value, auto apply, const QString& name,
                               const QString& placeholder = QString(), const char* objectName = nullptr) {
        auto* field = new QLineEdit(QString::fromStdString(value), parent);
        field->setPlaceholderText(placeholder);
        if (objectName != nullptr) {
            field->setObjectName(QString::fromLatin1(objectName));
        }
        m_properties->addRow(label, field);
        connect(field, &QLineEdit::editingFinished, this, [field, value, apply, later, name] {
            const std::string text = field->text().toStdString();
            if (text != value) {
                later([apply, text](ctrl3d::core::Annotation& each) { apply(each, text); }, name);
            }
        });
        return field;
    };
    if (annotation->kind == AnnotationKind::Surface || annotation->kind == AnnotationKind::Balloon) {
        lineField(annotation->kind == AnnotationKind::Surface ? tr("Requirement:") : tr("Item:"), annotation->text,
                  [](ctrl3d::core::Annotation& a, const std::string& t) { a.text = t; }, kind,
                  annotation->kind == AnnotationKind::Surface ? QStringLiteral("Ra 3,2") : QString(), "annotationText");
        if (annotation->kind == AnnotationKind::Surface) {
            auto* process = new QComboBox(parent);
            process->addItem(tr("Any process"));
            process->addItem(tr("Material removed (machined)"));
            process->addItem(tr("Material not removed"));
            process->setCurrentIndex(static_cast<int>(annotation->process));
            m_properties->addRow(tr("Process:"), process);
            connect(process, &QComboBox::currentIndexChanged, this, [later](int index) {
                later([index](ctrl3d::core::Annotation& each) { each.process = static_cast<ctrl3d::core::SurfaceProcess>(index); },
                      tr("Surface finish"));
            });
        } else {
            // The parts list's names, to see which number is which.
            const ctrl3d::core::Sheet& sheet = drawing.sheets[drawing.sheetOfAnnotation(annotation->id).value_or(0)];
            if (!sheet.views.empty()) {
                const DrawingView* listed = drawing.findView(sheet.listView);
                for (const auto& row : m_drawingBuilder->partsList(drawing.viewSource(listed != nullptr ? *listed : sheet.views.front()))) {
                    if (std::to_string(row.item) == annotation->text) {
                        m_properties->addRow(tr("Part:"), new QLabel(QString::fromStdString(row.name), parent));
                    }
                }
            }
            // More items on the same leader (a bolt with its washer and nut).
            QStringList stacked;
            for (const std::string& each : annotation->stack) {
                stacked << QString::fromStdString(each);
            }
            auto* stack = new QLineEdit(stacked.join(QStringLiteral(", ")), parent);
            stack->setPlaceholderText(tr("e.g. 5, 6"));
            stack->setToolTip(tr("Item numbers stacked beside this balloon on its one leader (ISO 6433)"));
            m_properties->addRow(tr("Stacked:"), stack);
            connect(stack, &QLineEdit::editingFinished, this, [stack, later] {
                std::vector<std::string> numbers;
                for (const QString& each : stack->text().split(QRegularExpression(QStringLiteral("[,;\\s]+")), Qt::SkipEmptyParts)) {
                    numbers.push_back(each.toStdString());
                }
                later([numbers](ctrl3d::core::Annotation& each) { each.stack = numbers; }, tr("Stacked balloons"));
            });
            auto* side = new QComboBox(parent);
            side->addItems({tr("To the right"), tr("Down"), tr("To the left"), tr("Up")});
            side->setCurrentIndex(annotation->stackSide);
            m_properties->addRow(tr("Stacked towards:"), side);
            connect(side, &QComboBox::currentIndexChanged, this, [later](int index) {
                later([index](ctrl3d::core::Annotation& each) { each.stackSide = index; }, tr("Stacked balloons"));
            });
        }
    } else if (annotation->kind == AnnotationKind::Weld) {
        m_properties->addRow(tr("Written:"), new QLabel(QString::fromStdString(ctrl3d::core::dimensionText(*annotation, standard)), parent));
        auto* edit = new QPushButton(tr("Edit..."), parent);
        edit->setObjectName(QStringLiteral("weldEdit"));
        m_properties->addRow(edit);
        const ctrl3d::core::Annotation now = *annotation;
        connect(edit, &QPushButton::clicked, this, [this, now, later] {
            ctrl3d::core::Annotation changed = now;
            if (askWeld(changed)) {
                m_lastWeld = changed;
                later([changed](ctrl3d::core::Annotation& each) {
                          each.weldArrow = changed.weldArrow;
                          each.weldOther = changed.weldOther;
                          each.allAround = changed.allAround;
                          each.fieldWeld = changed.fieldWeld;
                          each.text = changed.text;
                      },
                      tr("Welding symbol"));
            }
        });
    } else if (annotation->kind == AnnotationKind::CentreLine) {
        auto* past = new QDoubleSpinBox(parent);
        past->setRange(0.0, 20.0);
        past->setDecimals(1);
        past->setSingleStep(0.5);
        past->setSuffix(QStringLiteral(" mm"));
        past->setSpecialValueText(tr("Usual"));
        past->setValue(annotation->upper);
        m_properties->addRow(tr("Past the ends:"), past);
        connect(past, &QDoubleSpinBox::editingFinished, this, [past, later] {
            const double value = past->value();
            later([value](ctrl3d::core::Annotation& each) { each.upper = value; }, tr("Centre line"));
        });
    } else if (annotation->kind == AnnotationKind::Sketch) {
        if (annotation->shape != ctrl3d::core::SketchShape::Text) {
            auto* line = new QComboBox(parent);
            line->addItem(tr("Wide (visible edges)"));
            line->addItem(tr("Narrow"));
            line->addItem(tr("Dashed (hidden)"));
            line->addItem(tr("Chain (centre)"));
            line->addItem(tr("Double chain (other position)"));
            line->setCurrentIndex(static_cast<int>(annotation->line));
            m_properties->addRow(tr("Line:"), line);
            connect(line, &QComboBox::currentIndexChanged, this, [this, later](int index) {
                const auto chosen = static_cast<ctrl3d::core::PaperLine>(index);
                m_lastSketchLine = chosen;
                later([chosen](ctrl3d::core::Annotation& each) { each.line = chosen; }, tr("Draw"));
            });
        }
        if (annotation->shape == ctrl3d::core::SketchShape::Polyline) {
            auto* closed = new QCheckBox(tr("Closed"), parent);
            closed->setChecked(annotation->closed);
            m_properties->addRow(closed);
            connect(closed, &QCheckBox::toggled, this, [later](bool on) {
                later([on](ctrl3d::core::Annotation& each) { each.closed = on; }, tr("Draw"));
            });
        }
        if (annotation->shape == ctrl3d::core::SketchShape::Circle || annotation->shape == ctrl3d::core::SketchShape::Arc) {
            auto* radius = new QDoubleSpinBox(parent);
            radius->setRange(0.01, 100000.0);
            radius->setDecimals(2);
            radius->setSuffix(QStringLiteral(" mm"));
            radius->setValue(annotation->radius);
            m_properties->addRow(tr("Radius:"), radius);
            connect(radius, &QDoubleSpinBox::editingFinished, this, [radius, later] {
                const double value = radius->value();
                later([value](ctrl3d::core::Annotation& each) { each.radius = value; }, tr("Draw"));
            });
        }
        if (annotation->shape == ctrl3d::core::SketchShape::Text) {
            auto* text = new QPlainTextEdit(QString::fromStdString(annotation->text), parent);
            text->setMaximumHeight(90);
            m_properties->addRow(tr("Text:"), text);
            auto* apply = new QPushButton(tr("Apply"), parent);
            m_properties->addRow(apply);
            connect(apply, &QPushButton::clicked, this, [text, later] {
                const std::string written = text->toPlainText().toStdString();
                later([written](ctrl3d::core::Annotation& each) { each.text = written; }, tr("Text"));
            });
            auto* height = new QDoubleSpinBox(parent);
            height->setRange(0.0, 100.0);
            height->setDecimals(1);
            height->setSuffix(QStringLiteral(" mm"));
            height->setSpecialValueText(tr("As the sheet's"));
            height->setValue(annotation->radius);
            m_properties->addRow(tr("Height:"), height);
            connect(height, &QDoubleSpinBox::editingFinished, this, [height, later] {
                const double value = height->value();
                later([value](ctrl3d::core::Annotation& each) { each.radius = value; }, tr("Text"));
            });
            auto* framed = new QCheckBox(tr("In a frame"), parent);
            framed->setChecked(annotation->framed);
            m_properties->addRow(framed);
            connect(framed, &QCheckBox::toggled, this, [later](bool on) {
                later([on](ctrl3d::core::Annotation& each) { each.framed = on; }, tr("Text"));
            });
        }
    } else if (annotation->kind == AnnotationKind::Underlay) {
        if (annotation->underlay) {
            const auto& u = *annotation->underlay;
            auto* source = new QLabel(QFileInfo(QString::fromStdString(u.source)).fileName(), parent);
            source->setToolTip(QString::fromStdString(u.source));
            m_properties->addRow(tr("File:"), source);
            m_properties->addRow(tr("Contents:"), new QLabel(tr("%1 lines, %2 texts, %3 × %4 mm")
                                                                 .arg(u.paths.size())
                                                                 .arg(u.texts.size())
                                                                 .arg((u.high.x - u.low.x) * annotation->radius, 0, 'f', 1)
                                                                 .arg((u.high.y - u.low.y) * annotation->radius, 0, 'f', 1),
                                                             parent));
        }
        const auto spin = [&](const QString& label, double value, double low, double high, int decimals, const QString& suffix,
                              auto apply) {
            auto* box = new QDoubleSpinBox(parent);
            box->setRange(low, high);
            box->setDecimals(decimals);
            box->setSuffix(suffix);
            box->setValue(value);
            m_properties->addRow(label, box);
            connect(box, &QDoubleSpinBox::editingFinished, this, [box, value, apply, later] {
                const double now = box->value();
                if (std::fabs(now - value) > 1e-9) {
                    later([apply, now](ctrl3d::core::Annotation& each) { apply(each, now); }, tr("DXF/DWG drawing"));
                }
            });
        };
        spin(tr("Origin X:"), annotation->place.x, -10000.0, 10000.0, 2, QStringLiteral(" mm"),
             [](ctrl3d::core::Annotation& a, double v) { a.place.x = v; });
        spin(tr("Origin Y:"), annotation->place.y, -10000.0, 10000.0, 2, QStringLiteral(" mm"),
             [](ctrl3d::core::Annotation& a, double v) { a.place.y = v; });
        spin(tr("Scale:"), annotation->radius > 0.0 ? annotation->radius : 1.0, 0.0001, 10000.0, 4, QString(),
             [](ctrl3d::core::Annotation& a, double v) { a.radius = v; });
        spin(tr("Rotation:"), annotation->upper, -360.0, 360.0, 2, QStringLiteral("°"),
             [](ctrl3d::core::Annotation& a, double v) { a.upper = v; });
        auto* title = new QCheckBox(tr("Instead of the title block"), parent);
        title->setToolTip(tr("The sheet's own title block is not drawn: this drawing (a company's title block) stands in for it"));
        title->setChecked(annotation->framed);
        m_properties->addRow(title);
        connect(title, &QCheckBox::toggled, this, [later](bool on) {
            later([on](ctrl3d::core::Annotation& each) { each.framed = on; }, tr("DXF/DWG drawing"));
        });
        auto* fit = new QPushButton(tr("Fit the Frame"), parent);
        auto* corner = new QPushButton(tr("Into the Corner"), parent);
        corner->setToolTip(tr("Its lower right corner into the frame's, where a title block goes"));
        auto* reload = new QPushButton(tr("Reload"), parent);
        reload->setToolTip(tr("Read the file again (after it was changed), keeping where it is"));
        m_properties->addRow(fit);
        m_properties->addRow(corner);
        m_properties->addRow(reload);
        const ctrl3d::core::Sheet sheetCopy = drawing.sheets[drawing.sheetOfAnnotation(annotation->id).value_or(0)];
        connect(fit, &QPushButton::clicked, this, [later, sheetCopy] {
            later([sheetCopy](ctrl3d::core::Annotation& each) { ctrl3d::geom::placeUnderlay(each, sheetCopy, true); }, tr("DXF/DWG drawing"));
        });
        connect(corner, &QPushButton::clicked, this, [later, sheetCopy] {
            later(
                [sheetCopy](ctrl3d::core::Annotation& each) {
                    if (!each.underlay) {
                        return;
                    }
                    const auto style = ctrl3d::core::styleOf(sheetCopy.standard);
                    const auto size = sheetCopy.size();
                    const double scale = each.radius > 0.0 ? each.radius : 1.0;
                    each.upper = 0.0;
                    each.place = {size[0] - style.margin - each.underlay->high.x * scale, style.margin - each.underlay->low.y * scale};
                },
                tr("DXF/DWG drawing"));
        });
        const std::string source = annotation->underlay ? annotation->underlay->source : std::string();
        connect(reload, &QPushButton::clicked, this, [this, later, source] {
            std::string error;
            auto read = ctrl3d::geom::readUnderlay(source, error);
            if (!read) {
                QMessageBox::warning(this, tr("Reload"), QString::fromStdString(error));
                return;
            }
            std::shared_ptr<const ctrl3d::core::Underlay> shared = std::move(read);
            later([shared](ctrl3d::core::Annotation& each) { each.underlay = shared; }, tr("Reload"));
        });
    } else if (annotation->kind == AnnotationKind::WeldBead) {
        auto* section = new QCheckBox(tr("Seen cut (filled)"), parent);
        section->setChecked(annotation->weldSection);
        m_properties->addRow(section);
        connect(section, &QCheckBox::toggled, this, [later](bool on) {
            later([on](ctrl3d::core::Annotation& each) { each.weldSection = on; }, tr("Weld bead"));
        });
        if (!annotation->weldSection) {
            auto* width = new QDoubleSpinBox(parent);
            width->setRange(0.5, 100.0);
            width->setDecimals(1);
            width->setSuffix(QStringLiteral(" mm"));
            width->setValue(annotation->upper > 0.0 ? annotation->upper : 4.0);
            width->setToolTip(tr("How wide the bead is on the part (it is drawn to the view's scale)"));
            m_properties->addRow(tr("Width:"), width);
            connect(width, &QDoubleSpinBox::editingFinished, this, [this, width, later] {
                const double value = width->value();
                m_lastWeldWidth = value;
                later([value](ctrl3d::core::Annotation& each) { each.upper = value; }, tr("Weld bead"));
            });
            auto* flip = new QCheckBox(tr("On the other side"), parent);
            flip->setChecked(annotation->flip);
            m_properties->addRow(flip);
            connect(flip, &QCheckBox::toggled, this, [later](bool on) {
                later([on](ctrl3d::core::Annotation& each) { each.flip = on; }, tr("Weld bead"));
            });
        }
    } else if (annotation->kind == AnnotationKind::RevisionMark) {
        lineField(tr("Revision:"), annotation->text, [](ctrl3d::core::Annotation& a, const std::string& t) { a.text = t; }, kind,
                  QStringLiteral("A"), "annotationText");
    } else if (annotation->kind == AnnotationKind::Datum) {
        lineField(tr("Letter:"), annotation->text, [](ctrl3d::core::Annotation& a, const std::string& t) { a.text = t; }, kind,
                  QStringLiteral("A"), "annotationText");
    } else if (annotation->kind == AnnotationKind::Geometric) {
        auto* characteristic = new QComboBox(parent);
        characteristic->setObjectName(QStringLiteral("geometricCharacteristic"));
        for (const auto& [value, label] : geometricCharacteristics()) {
            characteristic->addItem(QString::fromUtf8(ctrl3d::core::signOf(value)) + QStringLiteral("  ") + label, static_cast<int>(value));
        }
        characteristic->setCurrentIndex(std::max(0, characteristic->findData(static_cast<int>(annotation->characteristic))));
        m_properties->addRow(tr("Characteristic:"), characteristic);
        connect(characteristic, &QComboBox::currentIndexChanged, this, [characteristic, later] {
            const auto value = static_cast<ctrl3d::core::GeometricCharacteristic>(characteristic->currentData().toInt());
            later([value](ctrl3d::core::Annotation& each) {
                      each.characteristic = value;
                      if (!ctrl3d::core::takesDatums(value)) each.datums.clear();
                  },
                  tr("Geometric tolerance"));
        });
        auto* value = new QDoubleSpinBox(parent);
        value->setRange(0.0001, 100.0);
        value->setDecimals(4);
        value->setSingleStep(0.01);
        value->setValue(annotation->upper);
        value->setKeyboardTracking(false);
        value->setSuffix(QStringLiteral(" mm"));
        m_properties->addRow(tr("Tolerance:"), value);
        connect(value, &QDoubleSpinBox::valueChanged, this, [later](double v) {
            later([v](ctrl3d::core::Annotation& each) { each.upper = v; }, tr("Geometric tolerance"));
        });
        auto* zone = new QCheckBox(tr("Cylindrical zone (⌀)"), parent);
        zone->setChecked(annotation->zoneDiameter);
        m_properties->addRow(zone);
        connect(zone, &QCheckBox::toggled, this, [later](bool on) {
            later([on](ctrl3d::core::Annotation& each) { each.zoneDiameter = on; }, tr("Geometric tolerance"));
        });
        auto* modifier = new QComboBox(parent);
        modifier->addItem(tr("None"), QString());
        modifier->addItem(tr("Maximum material (M)"), QStringLiteral("M"));
        modifier->addItem(tr("Least material (L)"), QStringLiteral("L"));
        modifier->setCurrentIndex(std::max(0, modifier->findData(QString::fromStdString(annotation->modifier))));
        m_properties->addRow(tr("Material condition:"), modifier);
        connect(modifier, &QComboBox::currentIndexChanged, this, [modifier, later] {
            const std::string m = modifier->currentData().toString().toStdString();
            later([m](ctrl3d::core::Annotation& each) { each.modifier = m; }, tr("Geometric tolerance"));
        });
        if (ctrl3d::core::takesDatums(annotation->characteristic)) {
            std::string datums;
            for (const std::string& datum : annotation->datums) {
                datums += (datums.empty() ? "" : " ") + datum;
            }
            lineField(tr("Datums:"), datums,
                      [](ctrl3d::core::Annotation& a, const std::string& t) { a.datums = splitDatums(t); },
                      tr("Geometric tolerance"), tr("e.g. A B C"));
        }
        m_properties->addRow(tr("Written:"), new QLabel(QString::fromStdString(ctrl3d::core::dimensionText(*annotation, standard)), parent));
    } else if (annotation->kind == AnnotationKind::Note) {
        auto* text = new QPlainTextEdit(QString::fromStdString(annotation->text), parent);
        text->setObjectName(QStringLiteral("annotationText"));
        text->setFixedHeight(80);
        m_properties->addRow(tr("Text:"), text);
        // Properties of the model to link in: written as they are now, and anew when they change.
        {
            const Drawing& drawing = m_document.drawing();
            const DrawingView* shown = drawing.findView(annotation->view);
            if (shown == nullptr && !drawing.sheets.empty() && !drawing.sheets[static_cast<std::size_t>(std::max(0, m_sheet))].views.empty()) {
                shown = &drawing.sheets[static_cast<std::size_t>(std::max(0, m_sheet))].views.front();
            }
            if (shown != nullptr) {
                auto* insert = new QComboBox(parent);
                insert->setObjectName(QStringLiteral("insertProperty"));
                insert->addItem(tr("Insert model property..."));
                for (const auto& [key, value] : m_drawingBuilder->modelProperties(drawing.viewSource(*shown))) {
                    insert->addItem(QStringLiteral("%1 (%2)").arg(QString::fromStdString(key), QString::fromStdString(value)),
                                    QString::fromStdString(key));
                }
                for (const char* key : {"scale", "sheet", "title", "number", "drawnBy", "date"}) {
                    insert->addItem(tr("Sheet: %1").arg(QString::fromLatin1(key)), QString::fromLatin1(key));
                }
                insert->setToolTip(tr("Puts $PRP:\"Name\" in the text: the note writes the property's value and follows it"));
                m_properties->addRow(insert);
                connect(insert, &QComboBox::activated, this, [insert, text](int index) {
                    if (index > 0) {
                        text->insertPlainText(QStringLiteral("$PRP:\"%1\"").arg(insert->itemData(index).toString()));
                        insert->setCurrentIndex(0);
                        text->setFocus();
                    }
                });
            }
        }
        auto* apply = new QPushButton(tr("Apply"), parent);
        m_properties->addRow(apply);
        connect(apply, &QPushButton::clicked, this, [text, later] {
            const std::string words = text->toPlainText().trimmed().toStdString();
            if (!words.empty()) {
                later([words](ctrl3d::core::Annotation& each) { each.text = words; }, tr("Note"));
            }
        });
    } else {
        if (const auto value = ctrl3d::core::measuredValue(*annotation)) {
            m_properties->addRow(tr("Measured:"),
                                 new QLabel(QString::number(*value, 'g', 10) +
                                                (annotation->kind == AnnotationKind::Angle ? QStringLiteral("°") : QStringLiteral(" mm")) +
                                                (annotation->kind == AnnotationKind::Chamfer && ctrl3d::core::chamferSize(*annotation)
                                                     ? QStringLiteral(" × %1°").arg((*ctrl3d::core::chamferSize(*annotation))[1])
                                                     : QString()),
                                            parent));
        }
        lineField(tr("Text:"), annotation->text, [](ctrl3d::core::Annotation& a, const std::string& t) { a.text = t; },
                  tr("Dimension text"), tr("the value; <> stands for it"), "annotationText");
        lineField(tr("Before:"), annotation->prefix, [](ctrl3d::core::Annotation& a, const std::string& t) { a.prefix = t; },
                  tr("Dimension text"), tr("e.g. 4× "));
        lineField(tr("After:"), annotation->suffix, [](ctrl3d::core::Annotation& a, const std::string& t) { a.suffix = t; },
                  tr("Dimension text"), tr("e.g.  THRU"));
        auto* decimals = new QComboBox(parent);
        decimals->addItem(tr("As needed"), -1);
        for (int d = 0; d <= 4; ++d) {
            decimals->addItem(QString::number(d), d);
        }
        decimals->setCurrentIndex(std::max(0, decimals->findData(annotation->decimals)));
        m_properties->addRow(tr("Decimals:"), decimals);
        connect(decimals, &QComboBox::currentIndexChanged, this, [decimals, later] {
            const int places = decimals->currentData().toInt();
            later([places](ctrl3d::core::Annotation& each) { each.decimals = places; }, tr("Decimals"));
        });
        auto* tolerance = new QComboBox(parent);
        tolerance->addItem(tr("None"));
        tolerance->addItem(tr("Symmetric ±"));
        tolerance->addItem(tr("Deviations"));
        tolerance->addItem(tr("Fit (H7, g6)"));
        tolerance->addItem(tr("Basic (in a box)"));
        tolerance->addItem(tr("Reference (in brackets)"));
        tolerance->setCurrentIndex(static_cast<int>(annotation->tolerance));
        m_properties->addRow(tr("Tolerance:"), tolerance);
        connect(tolerance, &QComboBox::currentIndexChanged, this, [later](int index) {
            later([index](ctrl3d::core::Annotation& each) {
                      each.tolerance = static_cast<ToleranceKind>(index);
                      if (each.tolerance == ToleranceKind::Symmetric && each.upper == 0.0) each.upper = 0.1;
                      if (each.tolerance == ToleranceKind::Deviation && each.upper == 0.0 && each.lower == 0.0) {
                          each.upper = 0.1;
                          each.lower = -0.1;
                      }
                      if (each.tolerance == ToleranceKind::Fit && each.fit.empty()) each.fit = "H7";
                  },
                  tr("Tolerance"));
        });
        const auto spin = [&](const QString& label, double value, auto apply) {
            auto* box = new QDoubleSpinBox(parent);
            box->setRange(-100.0, 100.0);
            box->setDecimals(3);
            box->setSingleStep(0.01);
            box->setValue(value);
            box->setKeyboardTracking(false);
            m_properties->addRow(label, box);
            connect(box, &QDoubleSpinBox::valueChanged, this, [apply, later](double v) {
                later([apply, v](ctrl3d::core::Annotation& each) { apply(each, v); }, tr("Tolerance"));
            });
        };
        if (annotation->tolerance == ToleranceKind::Symmetric) {
            spin(tr("±:"), annotation->upper, [](ctrl3d::core::Annotation& a, double v) { a.upper = std::abs(v); });
        } else if (annotation->tolerance == ToleranceKind::Deviation) {
            spin(tr("Upper:"), annotation->upper, [](ctrl3d::core::Annotation& a, double v) { a.upper = v; });
            spin(tr("Lower:"), annotation->lower, [](ctrl3d::core::Annotation& a, double v) { a.lower = v; });
        } else if (annotation->tolerance == ToleranceKind::Fit) {
            auto* fit = new QComboBox(parent);
            fit->setEditable(true);
            for (const std::string& each : ctrl3d::core::preferredFits()) {
                fit->addItem(QString::fromStdString(each));
            }
            fit->setCurrentText(QString::fromStdString(annotation->fit));
            fit->setToolTip(tr("A tolerance class of ISO 286 (H7 for a hole, g6 for a shaft) or a fit of two (H7/g6)"));
            m_properties->addRow(tr("Fit:"), fit);
            connect(fit->lineEdit(), &QLineEdit::editingFinished, this, [fit, later] {
                const std::string text = fit->currentText().trimmed().toStdString();
                later([text](ctrl3d::core::Annotation& a) { a.fit = text; }, tr("Tolerance"));
            });
            connect(fit, &QComboBox::activated, this, [fit, later] {
                const std::string text = fit->currentText().toStdString();
                later([text](ctrl3d::core::Annotation& a) { a.fit = text; }, tr("Tolerance"));
            });
            auto* shown = new QComboBox(parent);
            shown->addItem(tr("Code (H7)"));
            shown->addItem(tr("Code and deviations"));
            shown->addItem(tr("Deviations"));
            shown->addItem(tr("Limits of size"));
            shown->setCurrentIndex(static_cast<int>(annotation->fitDisplay));
            shown->setToolTip(tr("Deviations and limits are taken from ISO 286 for a fit of one class"));
            m_properties->addRow(tr("Shown as:"), shown);
            connect(shown, &QComboBox::currentIndexChanged, this, [later](int index) {
                later([index](ctrl3d::core::Annotation& a) { a.fitDisplay = static_cast<ctrl3d::core::FitDisplay>(index); },
                      tr("Tolerance"));
            });
            // What ISO 286 gives for it.
            const auto value = ctrl3d::core::measuredValue(*annotation);
            QStringList found;
            const std::string& code = annotation->fit;
            const auto slash = code.find('/');
            for (const std::string& each : slash == std::string::npos ? std::vector<std::string>{code}
                                                                       : std::vector<std::string>{code.substr(0, slash), code.substr(slash + 1)}) {
                if (const auto d = value ? ctrl3d::core::isoDeviations(std::abs(*value), each) : std::nullopt) {
                    found << QStringLiteral("%1: %2 / %3 µm")
                                 .arg(QString::fromStdString(each))
                                 .arg((*d)[0] * 1000.0, 0, 'f', 0)
                                 .arg((*d)[1] * 1000.0, 0, 'f', 0);
                } else if (!each.empty()) {
                    found << tr("%1: not in ISO 286").arg(QString::fromStdString(each));
                }
            }
            if (!found.isEmpty()) {
                m_properties->addRow(tr("ISO 286:"), new QLabel(found.join(QStringLiteral("\n")), parent));
            }
        }
        m_properties->addRow(tr("Written:"), new QLabel(QString::fromStdString(ctrl3d::core::dimensionText(*annotation, standard)), parent));
    }
    // Its layer, colour and line width, for any kind.
    {
        auto* layer = new QComboBox(parent);
        layer->setEditable(true);
        layer->addItem(QString());
        for (const auto& each : drawing.layers) {
            layer->addItem(QString::fromStdString(each.name));
        }
        layer->setCurrentText(QString::fromStdString(annotation->layer));
        layer->lineEdit()->setPlaceholderText(tr("By its kind"));
        m_properties->addRow(tr("Layer:"), layer);
        const auto setLayer = [layer, later] {
            const std::string name = layer->currentText().trimmed().toStdString();
            later([name](ctrl3d::core::Annotation& each) { each.layer = name; }, tr("Layer"));
        };
        connect(layer->lineEdit(), &QLineEdit::editingFinished, this, setLayer);
        connect(layer, &QComboBox::activated, this, setLayer);
        auto* colour = new QPushButton(parent);
        const auto showColour = [colour](int value) {
            if (value < 0) {
                colour->setText(tr("By layer"));
                colour->setStyleSheet(QString());
            } else {
                const QColor c((value >> 16) & 0xFF, (value >> 8) & 0xFF, value & 0xFF);
                colour->setText(c.name());
                colour->setStyleSheet(QStringLiteral("QPushButton { color: %1; }").arg(c.name()));
            }
        };
        showColour(annotation->colour);
        m_properties->addRow(tr("Colour:"), colour);
        const int was = annotation->colour;
        connect(colour, &QPushButton::clicked, this, [this, was, later] {
            QColorDialog dialog(was < 0 ? QColor(Qt::black) : QColor((was >> 16) & 0xFF, (was >> 8) & 0xFF, was & 0xFF), this);
            dialog.setWindowTitle(tr("Colour"));
            auto* byLayer = new QPushButton(tr("By Layer"), &dialog);
            int chosen = -2;
            connect(byLayer, &QPushButton::clicked, &dialog, [&] {
                chosen = -1;
                dialog.reject();
            });
            if (auto* box = dialog.findChild<QDialogButtonBox*>()) {
                box->addButton(byLayer, QDialogButtonBox::ResetRole);
            }
            if (dialog.exec() == QDialog::Accepted) {
                const QColor c = dialog.selectedColor();
                chosen = (c.red() << 16) | (c.green() << 8) | c.blue();
            }
            if (chosen != -2) {
                later([chosen](ctrl3d::core::Annotation& each) { each.colour = chosen; }, tr("Colour"));
            }
        });
        auto* width = new QDoubleSpinBox(parent);
        width->setRange(0.0, 5.0);
        width->setDecimals(2);
        width->setSingleStep(0.05);
        width->setSuffix(QStringLiteral(" mm"));
        width->setSpecialValueText(tr("By the standard"));
        width->setValue(annotation->lineWidth);
        m_properties->addRow(tr("Line width:"), width);
        connect(width, &QDoubleSpinBox::editingFinished, this, [width, later] {
            const double value = width->value();
            later([value](ctrl3d::core::Annotation& each) { each.lineWidth = value; }, tr("Line width"));
        });
    }
    auto* remove = new QPushButton(Icons::get("trash"), tr("Delete"), parent);
    m_properties->addRow(remove);
    connect(remove, &QPushButton::clicked, this, [this, id] {
        QMetaObject::invokeMethod(this, [this, id] { removeAnnotation(id); }, Qt::QueuedConnection);
    });
}

QString MainWindow::annotationName(const ctrl3d::core::Annotation& a) const {
    using ctrl3d::core::AnnotationKind;
    QString kind;
    switch (a.kind) {
        case AnnotationKind::Horizontal: kind = tr("Horizontal distance"); break;
        case AnnotationKind::Vertical: kind = tr("Vertical distance"); break;
        case AnnotationKind::Aligned: kind = tr("Distance"); break;
        case AnnotationKind::Angle: kind = tr("Angle"); break;
        case AnnotationKind::Radius: kind = tr("Radius"); break;
        case AnnotationKind::Diameter: kind = tr("Diameter"); break;
        case AnnotationKind::Note: kind = tr("Note"); break;
        case AnnotationKind::Surface: kind = tr("Surface finish"); break;
        case AnnotationKind::Balloon: kind = tr("Balloon"); break;
        case AnnotationKind::HoleTable: kind = tr("Hole table"); break;
        case AnnotationKind::OrdinateHorizontal:
        case AnnotationKind::OrdinateVertical: kind = tr("Ordinate dimensions"); break;
        case AnnotationKind::Geometric: kind = tr("Geometric tolerance"); break;
        case AnnotationKind::Datum: kind = tr("Datum"); break;
        case AnnotationKind::Weld: kind = tr("Welding symbol"); break;
        case AnnotationKind::RevisionMark: kind = tr("Revision mark"); break;
        case AnnotationKind::Chamfer: kind = tr("Chamfer"); break;
        case AnnotationKind::CentreLine: kind = tr("Centre line"); break;
        case AnnotationKind::WeldBead: kind = a.weldSection ? tr("Weld seen cut") : tr("Weld bead"); break;
        case AnnotationKind::Sketch: kind = sketchName(a.shape); break;
        case AnnotationKind::Underlay: kind = tr("DXF/DWG drawing"); break;
    }
    return kind;
}

void MainWindow::checkDrawing() {
    if (!isDrawing()) {
        return;
    }
    const Drawing& drawing = m_document.drawing();
    const std::size_t sheet = static_cast<std::size_t>(std::clamp(m_sheet, 0, static_cast<int>(drawing.sheets.size()) - 1));
    const std::vector<ctrl3d::geom::LostAnnotation> lost = m_drawingBuilder->lostAnnotations(drawing, sheet);
    if (lost.empty()) {
        QMessageBox::information(this, tr("Check Drawing"), tr("Every dimension of this sheet lies on its edges."));
        return;
    }
    const auto standard = drawing.sheets[sheet].numbers();
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Check Drawing"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(tr("These dimensions no longer lie on the edges of their view: the model changed. "
                                    "Put them back on the nearest corners and circles, or remove them."),
                                 &dialog));
    auto* table = new QTableWidget(static_cast<int>(lost.size()), 4, &dialog);
    table->setHorizontalHeaderLabels({tr("Dimension"), tr("Now"), tr("Put back"), tr("Moves by")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->verticalHeader()->hide();
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    for (std::size_t i = 0; i < lost.size(); ++i) {
        const ctrl3d::core::Annotation* a = drawing.findAnnotation(lost[i].id);
        const int row = static_cast<int>(i);
        const DrawingView* view = drawing.findView(lost[i].view);
        table->setItem(row, 0, new QTableWidgetItem(QStringLiteral("%1 · %2").arg(annotationName(*a),
                                                                              view != nullptr ? QString::fromStdString(view->name) : QString())));
        table->setItem(row, 1, new QTableWidgetItem(QString::fromStdString(ctrl3d::core::dimensionText(*a, standard))));
        table->setItem(row, 2, new QTableWidgetItem(lost[i].reattached ? QString::fromStdString(ctrl3d::core::dimensionText(*lost[i].reattached, standard))
                                                                       : tr("nothing near")));
        table->setItem(row, 3, new QTableWidgetItem(lost[i].reattached ? QStringLiteral("%1 mm").arg(lost[i].moved, 0, 'f', 2) : QString()));
    }
    table->selectAll();
    layout->addWidget(table);
    auto* buttons = new QDialogButtonBox(&dialog);
    QPushButton* reattach = buttons->addButton(tr("Put Back"), QDialogButtonBox::AcceptRole);
    QPushButton* remove = buttons->addButton(tr("Remove"), QDialogButtonBox::DestructiveRole);
    buttons->addButton(QDialogButtonBox::Close);
    layout->addWidget(buttons);
    int action = 0;
    connect(reattach, &QPushButton::clicked, &dialog, [&] { action = 1; dialog.accept(); });
    connect(remove, &QPushButton::clicked, &dialog, [&] { action = 2; dialog.accept(); });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(table, &QTableWidget::cellDoubleClicked, &dialog, [&](int row, int) {
        m_drawingAnnotation = lost[static_cast<std::size_t>(row)].id;
        m_drawingWidget->setSelectedAnnotation(m_drawingAnnotation);
    });
    dialog.resize(640, 360);
    if (dialog.exec() != QDialog::Accepted || action == 0) {
        return;
    }
    std::set<int> rows;
    for (const QModelIndex& index : table->selectionModel()->selectedRows()) {
        rows.insert(index.row());
    }
    Drawing changed = drawing;
    int done = 0;
    for (const int row : rows) {
        const ctrl3d::geom::LostAnnotation& each = lost[static_cast<std::size_t>(row)];
        if (action == 1 && each.reattached) {
            *changed.findAnnotation(each.id) = *each.reattached;
            ++done;
        } else if (action == 2) {
            std::erase_if(changed.sheets[sheet].annotations, [&](const ctrl3d::core::Annotation& a) { return a.id == each.id; });
            ++done;
        }
    }
    if (done > 0) {
        commitDrawing(std::move(changed), action == 1 ? tr("Put back dimensions") : tr("Remove dimensions"));
    }
}

void MainWindow::insertUnderlay() {
    if (!isDrawing()) {
        return;
    }
    const QString path = QFileDialog::getOpenFileName(this, tr("Insert DXF/DWG"), QString(),
                                                      tr("Drawings (*.dxf *.dwg);;DXF (*.dxf);;DWG (*.dwg)"));
    if (path.isEmpty()) {
        return;
    }
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto read = ctrl3d::geom::readUnderlay(path.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!read) {
        QMessageBox::warning(this, tr("Insert DXF/DWG"), tr("Cannot read %1:\n%2").arg(QFileInfo(path).fileName(), QString::fromStdString(error)));
        return;
    }
    Drawing drawing = m_document.drawing();
    const std::size_t sheet = static_cast<std::size_t>(std::clamp(m_sheet, 0, static_cast<int>(drawing.sheets.size()) - 1));
    ctrl3d::core::Annotation made;
    made.kind = ctrl3d::core::AnnotationKind::Underlay;
    made.view = 0;
    made.underlay = std::move(read);
    ctrl3d::geom::placeUnderlay(made, drawing.sheets[sheet]);
    made.id = drawing.nextAnnotationId++;
    drawing.sheets[sheet].annotations.push_back(made);
    m_drawingAnnotation = made.id;
    commitDrawing(std::move(drawing), tr("Insert DXF/DWG"));
    statusBar()->showMessage(tr("%1: %2 lines and %3 texts laid on the sheet")
                                 .arg(QFileInfo(path).fileName())
                                 .arg(made.underlay->paths.size())
                                 .arg(made.underlay->texts.size()),
                             6000);
}

void MainWindow::editLayers() {
    if (!isDrawing()) {
        return;
    }
    const Drawing& current = m_document.drawing();
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Layers"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(tr("The program's own layers and layers of your own (put annotations on them in their panel). "
                                    "A layer not printed shows on the screen only."),
                                 &dialog));
    auto* table = new QTableWidget(0, 5, &dialog);
    table->setHorizontalHeaderLabels({tr("Layer"), tr("Colour"), tr("Width (mm)"), tr("Shown"), tr("Printed")});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    std::vector<int> colours;
    const auto addRow = [&](const ctrl3d::core::DrawingLayer& layer) {
        const int row = table->rowCount();
        table->insertRow(row);
        table->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(layer.name)));
        colours.push_back(layer.colour);
        auto* swatch = new QTableWidgetItem(layer.colour < 0 ? tr("Black") : QColor((layer.colour >> 16) & 0xFF, (layer.colour >> 8) & 0xFF, layer.colour & 0xFF).name());
        swatch->setFlags(swatch->flags() & ~Qt::ItemIsEditable);
        if (layer.colour >= 0) {
            swatch->setForeground(QColor((layer.colour >> 16) & 0xFF, (layer.colour >> 8) & 0xFF, layer.colour & 0xFF));
        }
        table->setItem(row, 1, swatch);
        table->setItem(row, 2, new QTableWidgetItem(layer.width > 0.0 ? QString::number(layer.width) : QString()));
        for (int c : {3, 4}) {
            auto* check = new QTableWidgetItem;
            check->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
            check->setCheckState((c == 3 ? layer.shown : layer.printed) ? Qt::Checked : Qt::Unchecked);
            table->setItem(row, c, check);
        }
    };
    // The program's layers first, then one's own.
    std::vector<std::string> names{"VISIBLE", "HIDDEN", "TANGENT", "CENTER", "HATCH", "THREAD", "DIMENSIONS", "SKETCH",
                                   "WELDS", "VIEWS", "ALTERNATE", "TITLE", "PARTS", "TABLES"};
    for (const auto& layer : current.layers) {
        if (std::find(names.begin(), names.end(), layer.name) == names.end()) {
            names.push_back(layer.name);
        }
    }
    // The layers of DXF and DWG drawings laid on the sheets, and annotations' own.
    for (const Sheet& sheet : current.sheets) {
        for (const ctrl3d::core::Annotation& a : sheet.annotations) {
            std::vector<std::string> used;
            if (!a.layer.empty()) {
                used.push_back(a.layer);
            } else if (a.underlay) {
                for (const auto& path : a.underlay->paths) used.push_back(path.layer.empty() ? "UNDERLAY" : path.layer);
                for (const auto& text : a.underlay->texts) used.push_back(text.layer.empty() ? "UNDERLAY" : text.layer);
            }
            for (const std::string& name : used) {
                if (std::find(names.begin(), names.end(), name) == names.end()) {
                    names.push_back(name);
                }
            }
        }
    }
    for (const std::string& name : names) {
        const ctrl3d::core::DrawingLayer* set = current.findLayer(name);
        addRow(set != nullptr ? *set : ctrl3d::core::DrawingLayer{name});
    }
    table->setMinimumSize(520, 360);
    layout->addWidget(table);
    connect(table, &QTableWidget::cellDoubleClicked, &dialog, [&](int row, int column) {
        if (column != 1) {
            return;
        }
        const int was = colours[static_cast<std::size_t>(row)];
        const QColor picked = QColorDialog::getColor(was < 0 ? QColor(Qt::black) : QColor((was >> 16) & 0xFF, (was >> 8) & 0xFF, was & 0xFF), &dialog);
        if (picked.isValid()) {
            const int value = (picked.red() << 16) | (picked.green() << 8) | picked.blue();
            colours[static_cast<std::size_t>(row)] = value == 0 ? -1 : value;
            table->item(row, 1)->setText(value == 0 ? tr("Black") : picked.name());
            table->item(row, 1)->setForeground(picked);
        }
    });
    auto* row = new QHBoxLayout;
    auto* add = new QPushButton(tr("New Layer"), &dialog);
    row->addWidget(add);
    row->addWidget(new QLabel(tr("Double-click a colour to change it."), &dialog));
    row->addStretch();
    layout->addLayout(row);
    connect(add, &QPushButton::clicked, &dialog, [&] {
        addRow({tr("LAYER%1").arg(table->rowCount() + 1).toStdString()});
        table->editItem(table->item(table->rowCount() - 1, 0));
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    Drawing drawing = m_document.drawing();
    drawing.layers.clear();
    for (int r = 0; r < table->rowCount(); ++r) {
        ctrl3d::core::DrawingLayer layer;
        layer.name = table->item(r, 0)->text().trimmed().toStdString();
        layer.colour = colours[static_cast<std::size_t>(r)];
        layer.width = table->item(r, 2) != nullptr ? table->item(r, 2)->text().replace(QLatin1Char(','), QLatin1Char('.')).toDouble() : 0.0;
        layer.shown = table->item(r, 3)->checkState() == Qt::Checked;
        layer.printed = table->item(r, 4)->checkState() == Qt::Checked;
        const bool plain = layer.colour < 0 && layer.width <= 0.0 && layer.shown && layer.printed;
        const bool own = r >= 13;
        if (!layer.name.empty() && (!plain || own)) {
            drawing.layers.push_back(layer);
        }
    }
    commitDrawing(std::move(drawing), tr("Layers"));
}

// ---------------------------------------------------------------------------
// Writing out

std::vector<ctrl3d::geom::SheetPicture> MainWindow::drawingPictures(int onlySheet) {
    std::vector<ctrl3d::geom::SheetPicture> pictures;
    const Drawing& drawing = m_document.drawing();
    for (std::size_t s = 0; s < drawing.sheets.size(); ++s) {
        if (onlySheet < 0 || static_cast<int>(s) == onlySheet) {
            pictures.push_back(m_drawingBuilder->draw(drawing, s));
        }
    }
    return pictures;
}

void MainWindow::exportDrawing(const QString& kind) {
    if (!isDrawing()) {
        return;
    }
    if (kind == QLatin1String("dwg") && ctrl3d::geom::dwgConverter().empty()) {
        QMessageBox::information(this, tr("Export Drawing"),
                                 tr("DWG is a closed format: ctrl3CAD writes it through a converter, and none was found.\n\n"
                                    "Install the free ODA File Converter (opendesign.com) or LibreDWG (dxf2dwg), or choose "
                                    "the converter in Tools › Settings › Drawings. A DXF opens in every CAD program as it is."));
        return;
    }
    const QString base = m_filePath.isEmpty() ? QString::fromStdString(m_document.name())
                                               : QFileInfo(m_filePath).path() + QLatin1Char('/') +
                                                     QFileInfo(m_filePath).completeBaseName();
    const Drawing& drawing = m_document.drawing();
    QString suggested = base;
    if (kind != QLatin1String("pdf") && drawing.sheets.size() > 1) {
        suggested += QLatin1Char('_') + QString::fromStdString(drawing.sheets[static_cast<std::size_t>(m_sheet)].name);
    }
    suggested += QLatin1Char('.') + kind;
    QString path = QFileDialog::getSaveFileName(this, tr("Export Drawing"), suggested,
                                                QStringLiteral("%1 (*.%2)").arg(kind.toUpper(), kind));
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QLatin1Char('.') + kind, Qt::CaseInsensitive)) {
        path += QLatin1Char('.') + kind;
    }
    const auto pictures = drawingPictures(kind == QLatin1String("pdf") ? -1 : m_sheet);
    std::string error;
    if (!ctrl3d::geom::writeDrawing(pictures, path.toStdString(), error)) {
        QMessageBox::warning(this, tr("Export Drawing"),
                             tr("The file could not be written:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    statusBar()->showMessage(tr("Written: %1").arg(path), 5000);
}

void MainWindow::printDrawing() {
    if (!isDrawing()) {
        return;
    }
    const auto pictures = drawingPictures();
    if (pictures.empty()) {
        return;
    }
    QPrinter printer(QPrinter::HighResolution);
    const auto pageOf = [](const ctrl3d::geom::SheetPicture& picture) {
        return QPageSize(QSizeF(std::min(picture.width, picture.height), std::max(picture.width, picture.height)),
                         QPageSize::Millimeter);
    };
    printer.setPageSize(pageOf(pictures.front()));
    printer.setPageOrientation(pictures.front().width > pictures.front().height ? QPageLayout::Landscape
                                                                                 : QPageLayout::Portrait);
    printer.setFullPage(true);
    printer.setDocName(QString::fromStdString(m_document.name()));
    printer.setFromTo(1, static_cast<int>(pictures.size()));
    QPrintDialog dialog(&printer, this);
    dialog.setOption(QAbstractPrintDialog::PrintPageRange, true);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    int from = 1, to = static_cast<int>(pictures.size());
    if (printer.printRange() == QPrinter::PageRange) {
        from = std::max(1, printer.fromPage());
        to = std::min(to, printer.toPage());
    } else if (printer.printRange() == QPrinter::CurrentPage) {
        from = to = m_sheet + 1;
    }
    QPainter painter;
    for (int page = from; page <= to; ++page) {
        const ctrl3d::geom::SheetPicture& picture = pictures[static_cast<std::size_t>(page - 1)];
        printer.setPageSize(pageOf(picture));
        printer.setPageOrientation(picture.width > picture.height ? QPageLayout::Landscape : QPageLayout::Portrait);
        if (page == from) {
            if (!painter.begin(&printer)) {
                QMessageBox::warning(this, tr("Print"), tr("The printer could not be started."));
                return;
            }
        } else {
            printer.newPage();
        }
        painter.setRenderHint(QPainter::Antialiasing);
        // Dots per mm; the paper's lower left corner at the bottom of the page. A sheet larger
        // than the paper in the printer is shrunk to fit it.
        const QRectF area = printer.pageLayout().fullRectPixels(printer.resolution());
        const double dots = std::min(area.width() / picture.width, area.height() / picture.height);
        DrawingWidget::paintSheet(painter, picture, dots, QPointF(0.0, picture.height * dots), 0, {}, {}, 0, 0,
                                  [](const ctrl3d::geom::DrawingItem& item) { return item.printed; });
    }
    painter.end();
    statusBar()->showMessage(tr("Sent to the printer."), 4000);
}
