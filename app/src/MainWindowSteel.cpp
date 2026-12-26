// The checks of steel structures: a page for each study of core, made from its own list of fields,
// with what comes out beside it as they change, its model and drawing, its calculation as a PDF.

#include "MainWindow.h"

#include <QApplication>
#include <QBuffer>
#include <QCheckBox>
#include <QLineEdit>
#include <QComboBox>
#include <QDate>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLocale>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTextBrowser>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

#include <cmath>

#include "Theme.h"
#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/geom/IfcExport.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/geom/NcExport.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/JointFiles.h"

namespace core = ctrl3d::core;
namespace geom = ctrl3d::geom;

namespace {

std::string inWindow(const char* text) { return QApplication::translate("Joint", text).toStdString(); }
QString words(const char* text) { return QApplication::translate("Joint", text); }

// The picture as the report has it, for the window.
QImage pictureOf(const core::ReportFigure& figure, int wide) {
    std::vector<geom::DrawingItem> items;
    const double paper = 176.0, high = geom::figureItems(figure, 0.0, 0.0, paper, 72.0, items);
    if (high <= 0.0) return {};
    const double k = 2.0 * wide / paper;  // twice as fine as it is shown
    QImage image(2 * wide, static_cast<int>(high * k), QImage::Format_ARGB32_Premultiplied);
    image.fill(Qt::white);
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    const auto at = [&](const std::array<double, 2>& p) { return QPointF(p[0] * k, (high - p[1]) * k); };
    for (const geom::DrawingItem& item : items) {
        const QColor colour = item.colour < 0 ? QColor(Qt::black) : QColor(static_cast<QRgb>(item.colour));
        if (item.kind == geom::DrawingItem::Kind::Text) {
            QFont font = painter.font();
            font.setPixelSize(static_cast<int>(item.height * 1.4 * k));
            painter.setFont(font);
            painter.setPen(colour);
            const QPointF p = at(item.points[0]);
            const QRectF room(p.x() - (item.align == 0 ? 0.0 : item.align == 1 ? 500.0 : 1000.0), p.y() - 50.0, 1000.0, 100.0);
            painter.drawText(room, Qt::AlignVCenter | (item.align == 0 ? Qt::AlignLeft : item.align == 1 ? Qt::AlignHCenter : Qt::AlignRight), QString::fromStdString(item.text));
            continue;
        }
        QPolygonF line;
        for (const auto& p : item.points) line << at(p);
        QPen pen(colour, std::max(item.width * k, 1.0));
        if (item.pen == geom::DrawingItem::Pen::Hidden) pen.setStyle(Qt::DashLine);
        painter.setPen(item.filled ? QPen(Qt::NoPen) : pen);
        painter.setBrush(item.filled ? QBrush(colour) : QBrush(Qt::NoBrush));
        if (item.filled) painter.drawPolygon(line, Qt::WindingFill);
        else painter.drawPolyline(line);
    }
    painter.end();
    return image;
}

QString percent(double use) {
    return use >= 98.99 ? QStringLiteral("&gt; 9900 %") : QStringLiteral("%1 %").arg(std::ceil(use * 100.0 - 1e-6), 0, 'f', 0);
}
QString shown(const std::string& text) { return QString::fromStdString(text).toHtmlEscaped(); }

QString pageOf(const core::JointReport& r, int wide) {
    const auto colour = [](bool good) { return good ? QStringLiteral("#2e9e4a") : QStringLiteral("#d0453a"); };
    QString html = QStringLiteral("<h3>%1</h3><p style='color:%2'><b>%3 &nbsp; %4 %5</b></p>")
                       .arg(shown(r.subtitle), colour(r.worst <= 1.0), shown(r.verdict), shown(r.useHeading), percent(r.worst));
    for (const core::ReportFigure& figure : r.figures) {
        const QImage image = pictureOf(figure, wide);
        if (image.isNull()) continue;
        QByteArray bytes;
        QBuffer buffer(&bytes);
        buffer.open(QIODevice::WriteOnly);
        image.save(&buffer, "PNG");
        html += QStringLiteral("<p><small>%1</small><br><img width='%2' src='data:image/png;base64,%3'></p>")
                    .arg(shown(figure.caption)).arg(wide).arg(QString::fromLatin1(bytes.toBase64()));
    }
    html += QStringLiteral("<h4>%1</h4><table width='100%' cellpadding='2'>").arg(shown(r.checksHeading));
    for (const core::ReportCheck& c : r.checks) {
        const QString forces = c.resistance.empty() ? QString() : QStringLiteral("%1 / %2 %3").arg(shown(c.acting), shown(c.resistance), shown(c.unit));
        html += QStringLiteral("<tr><td>%1</td><td align='right'>%2</td><td align='right' style='color:%3'><b>%4</b></td><td><small>%5</small></td></tr>")
                    .arg(shown(c.text), forces, colour(c.use <= 1.0), percent(c.use), shown(c.clause));
    }
    html += QStringLiteral("</table>");
    for (const core::ReportSection& s : r.sections) {
        html += QStringLiteral("<h4>%1</h4><table width='100%' cellpadding='1'>").arg(shown(s.heading));
        for (const core::ReportLine& l : s.lines)
            html += QStringLiteral("<tr><td>%1</td><td>%2</td><td align='right'>%3 %4</td><td><small>%5</small></td></tr>").arg(shown(l.text), shown(l.symbol), shown(l.value), shown(l.unit), shown(l.clause));
        html += QStringLiteral("</table>");
    }
    if (!r.notes.empty()) {
        html += QStringLiteral("<h4>%1</h4><ul>").arg(shown(r.notesHeading));
        for (const std::string& note : r.notes) html += QStringLiteral("<li>%1</li>").arg(shown(note));
        html += QStringLiteral("</ul>");
    }
    return html;
}

struct Page {
    core::SteelStudy* study = nullptr;
    std::vector<core::SteelField> fields;
    std::vector<QWidget*> rows;        // of each field
    std::vector<std::function<void()>> show;  // puts the study's value into its boxes
    QFormLayout* form = nullptr;
    QTextBrowser* out = nullptr;
    std::optional<core::JointReport> report;
};

}  // namespace

void MainWindow::showSteelStructures() {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Steel Structures"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* tabs = new QTabWidget(&dialog);
    layout->addWidget(tabs);
    const auto studies = core::steelStudies();
    std::vector<Page> pages(studies.size());
    QTimer wait;
    wait.setSingleShot(true);
    wait.setInterval(250);
    auto* withNc = new QCheckBox(tr("With NC files (DSTV)"), &dialog);
    withNc->setToolTip(tr("Beside the model a *.nc1 file of every bar and plate for the saw, the drill line and the plate cutter"));
    QPushButton design(tr("Find the Sizes")), model(tr("Create 3D Model and Drawing...")), save(tr("Calculation (PDF)...")), bill(tr("Bill and Price..."));
    bill.setToolTip(tr("Steel, bolts, cladding, concrete and work with your own prices, the bars' cutting plan; saved as an Excel workbook"));
    bool filling = false;
    const auto changed = [&] {
        if (!filling) wait.start();
    };
    for (std::size_t i = 0; i < studies.size(); ++i) {
        Page& page = pages[i];
        page.study = studies[i].get();
        page.fields = page.study->fields();
        auto* split = new QSplitter(tabs);
        auto* scroll = new QScrollArea(split);
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        auto* body = new QWidget(scroll);
        page.form = new QFormLayout(body);
        std::string group;
        for (const core::SteelField& f : page.fields) {
            if (group != f.group) {
                group = f.group;
                page.form->addRow(new QLabel(QStringLiteral("<b>%1</b>").arg(words(f.group).toHtmlEscaped()), body));
            }
            QWidget* row = nullptr;
            using Kind = core::SteelField::Kind;
            switch (f.kind) {
                case Kind::Number: {
                    auto* box = new QDoubleSpinBox(body);
                    box->setRange(f.low, f.high);
                    box->setDecimals(f.decimals);
                    box->setSingleStep(f.decimals == 0 ? (f.high > 2000.0 ? 100.0 : 10.0) : f.decimals == 1 ? 1.0 : 0.05);
                    box->setSuffix(f.unit.empty() ? QString() : f.unit == "°" ? QStringLiteral("°") : QStringLiteral(" ") + QString::fromStdString(f.unit));
                    box->setKeyboardTracking(false);
                    page.show.push_back([box, at = f.number] { box->setValue(*at); });
                    connect(box, &QDoubleSpinBox::valueChanged, &dialog, [&changed, at = f.number](double value) { *at = value, changed(); });
                    row = box;
                    break;
                }
                case Kind::Whole: {
                    auto* box = new QSpinBox(body);
                    box->setRange(static_cast<int>(f.low), static_cast<int>(f.high));
                    box->setKeyboardTracking(false);
                    page.show.push_back([box, at = f.whole] { box->setValue(*at); });
                    connect(box, &QSpinBox::valueChanged, &dialog, [&changed, at = f.whole](int value) { *at = value, changed(); });
                    row = box;
                    break;
                }
                case Kind::Flag: {
                    auto* box = new QCheckBox(words(f.label), body);
                    page.show.push_back([box, at = f.flag] { box->setChecked(*at); });
                    connect(box, &QCheckBox::toggled, &dialog, [&changed, at = f.flag](bool value) { *at = value, changed(); });
                    row = box;
                    break;
                }
                case Kind::Choice: {
                    auto* box = new QComboBox(body);
                    for (const auto& [id, label] : f.choices) box->addItem(words(label));
                    page.show.push_back([box, at = f.whole] { box->setCurrentIndex(*at); });
                    connect(box, &QComboBox::currentIndexChanged, &dialog, [&changed, at = f.whole](int value) { *at = value, changed(); });
                    row = box;
                    break;
                }
                case Kind::Text: {
                    auto* box = new QComboBox(body);
                    for (const std::string& each : f.options) box->addItem(QString::fromStdString(each));
                    page.show.push_back([box, at = f.text] { box->setCurrentText(QString::fromStdString(*at)); });
                    connect(box, &QComboBox::currentTextChanged, &dialog, [&changed, at = f.text](const QString& value) { *at = value.toStdString(), changed(); });
                    row = box;
                    break;
                }
                case Kind::Numbers: {
                    auto* line = new QLineEdit(body);
                    page.show.push_back([line, f] { line->setText(QString::fromStdString(core::fieldText(f))); });
                    // What cannot be read goes back to what it was.
                    connect(line, &QLineEdit::editingFinished, &dialog, [&changed, line, f] {
                        const std::string before = core::fieldText(f), now = line->text().toStdString();
                        if (now == before) return;
                        core::setField(f, now);
                        line->setText(QString::fromStdString(core::fieldText(f)));
                        if (core::fieldText(f) != before) changed();
                    });
                    row = line;
                    break;
                }
                case Kind::Profile: {
                    auto* pair = new QWidget(body);
                    auto* lay = new QHBoxLayout(pair);
                    lay->setContentsMargins(0, 0, 0, 0);
                    auto* kind = new QComboBox(pair);
                    auto* size = new QComboBox(pair);
                    size->setMinimumContentsLength(8);
                    using Tool = core::ToolboxKind;
                    for (const Tool each : f.kinds) {
                        const QString name = each == Tool::IBeam ? QStringLiteral("IPE") : each == Tool::WideBeamA ? QStringLiteral("HEA") : each == Tool::WideBeamB ? QStringLiteral("HEB")
                                             : each == Tool::WideBeamM ? QStringLiteral("HEM") : each == Tool::Channel ? QStringLiteral("UPE") : each == Tool::ChannelN ? QStringLiteral("UPN")
                                             : each == Tool::ZPurlin ? tr("Z, cold-formed") : each == Tool::CPurlin ? tr("C, cold-formed")
                                             : each == Tool::EqualAngle ? tr("L equal") : each == Tool::UnequalAngle ? tr("L unequal") : each == Tool::SquareTube ? tr("Square tube")
                                             : each == Tool::RectTube ? tr("Rectangular tube") : each == Tool::HotSquareTube ? tr("Square tube, hot finished")
                                             : each == Tool::HotRectTube ? tr("Rectangular tube, hot finished") : each == Tool::RoundTube ? tr("Round tube") : tr("Flat bar");
                        kind->addItem(name, static_cast<int>(each));
                    }
                    lay->addWidget(kind);
                    lay->addWidget(size, 1);
                    const auto fill = [size, of = f.profile, at = f.text] {
                        const QSignalBlocker quiet(size);
                        size->clear();
                        for (const std::string& each : core::toolboxSizes(*of)) size->addItem(QString::fromStdString(each));
                        const int found = size->findText(QString::fromStdString(*at));
                        size->setCurrentIndex(found >= 0 ? found : size->count() / 2);
                        *at = size->currentText().toStdString();
                    };
                    page.show.push_back([kind, fill, of = f.profile] {
                        const QSignalBlocker quiet(kind);
                        kind->setCurrentIndex(kind->findData(static_cast<int>(*of)));
                        fill();
                    });
                    connect(kind, &QComboBox::currentIndexChanged, &dialog, [&changed, kind, fill, of = f.profile] {
                        *of = static_cast<Tool>(kind->currentData().toInt());
                        fill();
                        changed();
                    });
                    connect(size, &QComboBox::currentTextChanged, &dialog, [&changed, at = f.text](const QString& value) { *at = value.toStdString(), changed(); });
                    row = pair;
                    break;
                }
            }
            if (f.kind == Kind::Flag) page.form->addRow(QString(), row);
            else page.form->addRow(words(f.label) + QLatin1Char(':'), row);
            page.rows.push_back(row);
        }
        scroll->setWidget(body);
        page.out = new QTextBrowser(split);
        page.out->setOpenLinks(false);
        split->addWidget(scroll);
        split->addWidget(page.out);
        split->setStretchFactor(0, 0);
        split->setStretchFactor(1, 1);
        scroll->setMinimumWidth(std::min(body->sizeHint().width() + scroll->verticalScrollBar()->sizeHint().width() + 8, 700));
        page.out->setMinimumWidth(480);
        tabs->addTab(split, words(page.study->title()));
    }
    const auto current = [&]() -> Page& { return pages[static_cast<std::size_t>(tabs->currentIndex())]; };
    const auto refresh = [&] {
        Page& page = current();
        for (std::size_t i = 0; i < page.fields.size(); ++i)
            page.form->setRowVisible(page.rows[i], !page.fields[i].shown || page.fields[i].shown());
        page.report = page.study->report(inWindow);
        const int was = page.out->verticalScrollBar()->value();
        page.out->setHtml(page.report ? pageOf(*page.report, std::max(page.out->viewport()->width() - 30, 400))
                                      : QStringLiteral("<p style='color:#d0453a'><b>%1</b></p>").arg(tr("These sizes make no sense together.").toHtmlEscaped()));
        page.out->verticalScrollBar()->setValue(was);
        design.setVisible(page.study->canDesign());
        model.setVisible(page.study->hasModel());
        withNc->setVisible(page.study->hasModel());
        model.setEnabled(page.report.has_value());
        bill.setVisible(page.study->hasModel());
        bill.setEnabled(page.report.has_value());
        save.setEnabled(page.report.has_value());
    };
    const auto put = [&] {
        filling = true;
        for (const auto& each : current().show) each();
        filling = false;
        refresh();
    };
    connect(&wait, &QTimer::timeout, &dialog, refresh);
    connect(tabs, &QTabWidget::currentChanged, &dialog, put);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    for (QPushButton* each : {&design, &model, &save, &bill}) {
        buttons->addButton(each, QDialogButtonBox::ActionRole);
        each->setAutoDefault(false);  // Enter in a field must not start them
    }
    buttons->addButton(withNc, QDialogButtonBox::ActionRole);
    connect(&design, &QPushButton::clicked, &dialog, [&] {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const bool found = current().study->design();
        put();
        QApplication::restoreOverrideCursor();
        if (!found) QMessageBox::information(&dialog, tr("Find the Sizes"), tr("No size of these kinds carries it."));
    });
    QSettings settings;
    withNc->setChecked(settings.value(QStringLiteral("steel/nc"), false).toBool());
    const QString start = settings.value(QStringLiteral("joint/modelFolder"), QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
    const auto drawingOf = [&](const core::JointModel& joint, const std::string& path) {
        if (!m_drawingBuilder) refreshDrawingBuilder();
        core::Document made = geom::jointDrawing(*m_drawingBuilder, joint, path, freshDrawing(QString::fromStdString(path)).sheets.front());
        core::Drawing named = made.drawing();
        named.sheets[0].name = words(current().study->title()).toStdString();
        nameDrawingViews(named);
        // Each kind may go on over several sheets: "Bars 2".
        for (std::size_t i = 1; i < named.sheets.size(); ++i) {
            const QString old = QString::fromStdString(named.sheets[i].name);
            for (const auto& [from, to] : {std::pair{QStringLiteral("Plates"), QString::fromStdString(joint.plates)}, std::pair{QStringLiteral("Bars"), QString::fromStdString(joint.bars)}, std::pair{QStringLiteral("Parts list"), tr("Parts list")}}) {
                if (to.isEmpty() || (old != from && !old.startsWith(from + QLatin1Char(' ')))) continue;
                named.sheets[i].name = (to.at(0).toUpper() + to.mid(1) + old.mid(from.size())).toStdString();
            }
        }
        made.setDrawing(std::move(named));
        return made;
    };
    const auto failed = [&](const QString& title, const std::string& error) {
        QMessageBox::warning(&dialog, title, tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
    };
    connect(&save, &QPushButton::clicked, &dialog, [&] {
        refresh();
        const Page& page = current();
        if (!page.report) return;
        QString name = QString::fromStdString(page.report->subtitle + ".pdf");
        name.replace(QLatin1Char('/'), QLatin1Char('-'));
        QString file = QFileDialog::getSaveFileName(&dialog, tr("Calculation"), QDir(start).filePath(name), QStringLiteral("PDF (*.pdf)"));
        if (file.isEmpty()) return;
        if (!file.endsWith(QStringLiteral(".pdf"), Qt::CaseInsensitive)) file += QStringLiteral(".pdf");
        QApplication::setOverrideCursor(Qt::WaitCursor);
        std::string error;
        std::optional<core::Document> drawing;
        QTemporaryDir passing;
        if (page.study->hasModel() && page.report->figures.empty() && passing.isValid()) {
            if (auto joint = page.study->model(&error)) {
                core::nameJoint(*joint, inWindow);
                const std::string path = ctrl3d::io::writeJointModel(*joint, passing.path().toStdString(), error);
                if (!path.empty()) drawing = drawingOf(*joint, path);
            }
        }
        geom::ReportHeader header;
        header.company = m_settings.drawingCompany.toStdString();
        header.author = m_settings.drawingAuthor.toStdString();
        header.date = QLocale().toString(QDate::currentDate(), QLocale::ShortFormat).toStdString();
        const auto sheets = geom::jointReportPages(*page.report, header, drawing ? &drawing->drawing() : nullptr, m_drawingBuilder.get());
        const bool ok = geom::writeDrawing(sheets, file.toStdString(), error);
        QApplication::restoreOverrideCursor();
        if (!ok) return failed(tr("Calculation"), error);
        QDesktopServices::openUrl(QUrl::fromLocalFile(file));
    });
    connect(&bill, &QPushButton::clicked, &dialog, [&] {
        refresh();
        if (current().report) showSteelBill(*current().study, &dialog);
    });
    QString made, madeDrawing;
    QStringList madeNotes;
    connect(&model, &QPushButton::clicked, &dialog, [&] {
        std::string error;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        auto joint = current().study->model(&error);
        QApplication::restoreOverrideCursor();
        if (!joint) {
            QMessageBox::warning(&dialog, tr("Create 3D Model"), tr("The joint cannot be modelled: %1").arg(QString::fromStdString(core::jointNote(error, inWindow))));
            return;
        }
        core::nameJoint(*joint, inWindow);
        const QString folder = QFileDialog::getExistingDirectory(&dialog, tr("Where the model's own folder goes"), start);
        if (folder.isEmpty()) return;
        settings.setValue(QStringLiteral("joint/modelFolder"), folder);
        QApplication::setOverrideCursor(Qt::WaitCursor);
        const std::string path = ctrl3d::io::writeJointModel(*joint, folder.toStdString(), error);
        if (path.empty()) {
            QApplication::restoreOverrideCursor();
            return failed(tr("Create 3D Model"), error);
        }
        made = QString::fromStdString(path);
        const auto drawing = drawingOf(*joint, path);
        madeDrawing = made.left(made.size() - static_cast<int>(qstrlen("ctrl3dasm"))) + QStringLiteral("ctrl3ddrw");
        const bool ok = ctrl3d::io::save(drawing, madeDrawing.toStdString(), error);
        std::optional<geom::NcJob> job;
        const std::string ncFolder = made.left(made.size() - static_cast<int>(qstrlen(".ctrl3dasm"))).toStdString() + " - NC";
        if (withNc->isChecked()) job = geom::ncJob(*m_kernel, *joint);
        const bool filed = !job || !geom::writeNc(*job, ncFolder, error).empty();
        QApplication::restoreOverrideCursor();
        if (!ok) {
            failed(tr("Create 3D Model"), error);
            madeDrawing.clear();
        }
        if (!filed) failed(tr("NC Files"), error);
        else if (job) showNcResult(*job, QString::fromStdString(ncFolder), &dialog);
        for (const std::string& note : joint->notes) madeNotes << QString::fromStdString(core::jointNote(note, inWindow));
        dialog.accept();
    });
    layout->addWidget(buttons);
    const QRect room = screen() != nullptr ? screen()->availableGeometry() : QRect(0, 0, 1280, 900);
    dialog.resize(std::min(1240, room.width() - 60), std::min(860, room.height() - 80));
    tabs->setCurrentIndex(std::clamp(settings.value(QStringLiteral("steel/page"), 0).toInt(), 0, tabs->count() - 1));
    QTimer::singleShot(0, &dialog, put);  // when the page knows how wide it is
    dialog.exec();
    settings.setValue(QStringLiteral("steel/page"), tabs->currentIndex());
    settings.setValue(QStringLiteral("steel/nc"), withNc->isChecked());
    // The buttons live here, not in the dialog.
    for (QPushButton* each : {&design, &model, &save, &bill}) each->setParent(nullptr);
    if (made.isEmpty()) return;
    if (isAssembly()) {
        insertComponentFiles({made});
    } else {
        if (!madeDrawing.isEmpty()) openFile(madeDrawing);
        openFile(made);
    }
    statusBar()->showMessage(tr("The model is written to %1").arg(made) + (madeNotes.isEmpty() ? QString() : QStringLiteral(" - ") + madeNotes.join(QStringLiteral("; "))), 15000);
}

void MainWindow::showNcResult(const geom::NcJob& job, const QString& folder, QWidget* over) {
    int pieces = 0;
    double weight = 0.0;
    for (const core::NcPiece& each : job.pieces) pieces += each.quantity, weight += each.quantity * core::ncWeight(each);
    for (const geom::TubeTemplate& each : job.tubes) pieces += each.quantity, weight += each.quantity * each.mass;
    QMessageBox box(QMessageBox::Information, tr("NC Files"),
                    tr("%1 files for %2 pieces, %3 kg, are written to\n%4").arg(job.pieces.size() + job.tubes.size()).arg(pieces).arg(weight, 0, 'f', 0).arg(folder), QMessageBox::Ok, over);
    if (!job.tubes.empty()) box.setInformativeText(tr("%1 of them are the cuts of round tubes rolled out flat (DXF, 1:1): to print and wrap round the tube.").arg(job.tubes.size()));
    if (!job.left.empty()) {
        QStringList left;
        for (const std::string& each : job.left) {
            // "name, feature: why" - the reason in the window's language.
            const auto colon = each.find(": ");
            left << QString::fromStdString(each.substr(0, colon + 2)) + QString::fromStdString(core::jointNote(each.substr(colon + 2), inWindow));
        }
        box.setInformativeText(box.informativeText() + (job.tubes.empty() ? QString() : QStringLiteral("\n")) + tr("%1 were left out or are to be checked.").arg(job.left.size()));
        box.setDetailedText(left.join(QLatin1Char('\n')));
    }
    box.exec();
}

void MainWindow::exportIfc() {
    if (m_document.type() == core::DocumentType::Drawing) {
        statusBar()->showMessage(tr("A drawing is no building model: open its part or assembly."), 6000);
        return;
    }
    QDialog ask(this);
    ask.setWindowTitle(tr("Export IFC"));
    auto* form = new QFormLayout(&ask);
    QSettings settings;
    auto* grade = new QComboBox;
    for (const core::SteelGrade& each : core::steelGrades()) grade->addItem(QString::fromStdString(each.name));
    grade->setCurrentText(settings.value(QStringLiteral("nc/grade"), QStringLiteral("S235")).toString());
    form->addRow(tr("Steel where a part says none:"), grade);
    auto* bolts = new QCheckBox(tr("With bolts, nuts and washers"));
    bolts->setChecked(settings.value(QStringLiteral("ifc/fasteners"), true).toBool());
    form->addRow(bolts);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(buttons, &QDialogButtonBox::accepted, &ask, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &ask, &QDialog::reject);
    form->addRow(buttons);
    if (ask.exec() != QDialog::Accepted) return;
    const QString start = m_filePath.isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + QLatin1Char('/') + tr("Model") : QFileInfo(m_filePath).absolutePath() + QLatin1Char('/') + QFileInfo(m_filePath).completeBaseName();
    QString path = QFileDialog::getSaveFileName(this, tr("Export IFC"), start + QStringLiteral(".ifc"), tr("IFC building model (*.ifc)"));
    if (path.isEmpty()) return;
    if (!path.endsWith(QStringLiteral(".ifc"), Qt::CaseInsensitive)) path += QStringLiteral(".ifc");
    settings.setValue(QStringLiteral("nc/grade"), grade->currentText());
    settings.setValue(QStringLiteral("ifc/fasteners"), bolts->isChecked());
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const geom::DocumentLoader load = [](const std::string& from, core::Document& out, std::string& why) { return ctrl3d::io::load(from, out, why); };
    geom::IfcOptions options;
    options.fasteners = bolts->isChecked(), options.grade = grade->currentText().toStdString();
    geom::IfcSummary told;
    std::string error;
    geom::AssemblyBuilder alone(*m_kernel, load);     // of a part
    const bool written = geom::exportIfc(m_assemblyBuilder ? *m_assemblyBuilder : alone, m_document, load, path.toStdString(), options, told, error);
    QApplication::restoreOverrideCursor();
    if (!written) {
        QMessageBox::warning(this, tr("Export IFC"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
    } else if (!told.missing.empty()) {
        QMessageBox::information(this, tr("Export IFC"), tr("Saved: %1 (some components are missing: %2)").arg(path, QString::fromStdString(told.missing.front())));
    } else {
        statusBar()->showMessage(tr("Saved: %1").arg(path) + QStringLiteral(" · ") + tr("%1 elements, %2 of them bars with a profile and an axis").arg(told.elements).arg(told.members), 10000);
    }
}

void MainWindow::exportNc() {
    if (m_document.type() == core::DocumentType::Drawing) {
        statusBar()->showMessage(tr("A drawing has no bars or plates: open its part or assembly."), 6000);
        return;
    }
    QStringList grades;
    for (const core::SteelGrade& each : core::steelGrades()) grades << QString::fromStdString(each.name);
    QSettings settings;
    bool ok = false;
    const QString grade = QInputDialog::getItem(this, tr("NC Files"), tr("Steel:"), grades, std::max<qsizetype>(0, grades.indexOf(settings.value(QStringLiteral("nc/grade"), QStringLiteral("S235")).toString())), false, &ok);
    if (!ok) return;
    const QString start = m_filePath.isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) : QFileInfo(m_filePath).absolutePath();
    const QString folder = QFileDialog::getExistingDirectory(this, tr("Where the NC files go"), start);
    if (folder.isEmpty()) return;
    settings.setValue(QStringLiteral("nc/grade"), grade);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const geom::NcJob job = geom::ncJob(*m_kernel, m_document, grade.toStdString(), [](const std::string& path, core::Document& out) {
        std::string why;
        return ctrl3d::io::load(path, out, why);
    });
    std::string error;
    const bool written = (!job.pieces.empty() || !job.tubes.empty()) && !geom::writeNc(job, folder.toStdString(), error).empty();
    QApplication::restoreOverrideCursor();
    if (job.pieces.empty() && job.tubes.empty()) {
        QMessageBox::information(this, tr("NC Files"), tr("Nothing here is a bar or a plate."));
    } else if (!written) {
        QMessageBox::warning(this, tr("NC Files"), tr("The file could not be saved:\n%1").arg(QString::fromStdString(error)));
    } else {
        showNcResult(job, folder, this);
    }
}
