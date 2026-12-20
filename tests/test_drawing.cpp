#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <string>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/DrawingModel.h"
#include "ctrl3d/geom/DxfImport.h"
#include "ctrl3d/io/DocumentFile.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

double dot(const Vec3d& a, const Vec3d& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

bool same(const Vec3d& a, const Vec3d& b) {
    return std::abs(a[0] - b[0]) < 1e-9 && std::abs(a[1] - b[1]) < 1e-9 && std::abs(a[2] - b[2]) < 1e-9;
}

}  // namespace

TEST_CASE("Sheets have the paper sizes of ISO 216") {
    CHECK(sheetSize(SheetFormat::A4, false) == std::array<double, 2>{210.0, 297.0});
    CHECK(sheetSize(SheetFormat::A3, true) == std::array<double, 2>{420.0, 297.0});
    CHECK(sheetSize(SheetFormat::A0, true) == std::array<double, 2>{1189.0, 841.0});
    CHECK(sheetSize(SheetFormat::Custom, true, 500.0, 250.0) == std::array<double, 2>{500.0, 250.0});
    for (const SheetFormat format : {SheetFormat::A4, SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0}) {
        CHECK(sheetFormatFrom(toString(format)) == format);
    }
}

TEST_CASE("Named views look the way the 3D window does") {
    const auto front = namedOrientation("front");
    REQUIRE(front);
    CHECK(same(front->up(), {0, 1, 0}));
    // From above: x to the right, the front of the model at the bottom of the paper.
    CHECK(same(namedOrientation("top")->up(), {0, 0, -1}));
    CHECK(same(namedOrientation("right")->up(), {0, 1, 0}));
    CHECK(same(namedOrientation("right")->right, {0, 0, -1}));
    for (const char* name : {"front", "back", "top", "bottom", "left", "right", "isometric", "dimetric", "trimetric"}) {
        const auto orientation = namedOrientation(name);
        REQUIRE(orientation);
        CAPTURE(name);
        CHECK(std::abs(dot(orientation->eye, orientation->right)) < 1e-3);
        CHECK(orientationName(*orientation) == name);
    }
    CHECK_FALSE(namedOrientation("sideways"));
}

TEST_CASE("Projected views follow first and third angle") {
    const ViewOrientation front = *namedOrientation("front");
    // First angle: the view from above lies below, the view from the left lies on the right.
    CHECK(orientationName(projectedOrientation(front, ViewSide::Below, Projection::FirstAngle)) == "top");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Right, Projection::FirstAngle)) == "left");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Above, Projection::FirstAngle)) == "bottom");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Left, Projection::FirstAngle)) == "right");
    // Third angle: what lies on a side is what is seen from it.
    CHECK(orientationName(projectedOrientation(front, ViewSide::Above, Projection::ThirdAngle)) == "top");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Right, Projection::ThirdAngle)) == "right");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Below, Projection::ThirdAngle)) == "bottom");
    CHECK(orientationName(projectedOrientation(front, ViewSide::Left, Projection::ThirdAngle)) == "left");
    // Twice round the same way comes to the back.
    const ViewOrientation side = projectedOrientation(front, ViewSide::Right, Projection::ThirdAngle);
    CHECK(orientationName(projectedOrientation(side, ViewSide::Right, Projection::ThirdAngle)) == "back");
}

TEST_CASE("A projected view keeps in line with its parent and what it shows when the projection changes") {
    Drawing drawing;
    DrawingView front;
    front.id = 1;
    front.source = "/models/part.ctrl3d";
    front.position = {100.0, 200.0};
    DrawingView top;
    top.id = 2;
    top.parent = 1;
    top.side = ViewSide::Below;
    top.offset = 80.0;
    drawing.sheets.front().views = {front, top};
    drawing.sheets.front().scaleNumerator = 1.0;
    drawing.sheets.front().scaleDenominator = 2.0;
    const DrawingView& below = drawing.sheets.front().views[1];
    CHECK(drawing.viewPosition(below).x == Approx(100.0));
    CHECK(drawing.viewPosition(below).y == Approx(120.0));
    CHECK(drawing.viewSource(below) == "/models/part.ctrl3d");
    CHECK(drawing.viewScale(below) == Approx(0.5));
    CHECK(orientationName(drawing.viewOrientation(below)) == "top");
    // Moving the parent moves it along.
    drawing.sheets.front().views[0].position = {150.0, 210.0};
    CHECK(drawing.viewPosition(drawing.sheets.front().views[1]).x == Approx(150.0));
    // In third angle it is still the view from above, now above.
    drawing.sheets.front().setProjection(Projection::ThirdAngle);
    CHECK(drawing.sheets.front().views[1].side == ViewSide::Above);
    CHECK(orientationName(drawing.viewOrientation(drawing.sheets.front().views[1])) == "top");
    CHECK(drawing.viewPosition(drawing.sheets.front().views[1]).y == Approx(290.0));
}

TEST_CASE("Standard scales") {
    CHECK(scaleText(1, 2) == "1:2");
    CHECK(scaleText(5, 1) == "5:1");
    CHECK(fittingScale(300, 100, 280, 200) == std::array<double, 2>{1, 2});
    CHECK(fittingScale(20, 10, 280, 200) == std::array<double, 2>{10, 1});
    CHECK(fittingScale(150, 150, 280, 200) == std::array<double, 2>{1, 1});
    CHECK(fittingScale(100, 100, 280, 200) == std::array<double, 2>{2, 1});
    CHECK(defaultProjection(DrawingStandard::ASME) == Projection::ThirdAngle);
    CHECK(defaultProjection(DrawingStandard::STN) == Projection::FirstAngle);
    CHECK(styleOf(DrawingStandard::ASME).visible == Approx(0.6));
    CHECK(styleOf(DrawingStandard::ISO).visible == Approx(0.5));
}

TEST_CASE("A drawing is saved and read back with its model paths next to it") {
    namespace fs = std::filesystem;
    const fs::path folder = fs::temp_directory_path() / "ctrl3d_drawing_io";
    fs::create_directories(folder / "parts");
    Document document(DocumentType::Drawing, "Výkres");
    Drawing drawing;
    Sheet& sheet = drawing.sheets.front();
    sheet.format = SheetFormat::A2;
    sheet.standard = DrawingStandard::ASME;
    sheet.projection = Projection::ThirdAngle;
    sheet.scaleNumerator = 1.0;
    sheet.scaleDenominator = 5.0;
    sheet.titleBlock.fields["title"] = "Rám – zváraný";
    sheet.titleBlock.captions["title"] = "Názov";
    DrawingView base;
    base.id = 4;
    base.name = "Front";
    base.source = (folder / "parts" / "frame.ctrl3d").string();
    base.orientation = *namedOrientation("isometric");
    base.position = {150.0, 120.0};
    base.scale = 0.25;
    base.hiddenLines = true;
    base.label = "Pohľad A";
    DrawingView side;
    side.id = 7;
    side.parent = 4;
    side.side = ViewSide::Right;
    side.offset = 90.0;
    sheet.views = {base, side};
    drawing.nextViewId = 8;
    Sheet second;
    second.name = "Detaily";
    second.format = SheetFormat::Custom;
    second.customWidth = 600.0;
    second.customHeight = 300.0;
    drawing.sheets.push_back(second);
    document.setDrawing(drawing);
    const std::string path = (folder / "drawing.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    // On disk the model is found from the drawing's folder.
    CHECK(ctrl3d::io::toJson(document).find("frame.ctrl3d") != std::string::npos);
    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    REQUIRE(loaded.type() == DocumentType::Drawing);
    CHECK(loaded.name() == "Výkres");
    const Drawing& back = loaded.drawing();
    REQUIRE(back.sheets.size() == 2);
    const Sheet& first = back.sheets.front();
    CHECK(first.format == SheetFormat::A2);
    CHECK(first.standard == DrawingStandard::ASME);
    CHECK(first.projection == Projection::ThirdAngle);
    CHECK(first.scaleDenominator == Approx(5.0));
    CHECK(first.titleBlock.fields.at("title") == "Rám – zváraný");
    CHECK(first.titleBlock.captions.at("title") == "Názov");
    REQUIRE(first.views.size() == 2);
    CHECK(fs::path(first.views[0].source) == fs::path(base.source).lexically_normal());
    CHECK(first.views[0].scale == Approx(0.25));
    CHECK(first.views[0].hiddenLines);
    CHECK(first.views[0].label == "Pohľad A");
    CHECK(orientationName(first.views[0].orientation) == "isometric");
    CHECK(first.views[1].parent == 4);
    CHECK(first.views[1].side == ViewSide::Right);
    CHECK(first.views[1].offset == Approx(90.0));
    CHECK(back.nextViewId == 8);
    CHECK(back.sheets[1].format == SheetFormat::Custom);
    CHECK(back.sheets[1].size() == std::array<double, 2>{600.0, 300.0});
    fs::remove_all(folder);
}

TEST_CASE("A drawing change is undone and redone") {
    Document document(DocumentType::Drawing, "Drawing1");
    History history;
    Drawing changed = document.drawing();
    changed.sheets.front().format = SheetFormat::A1;
    REQUIRE(history.execute(document, std::make_unique<SetDrawingCommand>(changed, "Change sheet")));
    CHECK(document.drawing().sheets.front().format == SheetFormat::A1);
    REQUIRE(history.undo(document));
    CHECK(document.drawing().sheets.front().format == SheetFormat::A3);
    REQUIRE(history.redo(document));
    CHECK(document.drawing().sheets.front().format == SheetFormat::A1);
    // Not on a part.
    Document part;
    CHECK_FALSE(history.execute(part, std::make_unique<SetDrawingCommand>(changed, "Change sheet")));
}

TEST_CASE("An empty sheet has its frame, zones and title block, in every file") {
    auto kernel = ctrl3d::geom::createKernel();
    ctrl3d::geom::DrawingBuilder builder(*kernel, {});
    Drawing drawing;
    drawing.sheets.front().titleBlock.fields["title"] = "Žltý kôň – ďaľšie ľščťžýáíé";
    const ctrl3d::geom::SheetPicture picture = builder.draw(drawing, 0);
    CHECK(picture.width == Approx(420.0));
    CHECK(picture.height == Approx(297.0));
    bool frame = false, title = false;
    int zones = 0;
    for (const auto& item : picture.items) {
        frame = frame || (item.layer == "FRAME" && item.kind == ctrl3d::geom::DrawingItem::Kind::Polyline);
        title = title || item.text == drawing.sheets.front().titleBlock.fields["title"];
        zones += item.layer == "FRAME" && item.kind == ctrl3d::geom::DrawingItem::Kind::Text ? 1 : 0;
    }
    CHECK(frame);
    CHECK(title);
    // Eight zones across and six down on A3, labelled on both sides.
    CHECK(zones == 2 * 8 + 2 * 6);
    const std::string svg = ctrl3d::geom::drawingSvg(picture);
    CHECK(svg.find("width=\"420mm\"") != std::string::npos);
    CHECK(svg.find("Žltý kôň") != std::string::npos);
    const std::string dxf = ctrl3d::geom::drawingDxf(picture);
    CHECK(dxf.find("AC1009") != std::string::npos);
    CHECK(dxf.find("\\U+017D") != std::string::npos);  // Ž
    CHECK(dxf.rfind("EOF") != std::string::npos);
    const std::string pdf = ctrl3d::geom::drawingPdf({picture, picture});
    CHECK(pdf.rfind("%PDF-1.4", 0) == 0);
    CHECK(pdf.find("/Count 2") != std::string::npos);
    CHECK(pdf.find("/Zcaron") != std::string::npos);
    CHECK(pdf.find("/lcaron") != std::string::npos);
    CHECK(pdf.find("/MediaBox [0 0 1190.5512 841.8898]") != std::string::npos);
    // Greek letters (a gear table's αn, β) in the standard Symbol font, cut into runs.
    ctrl3d::geom::SheetPicture greek = picture;
    ctrl3d::geom::DrawingItem angle = greek.items.front();
    for (const auto& item : picture.items) {
        if (item.kind == ctrl3d::geom::DrawingItem::Kind::Text) {
            angle = item;
            break;
        }
    }
    angle.text = "Pressure angle αn";
    greek.items.push_back(angle);
    const std::string withGreek = ctrl3d::geom::drawingPdf({greek});
    CHECK(withGreek.find("/BaseFont /Symbol") != std::string::npos);
    CHECK(withGreek.find("(Pressure angle ) Tj /F2") != std::string::npos);
    CHECK(withGreek.find("(a) Tj /F1") != std::string::npos);
    // The cross-reference table points at each object.
    const auto table = pdf.find("xref");
    REQUIRE(table != std::string::npos);
    CHECK(pdf.find("startxref\n" + std::to_string(table)) != std::string::npos);
}

TEST_CASE("A title block follows its layout: presets after the standards, one's own fields and a logo") {
    const auto presets = titleLayoutPresets();
    REQUIRE(presets.size() == 3);
    CHECK(presets[0].name == "ISO 7200");
    CHECK(presets[0].width == Approx(180.0));
    CHECK(defaultTitleLayout(DrawingStandard::ASME).name == "ASME Y14.1");
    CHECK(defaultTitleLayout(DrawingStandard::DIN).name == "ISO 7200");
    for (const TitleLayout& layout : presets) {
        // Every box inside the block.
        for (const TitleCell& cell : layout.cells) {
            CHECK(cell.x >= 0.0);
            CHECK(cell.y >= 0.0);
            CHECK(cell.x + cell.width <= layout.width + 1e-9);
            CHECK(cell.y + cell.height <= layout.height + 1e-9);
        }
    }

    auto kernel = ctrl3d::geom::createKernel();
    ctrl3d::geom::DrawingBuilder builder(*kernel, {});
    Drawing drawing;
    Sheet& sheet = drawing.sheets.front();
    sheet.titleBlock.fields["customer"] = "ACME";
    sheet.titleBlock.fields["title"] = "Plate";
    TitleLayout own;
    own.name = "Mine";
    own.width = 120.0;
    own.height = 20.0;
    TitleCell title;
    title.x = 0.0;
    title.width = 80.0;
    title.height = 20.0;
    title.field = "title";
    title.centred = true;
    TitleCell customer;
    customer.x = 80.0;
    customer.y = 10.0;
    customer.width = 40.0;
    customer.height = 10.0;
    customer.field = "customer";
    TitleCell logo = customer;
    logo.y = 0.0;
    logo.field = "logo";
    own.cells = {title, customer, logo};
    own.logoPng = "iVBORw0KGgo=";
    own.logoRgb = "/wAA/wAA";  // two red pixels
    own.logoWidth = 2;
    own.logoHeight = 1;
    sheet.titleBlock.layout = own;
    const ctrl3d::geom::SheetPicture picture = builder.draw(drawing, 0);
    bool plate = false, acme = false, caption = false, image = false;
    for (const auto& item : picture.items) {
        plate = plate || item.text == "Plate";
        acme = acme || item.text == "ACME";
        caption = caption || item.text == "customer";  // a field of one's own is captioned by its key
        if (item.kind == ctrl3d::geom::DrawingItem::Kind::Image) {
            image = true;
            // As big as fits in the box less a mm around, in its middle.
            CHECK(item.points[1][0] - item.points[0][0] == Approx(2.0 * (item.points[1][1] - item.points[0][1])));
            CHECK(item.points[1][1] - item.points[0][1] <= 8.0 + 1e-9);
        }
    }
    CHECK(plate);
    CHECK(acme);
    CHECK(caption);
    CHECK(image);
    CHECK(ctrl3d::geom::drawingSvg(picture).find("data:image/png;base64,iVBORw0KGgo=") != std::string::npos);
    const std::string pdf = ctrl3d::geom::drawingPdf({picture});
    CHECK(pdf.find("/Subtype /Image /Width 2 /Height 1") != std::string::npos);
    CHECK(pdf.find("/XObject << /Im0") != std::string::npos);
    CHECK(pdf.find(std::string("\xFF\x00\x00\xFF\x00\x00", 6)) != std::string::npos);

    // Saved and read back, and as a template file of its own.
    Document document(DocumentType::Drawing, "T");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const TitleLayout& read = back.drawing().sheets.front().titleBlock.layout;
    CHECK(read.name == "Mine");
    REQUIRE(read.cells.size() == 3);
    CHECK(read.cells[0].centred);
    CHECK(read.cells[1].field == "customer");
    CHECK(read.logoWidth == 2);
    CHECK(read.logoRgb == own.logoRgb);
    TitleLayout templ;
    REQUIRE(ctrl3d::io::titleLayoutFromJson(ctrl3d::io::titleLayoutToJson(own), templ, error));
    CHECK(templ.cells.size() == 3);
    CHECK(templ.width == Approx(120.0));
    CHECK_FALSE(ctrl3d::io::titleLayoutFromJson("{\"name\": 1}", templ, error));
}

TEST_CASE("a projected view not yet on a sheet is seen as it will be on its parent's") {
    using namespace ctrl3d::core;
    Drawing drawing;
    DrawingView front;
    front.id = drawing.nextViewId++;
    front.source = "part.ctrl3d";
    front.orientation = *namedOrientation("front");
    drawing.sheets.front().views.push_back(front);
    DrawingView placing;
    placing.id = 0;
    placing.parent = front.id;
    placing.side = ViewSide::Below;
    // First angle: the view below its parent is the view from above.
    CHECK(orientationName(drawing.viewOrientation(placing)) == "top");
    CHECK(drawing.viewSource(placing) == "part.ctrl3d");
}

TEST_CASE("Dimension values are written the way each standard writes them") {
    Annotation width;
    width.kind = AnnotationKind::Horizontal;
    width.points = {{0.0, 0.0}, {12.5, 3.0}};
    CHECK(*measuredValue(width) == Approx(12.5));
    CHECK(dimensionText(width, DrawingStandard::ISO) == "12,5");
    CHECK(dimensionText(width, DrawingStandard::STN) == "12,5");
    CHECK(dimensionText(width, DrawingStandard::ASME) == "12.5");
    width.decimals = 2;
    CHECK(dimensionText(width, DrawingStandard::JIS) == "12.50");
    width.decimals = -1;
    width.tolerance = ToleranceKind::Symmetric;
    width.upper = 0.1;
    CHECK(dimensionText(width, DrawingStandard::DIN) == "12,5 \xC2\xB1" "0,1");
    width.tolerance = ToleranceKind::Reference;
    CHECK(dimensionText(width, DrawingStandard::ISO) == "(12,5)");
    width.tolerance = ToleranceKind::Fit;
    width.fit = "H7";
    width.text = "<> deep";
    CHECK(dimensionText(width, DrawingStandard::ISO) == "12,5 deep H7");
    CHECK(formatDeviation(0.025, DrawingStandard::ISO) == "+0,025");
    CHECK(formatDeviation(-0.1, DrawingStandard::ASME) == "-0.1");
    CHECK(formatDeviation(0.0, DrawingStandard::ASME) == "0");

    Annotation aligned = width;
    aligned.kind = AnnotationKind::Aligned;
    aligned.points = {{0.0, 0.0}, {3.0, 4.0}};
    CHECK(*measuredValue(aligned) == Approx(5.0));
    Annotation same = aligned;
    same.points = {{1.0, 1.0}, {1.0, 1.0}};
    CHECK_FALSE(measuredValue(same));

    Annotation hole;
    hole.kind = AnnotationKind::Diameter;
    hole.radius = 5.0;
    hole.prefix = "4\xC3\x97 ";
    CHECK(dimensionText(hole, DrawingStandard::ISO) == "4\xC3\x97 \xE2\x8C\x80" "10");
    hole.kind = AnnotationKind::Radius;
    hole.prefix.clear();
    CHECK(dimensionText(hole, DrawingStandard::ISO) == "R5");
}

TEST_CASE("An angle is measured in the sector its place lies in") {
    Annotation angle;
    angle.kind = AnnotationKind::Angle;
    // Along x, and 60 degrees up from it, both through the origin.
    angle.points = {{0.0, 0.0}, {10.0, 0.0}, {0.0, 0.0}, {5.0, 5.0 * std::sqrt(3.0)}};
    angle.place = {5.0, 1.0};
    CHECK(*measuredValue(angle) == Approx(60.0));
    angle.place = {-5.0, 1.0};
    CHECK(*measuredValue(angle) == Approx(120.0));
    CHECK(dimensionText(angle, DrawingStandard::ISO) == "120\xC2\xB0");
    angle.points[3] = {20.0, 0.0};
    CHECK_FALSE(measuredValue(angle));
}

TEST_CASE("Dimensions are saved with the drawing and go with their view") {
    Drawing drawing;
    DrawingView front;
    front.id = drawing.nextViewId++;
    front.source = "part.ctrl3d";
    drawing.sheets.front().views.push_back(front);
    DrawingView top;
    top.id = drawing.nextViewId++;
    top.parent = front.id;
    top.side = ViewSide::Below;
    drawing.sheets.front().views.push_back(top);
    Annotation size;
    size.id = drawing.nextAnnotationId++;
    size.view = top.id;
    size.kind = AnnotationKind::Diameter;
    size.centre = {1.0, 2.0};
    size.radius = 4.0;
    size.place = {10.0, 12.0};
    size.prefix = "2\xC3\x97 ";
    size.tolerance = ToleranceKind::Deviation;
    size.upper = 0.02;
    size.lower = -0.01;
    size.decimals = 1;
    drawing.sheets.front().annotations.push_back(size);
    Annotation note;
    note.id = drawing.nextAnnotationId++;
    note.view = front.id;
    note.kind = AnnotationKind::Note;
    note.text = "Edges broken\n0,5 mm";
    note.points = {{3.0, 4.0}};
    note.place = {20.0, 30.0};
    drawing.sheets.front().annotations.push_back(note);

    Document document(DocumentType::Drawing, "Notes");
    document.setDrawing(drawing);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_annotations.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    std::filesystem::remove(path);
    const Drawing& back = loaded.drawing();
    REQUIRE(back.sheets.front().annotations.size() == 2);
    const Annotation* hole = back.findAnnotation(size.id);
    REQUIRE(hole != nullptr);
    CHECK(hole->kind == AnnotationKind::Diameter);
    CHECK(hole->view == top.id);
    CHECK(hole->radius == Approx(4.0));
    CHECK(hole->centre.y == Approx(2.0));
    CHECK(hole->prefix == size.prefix);
    CHECK(hole->tolerance == ToleranceKind::Deviation);
    CHECK(hole->lower == Approx(-0.01));
    CHECK(hole->decimals == 1);
    CHECK(back.findAnnotation(note.id)->text == note.text);
    CHECK(back.findAnnotation(note.id)->points.size() == 1);
    CHECK(back.nextAnnotationId == drawing.nextAnnotationId);

    // Taking the front view away takes the view projected from it and both annotations.
    Drawing less = back;
    CHECK(less.removeView(front.id).size() == 2);
    CHECK(less.sheets.front().views.empty());
    CHECK(less.sheets.front().annotations.empty());
}

TEST_CASE("Hatch patterns by material, a view's own hatching saved and read back") {
    CHECK(hatchPatternOf("steel") == "steel");
    CHECK(hatchPatternOf("bronze") == "non-ferrous");
    CHECK(hatchPatternOf("aluminium") == "light-metal");
    CHECK(hatchPatternOf("pom") == "plastic");
    CHECK(hatchPatternOf("rubber") == "rubber");
    CHECK(hatchPatternOf("wood") == "wood");
    CHECK(hatchPatternOf("cast-iron") == "general");
    CHECK(hatchPatternOf("") == "general");
    Drawing drawing;
    drawing.sheets.front().hatchByMaterial = true;
    DrawingView view;
    view.id = 1;
    view.source = "x.ctrl3d";
    HatchStyle own;
    own.solid = 2;
    own.angle = 30.0;
    own.spacing = 1.5;
    own.pattern = "rubber";
    view.hatches = {own, HatchStyle{}};
    drawing.sheets.front().views.push_back(view);
    Document document(DocumentType::Drawing, "H");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    CHECK(back.drawing().sheets.front().hatchByMaterial);
    const auto& read = back.drawing().sheets.front().views.front().hatches;
    REQUIRE(read.size() == 2);
    CHECK(read[0].solid == 2);
    CHECK(read[0].angle == Approx(30.0));
    CHECK(read[0].spacing == Approx(1.5));
    CHECK(read[0].pattern == "rubber");
    CHECK(read[1].solid == -1);
    CHECK(std::isnan(read[1].angle));
    CHECK(read[1].pattern.empty());
}

TEST_CASE("Broken-out sections of a view are saved and read back") {
    Drawing drawing;
    DrawingView view;
    view.id = 1;
    view.source = "x.ctrl3d";
    view.brokenOuts.push_back({{{0.0, 0.0}, {10.0, 0.0}, {10.0, 5.0}}, 12.5});
    view.centreOvershoot = 4.0;
    view.hiddenCentres = {{3.0, 4.0}};
    view.crop = {{0.0, 0.0}, {20.0, 0.0}, {20.0, 20.0}, {0.0, 20.0}};
    drawing.sheets.front().views.push_back(view);
    Document document(DocumentType::Drawing, "B");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const auto& read = back.drawing().sheets.front().views.front().brokenOuts;
    REQUIRE(read.size() == 1);
    CHECK(read[0].depth == Approx(12.5));
    REQUIRE(read[0].outline.size() == 3);
    CHECK(read[0].outline[2].y == Approx(5.0));
    CHECK(back.drawing().sheets.front().views.front().centreOvershoot == Approx(4.0));
    REQUIRE(back.drawing().sheets.front().views.front().hiddenCentres.size() == 1);
    CHECK(back.drawing().sheets.front().views.front().hiddenCentres[0].y == Approx(4.0));
    REQUIRE(back.drawing().sheets.front().views.front().crop.size() == 4);
    CHECK(back.drawing().sheets.front().views.front().crop[2].x == Approx(20.0));
}

TEST_CASE("A template keeps a drawing's sheets and settings, without its views and what is on them") {
    Drawing drawing;
    Sheet& sheet = drawing.sheets.front();
    sheet.format = SheetFormat::A2;
    sheet.fitTable = true;
    sheet.titleBlock.fields = {{"company", "inovaea"}, {"drawnBy", "P. K."}, {"title", "Plate"}, {"number", "D-1"}, {"date", "2026-12-13"}};
    DrawingView view;
    view.id = 4;
    view.source = "plate.ctrl3d";
    sheet.views.push_back(view);
    Annotation onView;
    onView.id = 1;
    onView.view = 4;
    onView.kind = AnnotationKind::Note;
    sheet.annotations.push_back(onView);
    Annotation onSheet = onView;
    onSheet.id = 2;
    onSheet.view = 0;
    onSheet.kind = AnnotationKind::Sketch;
    sheet.annotations.push_back(onSheet);
    sheet.revisions.push_back({"A", "first", "2026-12-01", "PK"});
    drawing.nextViewId = 5;
    drawing.nextAnnotationId = 3;
    const Drawing made = fromTemplate(templateOf(drawing));
    REQUIRE(made.sheets.size() == 1);
    const Sheet& kept = made.sheets.front();
    CHECK(kept.format == SheetFormat::A2);
    CHECK(kept.fitTable);
    CHECK(kept.views.empty());
    REQUIRE(kept.annotations.size() == 1);
    CHECK(kept.annotations.front().view == 0);
    CHECK(kept.revisions.empty());
    CHECK(kept.titleBlock.fields.at("company") == "inovaea");
    CHECK(kept.titleBlock.fields.at("drawnBy") == "P. K.");
    CHECK(kept.titleBlock.fields.count("title") == 0);
    CHECK(kept.titleBlock.fields.count("number") == 0);
    CHECK(made.nextAnnotationId == 3);  // new ones do not take a kept one's id
}

TEST_CASE("A DWG goes through a converter, and without one the export says what is missing") {
    ctrl3d::geom::SheetPicture picture;
    picture.width = 420.0;
    picture.height = 297.0;
    ctrl3d::geom::DrawingItem line;
    line.points = {{10.0, 10.0}, {100.0, 50.0}};
    picture.items.push_back(line);
    // A folder of its own: two builds may run their tests at once.
    const auto folder = std::filesystem::temp_directory_path() / ("ctrl3d dwg test " + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(folder);
    const std::string out = (folder / "sheet out.dwg").string();
    std::string error;
    // A converter that is not there makes nothing.
    CHECK_FALSE(ctrl3d::geom::writeDwg(picture, out, error, (folder / "no-such-converter").string()));
    CHECK(error.find("made no DWG") != std::string::npos);
#ifndef _WIN32
    // One of one's own (input, output) that copies the DXF: it is called with the paths quoted.
    const auto script = folder / "fake converter";
    {
        std::ofstream file(script);
        file << "#!/bin/sh\ncp \"$1\" \"$2\"\n";
    }
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    error.clear();
    REQUIRE(ctrl3d::geom::writeDwg(picture, out, error, script.string()));
    std::ifstream written(out);
    const std::string text((std::istreambuf_iterator<char>(written)), std::istreambuf_iterator<char>());
    CHECK(text.find("SECTION") != std::string::npos);  // what was converted is the sheet's DXF
    // LibreDWG's way: dxf2dwg -y -o out in.
    const auto libre = folder / "dxf2dwg";
    {
        std::ofstream file(libre);
        file << "#!/bin/sh\n[ \"$1\" = -y ] && [ \"$2\" = -o ] && cp \"$4\" \"$3\"\n";
    }
    std::filesystem::permissions(libre, std::filesystem::perms::owner_all);
    std::filesystem::remove(out);
    REQUIRE(ctrl3d::geom::writeDwg(picture, out, error, libre.string()));
    CHECK(std::filesystem::file_size(out) > 0);
    // The ODA File Converter's: input folder, output folder, version, type, recurse, audit, filter.
    const auto oda = folder / "ODAFileConverter";
    {
        std::ofstream file(oda);
        file << "#!/bin/sh\n[ \"$3\" = ACAD2018 ] && [ \"$4\" = DWG ] && for f in \"$1\"/*.dxf; do b=$(basename \"$f\" .dxf); "
                "cp \"$f\" \"$2/$b.dwg\"; done\n";
    }
    std::filesystem::permissions(oda, std::filesystem::perms::owner_all);
    std::filesystem::remove(out);
    REQUIRE(ctrl3d::geom::writeDwg(picture, out, error, oda.string()));
    CHECK(std::filesystem::file_size(out) > 0);
#endif
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("A weld bead keeps its width, side and whether it is seen cut") {
    CHECK(toString(AnnotationKind::WeldBead) == std::string("weld_bead"));
    CHECK(annotationKindFrom("weld_bead") == AnnotationKind::WeldBead);
    Drawing drawing;
    DrawingView view;
    view.id = 1;
    view.source = "x.ctrl3d";
    drawing.sheets.front().views.push_back(view);
    Annotation bead;
    bead.id = 1;
    bead.view = 1;
    bead.kind = AnnotationKind::WeldBead;
    bead.points = {{0.0, 0.0}, {10.0, 0.0}};
    bead.upper = 6.0;
    bead.flip = true;
    drawing.sheets.front().annotations.push_back(bead);
    bead.id = 2;
    bead.weldSection = true;
    bead.flip = false;
    bead.points.push_back({0.0, 5.0});
    drawing.sheets.front().annotations.push_back(bead);
    Document document(DocumentType::Drawing, "W");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const auto& read = back.drawing().sheets.front().annotations;
    REQUIRE(read.size() == 2);
    CHECK(read[0].upper == Approx(6.0));
    CHECK(read[0].flip);
    CHECK_FALSE(read[0].weldSection);
    CHECK(read[1].weldSection);
    CHECK(read[1].points.size() == 3);
}

TEST_CASE("A parts list's own columns, edits and lines and tables of one's own are saved and read back") {
    Drawing drawing;
    DrawingView view;
    view.id = 1;
    view.source = "a.ctrl3dasm";
    Sheet& sheet = drawing.sheets.front();
    sheet.views.push_back(view);
    sheet.partsList = true;
    sheet.partsColumns = {{"item", "", 0.0}, {"prop:Part number", "Part No.", 30.0}, {"note", "Note", 0.0}};
    sheet.partsSort = "name";
    sheet.partsDescending = true;
    sheet.partsRenumber = true;
    sheet.partsEdits.push_back({"bolt.ctrl3d", {{"note", "DIN 933"}}, true});
    sheet.partsExtra.push_back({{"name", "Glue"}, {"quantity", "1"}});
    DrawingTable table;
    table.id = 3;
    table.at = {30.0, 40.0};
    table.widths = {15.0, 40.0};
    table.cells = {{"A", "B"}, {"1", "$PRP:\"Name\""}};
    table.header = false;
    sheet.tables.push_back(table);
    Document document(DocumentType::Drawing, "T");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    INFO(error);
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const Sheet& read = back.drawing().sheets.front();
    REQUIRE(read.partsColumns.size() == 3);
    CHECK(read.partsColumns[1].key == "prop:Part number");
    CHECK(read.partsColumns[1].caption == "Part No.");
    CHECK(read.partsColumns[1].width == Approx(30.0));
    CHECK(read.partsSort == "name");
    CHECK(read.partsDescending);
    CHECK(read.partsRenumber);
    REQUIRE(read.partsEdits.size() == 1);
    CHECK(read.partsEdits[0].hidden);
    CHECK(read.partsEdits[0].cells.at("note") == "DIN 933");
    REQUIRE(read.partsExtra.size() == 1);
    CHECK(read.partsExtra[0].at("name") == "Glue");
    REQUIRE(read.tables.size() == 1);
    CHECK(read.tables[0].id == 3);
    CHECK(read.tables[0].at.y == Approx(40.0));
    CHECK(read.tables[0].cells[1][1] == "$PRP:\"Name\"");
    CHECK_FALSE(read.tables[0].header);
    CHECK(defaultPartsColumns().size() == 5);
}

TEST_CASE("Properties are linked into text by $PRP and kept with the part") {
    const std::map<std::string, std::string> properties{{"Part number", "INO-7"}, {"Finish", "Zinc"}};
    CHECK(expandProperties("No. $PRP:\"part number\", $PRP:\"Finish\"", properties) == "No. INO-7, Zinc");
    CHECK(expandProperties("$PRP:\"Missing\"!", properties) == "!");
    CHECK(expandProperties("plain $PRP:\"open", properties) == "plain $PRP:\"open");
    CHECK(linksProperties("a $PRP:\"x\""));
    CHECK_FALSE(linksProperties("a PRP x"));

    Document part(DocumentType::Part, "P");
    History history;
    REQUIRE(history.execute(part, std::make_unique<SetPropertiesCommand>(std::map<std::string, std::string>{{"Description", "Plate"}, {"Empty", ""}})));
    CHECK(part.properties().size() == 1);  // an empty value is none
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(part), back, error));
    CHECK(back.properties().at("Description") == "Plate");
    history.undo(part);
    CHECK(part.properties().empty());
}

TEST_CASE("Fit tolerances take their limit deviations from ISO 286") {
    struct Known {
        double size;
        const char* name;
        double upper, lower;  // µm
    };
    // Values from the ISO 286-2 tables: holes and shafts, both sides of the Δ rule, the smallest
    // and the larger sizes, js and J.
    const Known known[] = {
        {20, "H7", 21, 0},     {20, "g6", -7, -20},   {20, "h6", 0, -13},   {20, "k6", 15, 2},      {20, "n6", 28, 15},
        {20, "p6", 35, 22},    {20, "s6", 48, 35},    {20, "K7", 6, -15},   {20, "M7", 0, -21},     {20, "N7", -7, -28},
        {20, "P7", -14, -35},  {20, "F8", 53, 20},    {20, "G7", 28, 7},    {50, "f7", -25, -50},   {50, "js6", 8, -8},
        {50, "H11", 160, 0},   {50, "c11", -130, -290}, {50, "d9", -80, -142}, {100, "r6", 73, 51}, {100, "u6", 146, 124},
        {10, "js7", 7, -7},    {25, "JS7", 10, -10},  {80, "S7", -48, -78}, {80, "R7", -32, -62},   {2, "N7", -4, -14},
        {2, "K7", 0, -10},     {30, "e8", -40, -73},  {40, "t6", 64, 48},   {18, "j6", 8, -3},      {18, "J7", 10, -8},
        {120, "N9", 0, -87},   {6, "M6", -1, -9},     {10, "m6", 15, 6},    {250, "g6", -15, -44},
    };
    for (const Known& each : known) {
        INFO(each.size << " " << each.name);
        const auto found = isoDeviations(each.size, each.name);
        REQUIRE(found.has_value());
        CHECK((*found)[0] * 1000.0 == Approx(each.upper).margin(1e-6));
        CHECK((*found)[1] * 1000.0 == Approx(each.lower).margin(1e-6));
    }
    CHECK(standardTolerance(20.0, 7) == Approx(0.021));
    CHECK_FALSE(isoDeviations(20.0, "Q7"));
    CHECK_FALSE(isoDeviations(20.0, "H"));
    CHECK_FALSE(isoDeviations(600.0, "H7"));
    CHECK_FALSE(isoDeviations(10.0, "t6"));  // no t under 24 mm
    CHECK_FALSE(isoDeviations(20.0, "Js7"));

    Annotation width;
    width.kind = AnnotationKind::Horizontal;
    width.points = {{0.0, 0.0}, {20.0, 0.0}};
    width.tolerance = ToleranceKind::Fit;
    width.fit = "H7";
    CHECK(dimensionText(width, DrawingStandard::ISO) == "20 H7");
    CHECK_FALSE(dimensionStack(width, DrawingStandard::ISO));
    width.fitDisplay = FitDisplay::CodeAndDeviations;
    CHECK(dimensionText(width, DrawingStandard::ISO) == "20 H7");
    auto stack = dimensionStack(width, DrawingStandard::ISO);
    REQUIRE(stack);
    CHECK((*stack)[0] == "+0,021");
    CHECK((*stack)[1] == "0");
    width.fitDisplay = FitDisplay::Deviations;
    CHECK(dimensionText(width, DrawingStandard::ISO) == "20");
    width.fitDisplay = FitDisplay::Limits;
    width.fit = "g6";
    CHECK(dimensionText(width, DrawingStandard::ASME).empty());
    stack = dimensionStack(width, DrawingStandard::ASME);
    REQUIRE(stack);
    CHECK((*stack)[0] == "19.993");
    CHECK((*stack)[1] == "19.980");
    // A fit of two classes is written by its code alone.
    width.fit = "H7/g6";
    CHECK(dimensionText(width, DrawingStandard::ISO) == "20 H7/g6");
    CHECK_FALSE(dimensionStack(width, DrawingStandard::ISO));

    Drawing drawing;
    drawing.sheets.front().fitTable = true;
    DrawingView view;
    view.id = 1;
    view.source = "x.ctrl3d";
    drawing.sheets.front().views.push_back(view);
    Annotation saved = width;
    saved.id = 1;
    saved.view = 1;
    saved.fit = "H7";
    saved.fitDisplay = FitDisplay::CodeAndDeviations;
    drawing.sheets.front().annotations.push_back(saved);
    Document document(DocumentType::Drawing, "F");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    INFO(error);
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    CHECK(back.drawing().sheets.front().fitTable);
    CHECK(back.drawing().sheets.front().annotations.front().fitDisplay == FitDisplay::CodeAndDeviations);
}

TEST_CASE("An exploded view keeps its moves, saved and read back, and draws from another model key") {
    Drawing drawing;
    DrawingView view;
    view.id = 1;
    view.source = "a.ctrl3dasm";
    const std::string plain = drawing.modelKey(view);
    view.explode.push_back({7, {0.0, 0.0, 40.0}});
    view.explodeLines = false;
    CHECK(plain == drawing.viewSource(view));
    CHECK(drawing.modelKey(view) != plain);
    CHECK(drawing.modelKey(view).starts_with(plain + "#explode:"));
    drawing.sheets.front().views.push_back(view);
    Document document(DocumentType::Drawing, "E");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const auto& read = back.drawing().sheets.front().views.front();
    REQUIRE(read.explode.size() == 1);
    CHECK(read.explode[0].component == 7);
    CHECK(read.explode[0].offset[2] == Approx(40.0));
    CHECK_FALSE(read.explodeLines);
}

TEST_CASE("A chamfer dimension writes its length along the edge it cuts and its angle to it") {
    Annotation chamfer;
    chamfer.kind = AnnotationKind::Chamfer;
    chamfer.points = {{20.0, 58.0}, {18.0, 60.0}, {20.0, 2.0}, {20.0, 58.0}};
    auto size = chamferSize(chamfer);
    REQUIRE(size.has_value());
    CHECK((*size)[0] == Approx(2.0));
    CHECK((*size)[1] == Approx(45.0));
    CHECK(dimensionText(chamfer, DrawingStandard::ISO) == "2 \xC3\x97 45\xC2\xB0");
    CHECK(dimensionText(chamfer, DrawingStandard::ASME) == "2 X 45\xC2\xB0");
    // 30° to the axis, 2 along it; the reference picked either way round.
    chamfer.points = {{18.8452994616, 0.0}, {20.0, 2.0}, {20.0, 58.0}, {20.0, 2.0}};
    size = chamferSize(chamfer);
    REQUIRE(size.has_value());
    CHECK((*size)[0] == Approx(2.0));
    CHECK((*size)[1] == Approx(30.0));
    chamfer.decimals = 1;
    CHECK(dimensionText(chamfer, DrawingStandard::ISO) == "2,0 \xC3\x97 30\xC2\xB0");
    // Along or square to the reference: none.
    chamfer.points = {{20.0, 0.0}, {20.0, 5.0}, {20.0, 10.0}, {20.0, 20.0}};
    CHECK_FALSE(chamferSize(chamfer).has_value());
    chamfer.points = {{0.0, 0.0}, {5.0, 0.0}, {20.0, 10.0}, {20.0, 20.0}};
    CHECK_FALSE(chamferSize(chamfer).has_value());
}

TEST_CASE("Hole callouts are read from a hole's round faces and written by the standard") {
    using ctrl3d::geom::Kernel;
    // A counterbored through hole, its counterbore at the far end of the probe: entered from there.
    Kernel::HoleProbe probe;
    probe.steps = {{0.0, 21.0, 4.5, 4.5, false}, {21.0, 30.0, 7.5, 7.5, false}};
    probe.openStart = probe.openEnd = true;
    auto hole = ctrl3d::geom::holeCalloutOf(probe);
    REQUIRE(hole.has_value());
    CHECK(hole->diameter == Approx(9.0));
    CHECK(hole->depth == 0.0);
    CHECK(hole->counterbore == Approx(15.0));
    CHECK(hole->counterboreDepth == Approx(9.0));
    hole->count = 2;
    CHECK(ctrl3d::geom::holeCalloutText(*hole, DrawingStandard::ISO) == "2\xC3\x97 \xE2\x8C\x80" "9\n\xE2\x8C\xB4\xE2\x8C\x80" "15 \xE2\x86\xA7" "9");
    CHECK(ctrl3d::geom::holeCalloutText(*hole, DrawingStandard::ASME) == "2X \xE2\x8C\x80" "9 THRU\n\xE2\x8C\xB4\xE2\x8C\x80" "15 \xE2\x86\xA7" "9");
    // A blind drilled hole with its point: the bore's depth, not the point's.
    probe.steps = {{0.0, 12.0, 4.0, 4.0, false}, {12.0, 14.4, 4.0, 0.0, true}};
    probe.openStart = true;
    probe.openEnd = false;
    hole = ctrl3d::geom::holeCalloutOf(probe);
    REQUIRE(hole.has_value());
    CHECK(hole->depth == Approx(12.0));
    CHECK(ctrl3d::geom::holeCalloutText(*hole, DrawingStandard::ISO) == "\xE2\x8C\x80" "8 \xE2\x86\xA7" "12");
    // A countersink of 90°.
    probe.steps = {{0.0, 3.2, 6.5, 3.3, true}, {3.2, 20.0, 3.3, 3.3, false}};
    probe.openStart = probe.openEnd = true;
    hole = ctrl3d::geom::holeCalloutOf(probe);
    REQUIRE(hole.has_value());
    CHECK(hole->countersink == Approx(13.0));
    CHECK(hole->countersinkAngle == Approx(90.0));
    CHECK(ctrl3d::geom::holeCalloutText(*hole, DrawingStandard::ISO) == "\xE2\x8C\x80" "6,6\n\xE2\x8C\xB5\xE2\x8C\x80" "13 \xC3\x97 90\xC2\xB0");
    // A threaded hole.
    ctrl3d::geom::HoleCallout tapped;
    tapped.thread = 10.0;
    tapped.threadDepth = 15.0;
    tapped.diameter = 8.5;
    tapped.depth = 18.0;
    tapped.count = 4;
    CHECK(ctrl3d::geom::holeCalloutText(tapped, DrawingStandard::ISO) == "4\xC3\x97 M10 \xE2\x86\xA7" "15\n\xE2\x8C\x80" "8,5 \xE2\x86\xA7" "18");
    // No wall, or closed at both ends: no hole.
    probe.openStart = probe.openEnd = false;
    CHECK_FALSE(ctrl3d::geom::holeCalloutOf(probe).has_value());
    CHECK_FALSE(ctrl3d::geom::holeCalloutOf(Kernel::HoleProbe{}).has_value());
}

TEST_CASE("The revision table lists a sheet's revisions in the upper right corner and the title block shows the last") {
    Sheet letters;
    CHECK(nextRevisionLetter(letters) == "A");
    for (const char* last : {"A", "H", "N", "R", "Y", "AY"}) {
        letters.revisions = {{last, "", "", ""}};
        const std::string next = nextRevisionLetter(letters);
        CHECK(next != last);
        CHECK(next.find_first_of("IOQSXZ") == std::string::npos);
    }
    letters.revisions = {{"H", "", "", ""}};
    CHECK(nextRevisionLetter(letters) == "J");
    letters.revisions = {{"Y", "", "", ""}};
    CHECK(nextRevisionLetter(letters) == "AA");

    auto kernel = ctrl3d::geom::createKernel();
    ctrl3d::geom::DrawingBuilder builder(*kernel, {});
    Drawing drawing;
    Sheet& sheet = drawing.sheets.front();
    sheet.revisions = {{"A", "Released", "2026-11-02", "PK"}, {"B", "Hole moved", "2026-12-01", "PK"}};
    const ctrl3d::geom::SheetPicture picture = builder.draw(drawing, 0);
    REQUIRE(picture.revisionTable.has_value());
    const auto& table = *picture.revisionTable;
    const auto paper = sheet.size();
    const DrawingStyle style = styleOf(sheet.standard);
    CHECK(table[3] == Approx(paper[1] - style.margin));  // under the frame's top edge
    CHECK(table[2] == Approx(paper[0] - style.margin));  // at its right edge
    CHECK(table[3] - table[1] == Approx(3 * 7.0));     // captions and two rows
    bool released = false, lastInBlock = false;
    for (const auto& item : picture.items) {
        released = released || (item.layer == "REVISIONS" && item.text == "Released");
        // The title block's revision: the last letter, low in the sheet.
        lastInBlock = lastInBlock || (item.layer == "TITLE" && item.text == "B");
    }
    CHECK(released);
    CHECK(lastInBlock);

    Document document(DocumentType::Drawing, "R");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    REQUIRE(back.drawing().sheets.front().revisions.size() == 2);
    CHECK(back.drawing().sheets.front().revisions[1].description == "Hole moved");
    CHECK(back.drawing().sheets.front().revisions[1].by == "PK");
}

TEST_CASE("Welding symbols: the sides on and under the reference line, ISO with its dashed line, ASME without") {
    using ctrl3d::geom::DrawingItem;
    const auto draw = [](DrawingStandard standard, const Annotation& weld) {
        ctrl3d::geom::SheetPicture picture;
        picture.width = 420.0;
        picture.height = 297.0;
        picture.style = styleOf(standard);
        picture.frames[1] = ctrl3d::geom::ViewFrame{0.0, 0.0, 1.0, {200.0, 150.0}};
        Sheet sheet;
        sheet.standard = standard;
        sheet.annotations.push_back(weld);
        ctrl3d::geom::drawAnnotations(picture, sheet, {});
        return picture;
    };
    Annotation weld;
    weld.id = 3;
    weld.view = 1;
    weld.kind = AnnotationKind::Weld;
    weld.points = {{0.0, 0.0}};
    weld.place = {20.0, 20.0};
    weld.weldArrow.kind = WeldKind::Fillet;
    weld.weldArrow.size = "a5";
    weld.weldArrow.length = "100";
    weld.text = "135";
    CHECK(dimensionText(weld, DrawingStandard::ISO) == "a5 fillet 100 | 135");
    const auto look = [](const ctrl3d::geom::SheetPicture& picture, double& sizeY, bool& dashed, bool& tail) {
        for (const DrawingItem& item : picture.items) {
            dashed = dashed || item.pen == DrawingItem::Pen::Hidden;
            if (item.kind == DrawingItem::Kind::Text && item.text == "a5") sizeY = item.points[0][1];
            tail = tail || (item.kind == DrawingItem::Kind::Text && item.text == "135");
        }
    };
    double isoY = 0.0, asmeY = 0.0;
    bool isoDashed = false, asmeDashed = false, isoTail = false, asmeTail = false;
    look(draw(DrawingStandard::ISO, weld), isoY, isoDashed, isoTail);
    look(draw(DrawingStandard::ASME, weld), asmeY, asmeDashed, asmeTail);
    // The reference line lies at 150 + 20 on the paper: ISO writes the arrow side over it, ASME under it.
    CHECK(isoY > 170.0);
    CHECK(asmeY < 170.0);
    CHECK(isoDashed);
    CHECK_FALSE(asmeDashed);
    CHECK(isoTail);
    CHECK(asmeTail);
    // Both sides welded: no dashed line in ISO either.
    weld.weldOther.kind = WeldKind::Fillet;
    bool bothDashed = false, tail = false;
    double y = 0.0;
    look(draw(DrawingStandard::ISO, weld), y, bothDashed, tail);
    CHECK_FALSE(bothDashed);
    // Saved and read back.
    weld.weldOther.contour = WeldContour::Convex;
    weld.allAround = true;
    Drawing drawing;
    DrawingView view;
    view.id = 1;
    view.source = "x.ctrl3d";
    drawing.sheets.front().views.push_back(view);
    drawing.sheets.front().annotations.push_back(weld);
    Document document(DocumentType::Drawing, "W");
    document.setDrawing(drawing);
    Document back;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(document), back, error));
    const Annotation& read = back.drawing().sheets.front().annotations.front();
    CHECK(read.kind == AnnotationKind::Weld);
    CHECK(read.weldArrow.kind == WeldKind::Fillet);
    CHECK(read.weldArrow.size == "a5");
    CHECK(read.weldOther.contour == WeldContour::Convex);
    CHECK(read.allAround);
    CHECK_FALSE(read.fieldWeld);
    CHECK(read.text == "135");
    CHECK(weldKindFrom("bevel_y") == WeldKind::BevelY);
}

TEST_CASE("Dimensions are drawn with filled arrowheads and found by their box") {
    using ctrl3d::geom::DrawingItem;
    ctrl3d::geom::SheetPicture picture;
    picture.width = 420.0;
    picture.height = 297.0;
    picture.style = styleOf(DrawingStandard::ISO);
    picture.frames[1] = ctrl3d::geom::ViewFrame{0.0, 0.0, 2.0, {200.0, 150.0}};
    Sheet sheet;
    Annotation width;
    width.id = 7;
    width.view = 1;
    width.kind = AnnotationKind::Horizontal;
    width.points = {{-20.0, -10.0}, {20.0, -10.0}};
    width.place = {0.0, -20.0};
    sheet.annotations.push_back(width);
    ctrl3d::geom::drawAnnotations(picture, sheet, {});
    int arrows = 0, texts = 0;
    for (const DrawingItem& item : picture.items) {
        CHECK(item.annotation == 7);
        arrows += item.filled ? 1 : 0;
        if (item.kind == DrawingItem::Kind::Text) {
            ++texts;
            CHECK(item.text == "40");
            // Over the dimension line, which lies 20 mm under the points on the paper (10 in the view, at 2:1).
            CHECK(item.points[0][1] > 150.0 - 40.0);
        }
    }
    CHECK(arrows == 2);
    CHECK(texts == 1);
    REQUIRE(picture.annotations.count(7) == 1);
    const auto box = picture.annotations.at(7);
    CHECK(box[0] < 160.0);
    CHECK(box[2] > 240.0);
    // Written out, the arrowheads are filled.
    const std::string svg = ctrl3d::geom::drawingSvg(picture);
    CHECK(svg.find("fill=\"black\"") != std::string::npos);
    const std::string dxf = ctrl3d::geom::drawingDxf(picture);
    CHECK(dxf.find("SOLID") != std::string::npos);
    CHECK(dxf.find("DIMENSIONS") != std::string::npos);
}

TEST_CASE("Surface symbols, balloons and the parts list are kept and drawn") {
    using ctrl3d::geom::DrawingItem;
    Drawing drawing;
    DrawingView front;
    front.id = drawing.nextViewId++;
    front.source = "part.ctrl3d";
    drawing.sheets.front().views.push_back(front);
    drawing.sheets.front().partsList = true;
    drawing.sheets.front().listView = front.id;
    Annotation surface;
    surface.id = drawing.nextAnnotationId++;
    surface.view = front.id;
    surface.kind = AnnotationKind::Surface;
    surface.text = "Ra 1,6";
    surface.process = SurfaceProcess::KeepMaterial;
    surface.place = {5.0, 5.0};
    drawing.sheets.front().annotations.push_back(surface);
    Annotation balloon;
    balloon.id = drawing.nextAnnotationId++;
    balloon.view = front.id;
    balloon.kind = AnnotationKind::Balloon;
    balloon.text = "4";
    balloon.points = {{0.0, 0.0}};
    balloon.place = {30.0, 30.0};
    drawing.sheets.front().annotations.push_back(balloon);
    CHECK(nextBalloonNumber(drawing.sheets.front()) == 5);
    CHECK(dimensionText(surface, DrawingStandard::ISO) == "Ra 1,6");

    Document document(DocumentType::Drawing, "Symbols");
    document.setDrawing(drawing);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_symbols.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    std::filesystem::remove(path);
    const Drawing& back = loaded.drawing();
    CHECK(back.sheets.front().partsList);
    CHECK(back.sheets.front().listView == front.id);
    CHECK(back.findAnnotation(surface.id)->process == SurfaceProcess::KeepMaterial);
    CHECK(back.findAnnotation(balloon.id)->kind == AnnotationKind::Balloon);

    ctrl3d::geom::SheetPicture picture;
    picture.width = 420.0;
    picture.height = 297.0;
    picture.style = styleOf(DrawingStandard::ISO);
    picture.frames[front.id] = ctrl3d::geom::ViewFrame{0.0, 0.0, 1.0, {200.0, 150.0}};
    ctrl3d::geom::drawAnnotations(picture, drawing.sheets.front(), {});
    int circles = 0, dots = 0;
    bool requirement = false, number = false;
    for (const DrawingItem& item : picture.items) {
        circles += item.kind == DrawingItem::Kind::Circle ? 1 : 0;
        dots += item.filled ? 1 : 0;
        requirement = requirement || (item.kind == DrawingItem::Kind::Text && item.text == "Ra 1,6");
        number = number || (item.kind == DrawingItem::Kind::Text && item.text == "4");
    }
    CHECK(circles == 2);  // the circle of "material not removed" and the balloon
    CHECK(dots == 1);
    CHECK(requirement);
    CHECK(number);
    CHECK(picture.annotations.count(surface.id) == 1);
    CHECK(picture.annotations.count(balloon.id) == 1);
}

TEST_CASE("Geometric tolerances and datums are written and named") {
    Annotation position;
    position.kind = AnnotationKind::Geometric;
    position.characteristic = GeometricCharacteristic::Position;
    position.upper = 0.1;
    position.zoneDiameter = true;
    position.modifier = "M";
    position.datums = {"A", "B"};
    CHECK(dimensionText(position, DrawingStandard::ISO) == "\u2316 | \u23000,1 \u24C2 | A | B");
    CHECK(dimensionText(position, DrawingStandard::ASME) == "\u2316 | \u23000.1 \u24C2 | A | B");
    CHECK_FALSE(measuredValue(position));
    CHECK_FALSE(takesDatums(GeometricCharacteristic::Flatness));
    CHECK(takesDatums(GeometricCharacteristic::TotalRunout));
    for (const char* name : {"straightness", "flatness", "circularity", "cylindricity", "line_profile", "surface_profile",
                             "parallelism", "perpendicularity", "angularity", "position", "concentricity", "symmetry",
                             "circular_runout", "total_runout"}) {
        const auto characteristic = geometricCharacteristicFrom(name);
        REQUIRE(characteristic);
        CHECK(std::string(toString(*characteristic)) == name);
    }
    // Datum letters: the first free one, past I, O and Q.
    Sheet sheet;
    CHECK(nextDatumLetter(sheet) == "A");
    for (const char* letter : {"A", "B", "C", "D", "E", "F", "G", "H"}) {
        Annotation datum;
        datum.kind = AnnotationKind::Datum;
        datum.text = letter;
        sheet.annotations.push_back(datum);
    }
    CHECK(nextDatumLetter(sheet) == "J");
}

TEST_CASE("Baseline, chain and ordinate dimensions measure from where they should") {
    const std::vector<Point2> points{{0.0, 0.0}, {30.0, 5.0}, {10.0, 2.0}, {50.0, 0.0}};
    // Baseline: from the first point, the nearest first, each line further out.
    const auto baseline = dimensionSet(false, false, points, {20.0, -10.0}, 7.0);
    REQUIRE(baseline.size() == 3);
    CHECK(*measuredValue(baseline[0]) == Approx(10.0));
    CHECK(*measuredValue(baseline[1]) == Approx(30.0));
    CHECK(*measuredValue(baseline[2]) == Approx(50.0));
    CHECK(baseline[0].place.y == Approx(-10.0));
    CHECK(baseline[2].place.y == Approx(-24.0));
    // A point as far along as one dimensioned already gets none of its own.
    std::vector<Point2> twice = points;
    twice.push_back({30.0, -8.0});
    CHECK(dimensionSet(false, false, twice, {20.0, -10.0}, 7.0).size() == 3);
    // Chain: one after another along x, on one line.
    const auto chain = dimensionSet(true, false, points, {20.0, 15.0}, 7.0);
    REQUIRE(chain.size() == 3);
    CHECK(*measuredValue(chain[0]) == Approx(10.0));
    CHECK(*measuredValue(chain[1]) == Approx(20.0));
    CHECK(*measuredValue(chain[2]) == Approx(20.0));
    for (const Annotation& dimension : chain) {
        CHECK(dimension.place.y == Approx(15.0));
        CHECK(dimension.kind == AnnotationKind::Horizontal);
    }
    // Vertical: along y, the two level points one.
    CHECK(dimensionSet(true, true, points, {-10.0, 0.0}, 7.0).size() == 2);
    // Ordinates: each from the first, written in turn.
    Annotation ordinate;
    ordinate.kind = AnnotationKind::OrdinateHorizontal;
    ordinate.points = points;
    CHECK(*measuredValue(ordinate) == Approx(50.0));
    CHECK(dimensionText(ordinate, DrawingStandard::ISO) == "0  30  10  50");
    CHECK(annotationKindFrom("ordinate_vertical") == AnnotationKind::OrdinateVertical);
}

TEST_CASE("A section looks the way its arrows point and keeps its line's way on the paper") {
    const ViewOrientation front = *namedOrientation("front");
    // A level line through the front view, looked at from above (the arrows down): the view from above.
    const ViewOrientation down = sectionOrientation(front, {Point2{-10.0, 0.0}, Point2{10.0, 0.0}}, true);
    CHECK(orientationName(down) == "top");
    // The same line looked at from below.
    const ViewOrientation up = sectionOrientation(front, {Point2{-10.0, 0.0}, Point2{10.0, 0.0}}, false);
    CHECK(orientationName(up) == "bottom");
    // An upright line looked at from the left (the arrows to the right).
    const ViewOrientation side = sectionOrientation(front, {Point2{0.0, -10.0}, Point2{0.0, 10.0}}, true);
    CHECK(same(side.eye, {-1.0, 0.0, 0.0}));
    CHECK(same(side.up(), {0.0, 1.0, 0.0}));
    const Vec3d through = sectionPoint(front, {Point2{3.0, 4.0}, Point2{9.0, 4.0}});
    CHECK(through[0] == Approx(3.0));
    CHECK(through[1] == Approx(4.0));
    // An offset section's line goes through its steps; a half section's turns at its axis towards
    // the arrows' tails (looked at from above: up).
    DrawingView stepped;
    stepped.kind = ViewKind::Section;
    stepped.cut = {Point2{-10.0, 0.0}, Point2{10.0, 5.0}};
    stepped.jogs = {Point2{0.0, 0.0}, Point2{0.0, 5.0}};
    CHECK(sectionPath(stepped).size() == 4);
    DrawingView halfCut;
    halfCut.kind = ViewKind::Section;
    halfCut.cut = {Point2{-10.0, 0.0}, Point2{10.0, 0.0}};
    halfCut.flip = true;
    halfCut.half = true;
    const auto turned = sectionPath(halfCut);
    REQUIRE(turned.size() == 3);
    CHECK(turned[2].x == Approx(10.0));
    CHECK(turned[2].y == Approx(20.0));

    Drawing drawing;
    DrawingView parent;
    parent.id = drawing.nextViewId++;
    parent.source = "part.ctrl3d";
    parent.orientation = front;
    drawing.sheets.front().views.push_back(parent);
    CHECK(nextViewLetter(drawing) == "A");
    DrawingView section;
    section.id = drawing.nextViewId++;
    section.kind = ViewKind::Section;
    section.parent = parent.id;
    section.cut = {Point2{-10.0, 0.0}, Point2{10.0, 0.0}};
    section.flip = true;
    section.letter = "A";
    section.position = {300.0, 50.0};
    drawing.sheets.front().views.push_back(section);
    DrawingView detail;
    detail.id = drawing.nextViewId++;
    detail.kind = ViewKind::Detail;
    detail.parent = parent.id;
    detail.detailCentre = {5.0, 6.0};
    detail.detailRadius = 7.0;
    detail.letter = "B";
    detail.position = {100.0, 50.0};
    drawing.sheets.front().views.push_back(detail);
    DrawingView flat;
    flat.id = drawing.nextViewId++;
    flat.kind = ViewKind::Flat;
    flat.source = "sheet.ctrl3d";
    flat.bendTable = false;
    flat.position = {200.0, 200.0};
    drawing.sheets.front().views.push_back(flat);
    CHECK(nextViewLetter(drawing) == "C");
    // Neither is in line with the parent; a detail is twice its parent's scale.
    CHECK(drawing.viewPosition(*drawing.findView(section.id)).x == Approx(300.0));
    CHECK(drawing.viewScale(*drawing.findView(detail.id)) == Approx(2.0 * drawing.viewScale(parent)));
    CHECK(orientationName(drawing.viewOrientation(*drawing.findView(section.id))) == "top");
    CHECK(orientationName(drawing.viewOrientation(*drawing.findView(detail.id))) == "front");
    CHECK(drawing.viewSource(*drawing.findView(section.id)) == "part.ctrl3d");

    Document document(DocumentType::Drawing, "Sections");
    document.setDrawing(drawing);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_sections.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    std::filesystem::remove(path);
    const Drawing& back = loaded.drawing();
    const DrawingView* s = back.findView(section.id);
    REQUIRE(s != nullptr);
    CHECK(s->kind == ViewKind::Section);
    CHECK(s->flip);
    CHECK(s->cut[1].x == Approx(10.0));
    CHECK(s->letter == "A");
    const DrawingView* d = back.findView(detail.id);
    CHECK(d->kind == ViewKind::Detail);
    CHECK(d->detailRadius == Approx(7.0));
    CHECK(d->detailCentre.y == Approx(6.0));
    CHECK(back.findView(flat.id)->kind == ViewKind::Flat);
    CHECK_FALSE(back.findView(flat.id)->bendTable);
    // Removing the parent takes the section and the detail with it.
    Drawing less = back;
    CHECK(less.removeView(parent.id).size() == 3);
}

TEST_CASE("A sheet's own line widths, lettering, decimal sign and arrow ends go over its standard's") {
    Sheet sheet;
    sheet.standard = DrawingStandard::STN;
    CHECK(sheet.style().visible == Approx(0.5));
    CHECK(sheet.numbers() == DrawingStandard::STN);
    sheet.lineThick = 0.7;
    sheet.lineThin = 0.35;
    sheet.textHeight = 5.0;
    sheet.decimalSign = 2;
    sheet.arrowKind = 3;
    const DrawingStyle style = sheet.style();
    CHECK(style.visible == Approx(0.7));
    CHECK(style.thin == Approx(0.35));
    CHECK(style.textHeight == Approx(5.0));
    CHECK(style.arrowLength == Approx(3.0 * 5.0 / 3.5));
    CHECK(style.arrow == DrawingStyle::Arrow::Stroke);
    Annotation width;
    width.kind = AnnotationKind::Horizontal;
    width.points = {{0.0, 0.0}, {12.5, 0.0}};
    CHECK(dimensionText(width, sheet.numbers()) == "12.5");
    sheet.standard = DrawingStandard::ASME;
    sheet.decimalSign = 1;
    CHECK(dimensionText(width, sheet.numbers()) == "12,5");

    Drawing drawing;
    drawing.sheets.front() = sheet;
    DrawingView view;
    view.id = drawing.nextViewId++;
    view.source = "bar.ctrl3d";
    view.breaks = {{false, 100.0, 200.0}, {true, 5.0, 15.0}};
    drawing.sheets.front().views.push_back(view);
    DrawingView aux;
    aux.id = drawing.nextViewId++;
    aux.kind = ViewKind::Auxiliary;
    aux.parent = view.id;
    aux.cut = {Point2{0.0, 0.0}, Point2{1.0, 1.0}};
    aux.letter = "A";
    drawing.sheets.front().views.push_back(aux);
    Annotation holes;
    holes.id = drawing.nextAnnotationId++;
    holes.view = view.id;
    holes.kind = AnnotationKind::HoleTable;
    holes.points = {{0.0, 0.0}};
    holes.place = {0.0, -20.0};
    drawing.sheets.front().annotations.push_back(holes);
    // Square to a 45-degree edge of the front view, looking from its left.
    const ViewOrientation looks = drawing.viewOrientation(*drawing.findView(aux.id));
    CHECK(looks.eye[0] == Approx(std::sqrt(0.5)));
    CHECK(looks.eye[1] == Approx(-std::sqrt(0.5)));

    Document document(DocumentType::Drawing, "Style");
    document.setDrawing(drawing);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_style.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    std::filesystem::remove(path);
    const Sheet& back = loaded.drawing().sheets.front();
    CHECK(back.lineThick == Approx(0.7));
    CHECK(back.textHeight == Approx(5.0));
    CHECK(back.decimalSign == 1);
    CHECK(back.arrowKind == 3);
    REQUIRE(back.views.front().breaks.size() == 2);
    CHECK(back.views.front().breaks[1].alongY);
    CHECK(back.views.front().breaks[0].to == Approx(200.0));
    CHECK(back.views[1].kind == ViewKind::Auxiliary);
    CHECK(back.annotations.front().kind == AnnotationKind::HoleTable);
}

TEST_CASE("A broken view's frame leaves its stretches out and finds points back") {
    ctrl3d::geom::ViewFrame frame;
    frame.scale = 0.5;
    frame.cx = 0.0;
    frame.cy = 0.0;
    frame.middle = {100.0, 100.0};
    frame.gap = 8.0;  // 16 mm of the plane at 1:2
    frame.breaks = {{0, 100.0, 300.0}};
    CHECK(frame.toPaper({50.0, 0.0})[0] == Approx(125.0));
    // Past the stretch: 200 mm left out and 16 shown as the gap.
    CHECK(frame.toPaper({400.0, 0.0})[0] == Approx(100.0 + (400.0 - 184.0) * 0.5));
    for (const double x : {-20.0, 50.0, 99.0, 301.0, 450.0}) {
        const auto paper = frame.toPaper({x, 7.0});
        const Point2 back = frame.fromPaper(paper[0], paper[1]);
        CHECK(back.x == Approx(x));
        CHECK(back.y == Approx(7.0));
    }
}

TEST_CASE("Views go along when the paper changes") {
    Drawing drawing;
    Sheet& sheet = drawing.sheets.front();
    sheet.format = SheetFormat::A1;
    sheet.landscape = true;
    sheet.scaleNumerator = 1.0;
    sheet.scaleDenominator = 5.0;
    DrawingView front;
    front.id = drawing.nextViewId++;
    front.position = {400.0, 300.0};
    sheet.views.push_back(front);
    DrawingView top;
    top.id = drawing.nextViewId++;
    top.parent = front.id;
    top.side = ViewSide::Below;
    top.offset = 100.0;
    sheet.views.push_back(top);
    const auto before = sheet.size();
    sheet.format = SheetFormat::A3;
    fitViewsToPaper(sheet, before);
    // Half the size: half the scale, the views at the same places in the frame.
    CHECK(sheet.scale() == Approx(0.1));
    CHECK(sheet.views[0].position.x < 210.0);
    CHECK(sheet.views[0].position.y < 150.0);
    CHECK(sheet.views[1].offset == Approx(50.0));
    // Bigger again: the scale stays, the views spread out.
    const auto small = sheet.size();
    sheet.format = SheetFormat::A1;
    fitViewsToPaper(sheet, small);
    CHECK(sheet.scale() == Approx(0.1));
    CHECK(sheet.views[0].position.x == Approx(400.0).margin(1.0));
}

namespace {
std::string group(int code, const std::string& value) { return std::to_string(code) + "\n" + value + "\n"; }
std::string group(int code, double value) {
    std::ostringstream out;
    out << value;
    return group(code, out.str());
}
}  // namespace

TEST_CASE("a DXF is read for the sheet: arcs of polylines, blocks, texts, layers and units") {
    std::string dxf = group(0, "SECTION") + group(2, "HEADER") + group(9, "$INSUNITS") + group(70, 1.0) + group(9, "$DWGCODEPAGE") +
                      group(3, "ANSI_1250") + group(0, "ENDSEC");
    dxf += group(0, "SECTION") + group(2, "TABLES") + group(0, "TABLE") + group(2, "LAYER") + group(0, "LAYER") + group(2, "A") +
           group(62, 1.0) + group(6, "CONTINUOUS") + group(0, "LAYER") + group(2, "OFF") + group(62, -7.0) + group(0, "LAYER") +
           group(2, "AXES") + group(62, 5.0) + group(6, "CENTER") + group(0, "ENDTAB") + group(0, "ENDSEC");
    dxf += group(0, "SECTION") + group(2, "BLOCKS") + group(0, "BLOCK") + group(2, "B") + group(10, 1.0) + group(20, 0.0) +
           group(0, "LINE") + group(8, "0") + group(10, 1.0) + group(20, 0.0) + group(11, 2.0) + group(21, 0.0) + group(0, "ENDBLK") +
           group(0, "ENDSEC");
    dxf += group(0, "SECTION") + group(2, "ENTITIES");
    // A half circle below the chord from (0,0) to (2,0): bulge 1, counter-clockwise.
    dxf += group(0, "LWPOLYLINE") + group(8, "A") + group(90, 2.0) + group(70, 0.0) + group(10, 0.0) + group(20, 0.0) +
           group(42, 1.0) + group(10, 2.0) + group(20, 0.0);
    dxf += group(0, "LINE") + group(8, "OFF") + group(10, 0.0) + group(20, 0.0) + group(11, 9.0) + group(21, 9.0);
    // The block turned 90 degrees at (5,5): its line from its base one inch up.
    dxf += group(0, "INSERT") + group(8, "AXES") + group(2, "B") + group(10, 5.0) + group(20, 5.0) + group(50, 90.0);
    dxf += group(0, "TEXT") + group(8, "A") + group(10, 1.0) + group(20, 2.0) + group(40, 0.5) + group(1, "\xe8\xed %%c5");
    dxf += group(0, "MTEXT") + group(8, "A") + group(10, 0.0) + group(20, 4.0) + group(40, 0.25) + group(1, "{\\fArial;one}\\Ptwo");
    dxf += group(0, "ENDSEC") + group(0, "EOF");
    std::string error;
    const auto read = ctrl3d::geom::parseDxf(dxf, error);
    REQUIRE(read != nullptr);
    REQUIRE(read->paths.size() == 2);  // the line on the layer turned off is left out
    const auto& arc = read->paths[0];
    CHECK(arc.layer == "A");
    CHECK(arc.colour == 0xFF0000);
    double lowest = 0.0;
    for (const auto& p : arc.points) {
        lowest = std::min(lowest, p.y);
        CHECK(std::hypot(p.x - 25.4, p.y) == Catch::Approx(25.4).margin(1e-6));  // inches to mm
    }
    CHECK(lowest == Catch::Approx(-25.4).margin(1e-3));
    const auto& line = read->paths[1];
    CHECK(line.layer == "AXES");  // layer 0 in a block takes the insert's
    CHECK(line.line == 3);
    REQUIRE(line.points.size() == 2);
    CHECK(line.points[0].x == Catch::Approx(127.0));
    CHECK(line.points[0].y == Catch::Approx(127.0));
    CHECK(line.points[1].x == Catch::Approx(127.0).margin(1e-9));
    CHECK(line.points[1].y == Catch::Approx(152.4));
    REQUIRE(read->texts.size() == 3);
    CHECK(read->texts[0].text == "čí ⌀5");  // code page 1250, %%c
    CHECK(read->texts[0].height == Catch::Approx(12.7));
    CHECK(read->texts[1].text == "one");
    CHECK(read->texts[2].text == "two");
    CHECK(read->texts[2].at.y < read->texts[1].at.y);
    CHECK(read->high.x > read->low.x);
    CHECK(ctrl3d::geom::parseDxf("hello\nworld\n", error) == nullptr);
}

TEST_CASE("a drawing's own DXF is read back and an underlay is saved with the drawing") {
    ctrl3d::core::Drawing drawing;
    ctrl3d::core::Annotation box;
    box.id = drawing.nextAnnotationId++;
    box.kind = ctrl3d::core::AnnotationKind::Sketch;
    box.shape = ctrl3d::core::SketchShape::Rectangle;
    box.points = {{50.0, 50.0}, {150.0, 100.0}};
    drawing.sheets[0].annotations.push_back(box);
    auto kernel = ctrl3d::geom::createKernel();
    ctrl3d::geom::DrawingBuilder builder(*kernel, {});
    const auto picture = builder.draw(drawing, 0);
    std::string error;
    const auto read = ctrl3d::geom::parseDxf(ctrl3d::geom::drawingDxf(picture), error);
    REQUIRE(read != nullptr);
    CHECK(read->paths.size() > 10);  // the frame, the title block, the box
    CHECK(!read->texts.empty());
    CHECK(read->high.x == Catch::Approx(420.0).margin(1.0));

    ctrl3d::core::Annotation laid;
    laid.id = drawing.nextAnnotationId++;
    laid.kind = ctrl3d::core::AnnotationKind::Underlay;
    laid.underlay = read;
    laid.framed = true;
    ctrl3d::geom::placeUnderlay(laid, drawing.sheets[0], true);
    CHECK(laid.radius < 1.0);
    drawing.sheets[0].annotations.push_back(laid);
    ctrl3d::core::Document document(ctrl3d::core::DocumentType::Drawing, "Underlay");
    document.setDrawing(drawing);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_underlay_test.ctrl3ddrw").string();
    std::string saveError;
    REQUIRE(ctrl3d::io::save(document, path, saveError));
    ctrl3d::core::Document again;
    REQUIRE(ctrl3d::io::load(path, again, saveError));
    std::filesystem::remove(path);
    const auto* back = again.drawing().findAnnotation(laid.id);
    REQUIRE(back != nullptr);
    REQUIRE(back->underlay != nullptr);
    CHECK(back->underlay->paths.size() == read->paths.size());
    CHECK(back->underlay->texts.size() == read->texts.size());
    CHECK(back->framed);
    CHECK(back->radius == Catch::Approx(laid.radius));
}
