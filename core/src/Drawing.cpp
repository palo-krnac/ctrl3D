#include "ctrl3d/core/Drawing.h"

#include <algorithm>
#include <filesystem>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace ctrl3d::core {
namespace {

Vec3d cross(const Vec3d& a, const Vec3d& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

Vec3d unit(Vec3d v) {
    const double length = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (length < 1e-12) {
        return v;
    }
    return {v[0] / length, v[1] / length, v[2] / length};
}

Vec3d negated(const Vec3d& v) { return {-v[0], -v[1], -v[2]}; }

bool near(const Vec3d& a, const Vec3d& b) {
    return std::abs(a[0] - b[0]) < 1e-6 && std::abs(a[1] - b[1]) < 1e-6 && std::abs(a[2] - b[2]) < 1e-6;
}

struct Named {
    const char* name;
    Vec3d eye, right;
};

const std::vector<Named>& named() {
    const double s3 = 1.0 / std::sqrt(3.0), s2 = 1.0 / std::sqrt(2.0);
    // Dimetric after ISO 5456-3: the x axis drawn at 7 degrees, z at 42, z foreshortened by half.
    // Trimetric: a view from front right above with three different foreshortenings.
    static const std::vector<Named> all = {
        {"front", {0, 0, 1}, {1, 0, 0}},
        {"back", {0, 0, -1}, {-1, 0, 0}},
        {"top", {0, 1, 0}, {1, 0, 0}},
        {"bottom", {0, -1, 0}, {1, 0, 0}},
        {"right", {1, 0, 0}, {0, 0, -1}},
        {"left", {-1, 0, 0}, {0, 0, 1}},
        {"isometric", {s3, s3, s3}, {s2, 0, -s2}},
        {"dimetric", unit({0.3536, 0.3333, 0.8740}), unit({0.9269, 0.0, -0.3750})},
        {"trimetric", unit({0.6, 0.45, 0.66}), unit({0.74, 0.0, -0.6727})},
    };
    return all;
}

}  // namespace

std::array<double, 2> sheetSize(SheetFormat format, bool landscape, double customWidth, double customHeight) {
    std::array<double, 2> size{297.0, 420.0};
    switch (format) {
        case SheetFormat::A4: size = {210.0, 297.0}; break;
        case SheetFormat::A3: size = {297.0, 420.0}; break;
        case SheetFormat::A2: size = {420.0, 594.0}; break;
        case SheetFormat::A1: size = {594.0, 841.0}; break;
        case SheetFormat::A0: size = {841.0, 1189.0}; break;
        case SheetFormat::Custom:
            return {std::max(customWidth, 10.0), std::max(customHeight, 10.0)};
    }
    if (landscape) {
        std::swap(size[0], size[1]);
    }
    return size;
}

const char* toString(SheetFormat format) {
    switch (format) {
        case SheetFormat::A4: return "A4";
        case SheetFormat::A3: return "A3";
        case SheetFormat::A2: return "A2";
        case SheetFormat::A1: return "A1";
        case SheetFormat::A0: return "A0";
        case SheetFormat::Custom: break;
    }
    return "Custom";
}

std::optional<SheetFormat> sheetFormatFrom(const std::string& name) {
    for (const SheetFormat format : {SheetFormat::A4, SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0,
                                     SheetFormat::Custom}) {
        if (name == toString(format)) {
            return format;
        }
    }
    return std::nullopt;
}

const char* toString(Projection projection) {
    return projection == Projection::ThirdAngle ? "third_angle" : "first_angle";
}

std::optional<Projection> projectionFrom(const std::string& name) {
    if (name == "first_angle" || name == "first") {
        return Projection::FirstAngle;
    }
    if (name == "third_angle" || name == "third") {
        return Projection::ThirdAngle;
    }
    return std::nullopt;
}

const char* toString(DrawingStandard standard) {
    switch (standard) {
        case DrawingStandard::ISO: return "ISO";
        case DrawingStandard::ASME: return "ASME";
        case DrawingStandard::DIN: return "DIN";
        case DrawingStandard::STN: return "STN";
        case DrawingStandard::JIS: return "JIS";
    }
    return "ISO";
}

std::optional<DrawingStandard> standardFrom(const std::string& name) {
    for (const DrawingStandard standard :
         {DrawingStandard::ISO, DrawingStandard::ASME, DrawingStandard::DIN, DrawingStandard::STN, DrawingStandard::JIS}) {
        if (name == toString(standard)) {
            return standard;
        }
    }
    if (name == "ANSI") {
        return DrawingStandard::ASME;
    }
    if (name == "CSN" || name == "ČSN") {
        return DrawingStandard::STN;
    }
    return std::nullopt;
}

DrawingStyle styleOf(DrawingStandard standard) {
    DrawingStyle style;
    switch (standard) {
        case DrawingStandard::ASME:
            // Y14.2: thick 0.6, thin 0.3; hidden dashes about 3 mm with 1.5 mm gaps; lettering
            // 3 mm (0.12 in) in a sans serif; the frame half an inch in.
            style.visible = 0.6;
            style.thin = 0.3;
            style.frame = 0.7;
            style.textHeight = 3.0;
            style.captionHeight = 2.0;
            style.titleHeight = 6.0;
            style.hiddenDash = {3.0, 1.5};
            style.centreDash = {20.0, 1.5, 3.0, 1.5};
            style.leftMargin = 12.7;
            style.margin = 12.7;
            style.zone = 100.0;
            style.font = "Arial";
            // Y14.5: arrowheads three times as long as wide, a visible gap at the part,
            // extension lines about 3 mm past the dimension line, values read from the bottom.
            style.arrowLength = 3.0;
            style.arrowHalfWidth = 0.5;
            style.extensionGap = 1.5;
            style.extensionOver = 3.0;
            style.textAlongLine = false;
            break;
        case DrawingStandard::JIS:
            // JIS Z 8114 follows ISO 128 with its own ratios.
            style.hiddenDash = {3.0, 1.0};
            style.centreDash = {15.0, 1.0, 1.5, 1.0};
            style.arrowHalfWidth = 0.6;
            break;
        case DrawingStandard::DIN:
        case DrawingStandard::STN:
        case DrawingStandard::ISO:
            // ISO 129-1: a closed filled arrowhead of 30 degrees, as long as the lettering is
            // nearly high.
            style.arrowHalfWidth = 3.0 * std::tan(15.0 * 3.14159265358979323846 / 180.0);
            break;
    }
    return style;
}

Projection defaultProjection(DrawingStandard standard) {
    return standard == DrawingStandard::ASME ? Projection::ThirdAngle : Projection::FirstAngle;
}

Vec3d ViewOrientation::up() const { return unit(cross(eye, right)); }

std::optional<ViewOrientation> namedOrientation(const std::string& name) {
    for (const Named& one : named()) {
        if (name == one.name) {
            ViewOrientation orientation;
            orientation.eye = unit(one.eye);
            orientation.right = unit(one.right);
            return orientation;
        }
    }
    return std::nullopt;
}

std::string orientationName(const ViewOrientation& orientation) {
    for (const Named& one : named()) {
        if (near(unit(one.eye), orientation.eye) && near(unit(one.right), orientation.right)) {
            return one.name;
        }
    }
    return {};
}

const char* toString(ViewSide side) {
    switch (side) {
        case ViewSide::Above: return "above";
        case ViewSide::Below: return "below";
        case ViewSide::Left: return "left";
        case ViewSide::Right: break;
    }
    return "right";
}

std::optional<ViewSide> viewSideFrom(const std::string& name) {
    for (const ViewSide side : {ViewSide::Above, ViewSide::Below, ViewSide::Left, ViewSide::Right}) {
        if (name == toString(side)) {
            return side;
        }
    }
    return std::nullopt;
}

ViewOrientation projectedOrientation(const ViewOrientation& parent, ViewSide side, Projection projection) {
    // In third angle the view laid on a side is the one seen from that side; in first angle it
    // is the one seen from the opposite side.
    const bool third = projection == Projection::ThirdAngle;
    const Vec3d up = parent.up();
    ViewOrientation view;
    switch (side) {
        case ViewSide::Right:
            view.eye = third ? parent.right : negated(parent.right);
            view.right = third ? negated(parent.eye) : parent.eye;
            break;
        case ViewSide::Left:
            view.eye = third ? negated(parent.right) : parent.right;
            view.right = third ? parent.eye : negated(parent.eye);
            break;
        case ViewSide::Above:
            view.eye = third ? up : negated(up);
            view.right = parent.right;
            break;
        case ViewSide::Below:
            view.eye = third ? negated(up) : up;
            view.right = parent.right;
            break;
    }
    view.eye = unit(view.eye);
    view.right = unit(view.right);
    return view;
}

const std::vector<std::array<double, 2>>& standardScales() {
    static const std::vector<std::array<double, 2>> scales = {
        {1, 1000}, {1, 500}, {1, 200}, {1, 100}, {1, 50}, {1, 20}, {1, 10}, {1, 5}, {1, 2},
        {1, 1},    {2, 1},   {5, 1},   {10, 1},  {20, 1}, {50, 1}};
    return scales;
}

std::string scaleText(double numerator, double denominator) {
    const auto number = [](double value) {
        char text[32];
        if (std::abs(value - std::round(value)) < 1e-9) {
            std::snprintf(text, sizeof text, "%.0f", value);
        } else {
            std::snprintf(text, sizeof text, "%g", value);
        }
        return std::string(text);
    };
    return number(numerator) + ":" + number(denominator);
}

std::array<double, 2> fittingScale(double width, double height, double roomWidth, double roomHeight) {
    std::array<double, 2> best = standardScales().front();
    for (const auto& scale : standardScales()) {
        const double factor = scale[0] / scale[1];
        if (width * factor <= roomWidth && height * factor <= roomHeight) {
            best = scale;
        }
    }
    return best;
}

namespace {
TitleCell titleCell(double x, double y, double width, double height, const char* field, double textHeight = 0.0,
                    bool centred = false) {
    TitleCell cell;
    cell.x = x;
    cell.y = y;
    cell.width = width;
    cell.height = height;
    cell.field = field;
    cell.textHeight = textHeight;
    cell.centred = centred;
    return cell;
}
}  // namespace

std::vector<TitleLayout> titleLayoutPresets() {
    std::vector<TitleLayout> out;
    {
        // ISO 7200: 180 mm wide, who on the left, what in the middle, of what and how on the right.
        TitleLayout iso;
        iso.name = "ISO 7200";
        iso.width = 180.0;
        iso.height = 36.0;
        iso.cells = {titleCell(0, 27, 50, 9, "drawnBy"),       titleCell(0, 18, 50, 9, "checkedBy"),
                     titleCell(0, 9, 50, 9, "approvedBy"),     titleCell(0, 0, 50, 9, "date"),
                     titleCell(50, 27, 80, 9, "company"),      titleCell(50, 9, 80, 18, "title", 5.25, true),
                     titleCell(50, 0, 80, 9, "number", 4.2),   titleCell(130, 27, 50, 9, "material"),
                     titleCell(130, 18, 25, 9, "mass"),        titleCell(155, 18, 25, 9, "scale"),
                     titleCell(130, 9, 25, 9, "projection"),   titleCell(155, 9, 25, 9, "format"),
                     titleCell(130, 0, 15, 9, "revision"),     titleCell(145, 0, 35, 9, "sheet")};
        out.push_back(iso);
    }
    {
        // ASME Y14.1: tolerances, material and the projection on the left, who and when next to
        // them, the company, title and the size, number and revision row on the right.
        TitleLayout asme;
        asme.name = "ASME Y14.1";
        asme.width = 178.0;
        asme.height = 40.0;
        asme.cells = {titleCell(0, 20, 40, 20, "tolerance"),  titleCell(0, 10, 40, 10, "material"),
                      titleCell(0, 0, 40, 10, "projection"),  titleCell(40, 30, 24, 10, "drawnBy"),
                      titleCell(40, 20, 24, 10, "checkedBy"), titleCell(40, 10, 24, 10, "approvedBy"),
                      titleCell(40, 0, 24, 10, "date"),       titleCell(64, 28, 114, 12, "company", 0.0, true),
                      titleCell(64, 14, 114, 14, "title", 5.0, true), titleCell(64, 7, 18, 7, "format"),
                      titleCell(82, 7, 70, 7, "number", 4.2), titleCell(152, 7, 26, 7, "revision"),
                      titleCell(64, 0, 38, 7, "scale"),       titleCell(102, 0, 38, 7, "mass"),
                      titleCell(140, 0, 38, 7, "sheet")};
        out.push_back(asme);
    }
    {
        // Simple: a small block for workshop drawings.
        TitleLayout simple;
        simple.name = "Simple";
        simple.width = 130.0;
        simple.height = 27.0;
        simple.cells = {titleCell(0, 9, 85, 18, "title", 5.0, true), titleCell(85, 18, 45, 9, "number"),
                        titleCell(85, 9, 45, 9, "material"),         titleCell(0, 0, 35, 9, "drawnBy"),
                        titleCell(35, 0, 25, 9, "date"),             titleCell(60, 0, 25, 9, "scale"),
                        titleCell(85, 0, 25, 9, "projection"),       titleCell(110, 0, 20, 9, "sheet")};
        out.push_back(simple);
    }
    return out;
}

TitleLayout defaultTitleLayout(DrawingStandard standard) {
    const auto presets = titleLayoutPresets();
    return standard == DrawingStandard::ASME ? presets[1] : presets[0];
}

void fitViewsToPaper(Sheet& sheet, const std::array<double, 2>& before) {
    const auto after = sheet.size();
    if (sheet.views.empty() || (std::abs(after[0] - before[0]) < 1e-9 && std::abs(after[1] - before[1]) < 1e-9)) {
        return;
    }
    const DrawingStyle style = styleOf(sheet.standard);
    const double left = style.leftMargin, bottom = style.margin;
    const double oldWidth = before[0] - left - style.margin, oldHeight = before[1] - 2.0 * style.margin;
    const double newWidth = after[0] - left - style.margin, newHeight = after[1] - 2.0 * style.margin;
    if (oldWidth <= 0.0 || oldHeight <= 0.0 || newWidth <= 0.0 || newHeight <= 0.0) {
        return;
    }
    const double fx = newWidth / oldWidth, fy = newHeight / oldHeight;
    // Smaller paper: down to the standard scale under what keeps the layout in it.
    double g = 1.0;
    const double shrink = std::min(fx, fy);
    if (shrink < 1.0 - 1e-9) {
        const double now = sheet.scale();
        const double wanted = now * shrink;
        std::array<double, 2> chosen = standardScales().front();
        for (const auto& scale : standardScales()) {
            if (scale[0] / scale[1] <= wanted * 1.05) {  // a few per cent over still keeps clear
                chosen = scale;
            }
        }
        sheet.scaleNumerator = chosen[0];
        sheet.scaleDenominator = chosen[1];
        g = sheet.scale() / now;
    }
    // The views' middles to the same places in the frame; the gaps of projected views and the
    // sizes of views with a scale of their own with the scale.
    for (DrawingView& view : sheet.views) {
        if (view.projected()) {
            view.offset *= g;
        } else {
            view.position.x = left + (view.position.x - left) * fx;
            view.position.y = bottom + (view.position.y - bottom) * fy;
        }
        if (view.scale > 0.0) {
            view.scale *= g;
        }
    }
}

void Sheet::setProjection(Projection to) {
    if (to == projection) {
        return;
    }
    projection = to;
    for (DrawingView& view : views) {
        if (!view.projected()) {
            continue;
        }
        switch (view.side) {
            case ViewSide::Above: view.side = ViewSide::Below; break;
            case ViewSide::Below: view.side = ViewSide::Above; break;
            case ViewSide::Left: view.side = ViewSide::Right; break;
            case ViewSide::Right: view.side = ViewSide::Left; break;
        }
    }
}

DrawingStyle Sheet::style() const {
    DrawingStyle out = styleOf(standard);
    if (lineThick > 0.0) {
        out.visible = lineThick;
        out.frame = std::max(out.frame, lineThick);
    }
    if (lineThin > 0.0) {
        out.thin = lineThin;
    }
    if (textHeight > 0.0) {
        const double k = textHeight / out.textHeight;
        out.textHeight = textHeight;
        out.arrowLength *= k;
        out.arrowHalfWidth *= k;
    }
    if (frameWidth > 0.0) out.frame = frameWidth;
    if (captionHeight > 0.0) out.captionHeight = captionHeight;
    if (titleHeight > 0.0) out.titleHeight = titleHeight;
    if (arrowLength > 0.0) {
        out.arrowHalfWidth *= arrowLength / out.arrowLength;
        out.arrowLength = arrowLength;
    }
    if (extensionGap > 0.0) out.extensionGap = extensionGap;
    if (extensionOver > 0.0) out.extensionOver = extensionOver;
    if (textGap > 0.0) out.textGap = textGap;
    if (textPlacement == 1) out.textAlongLine = true;
    if (textPlacement == 2) out.textAlongLine = false;
    switch (arrowKind) {
        case 1: out.arrow = DrawingStyle::Arrow::Filled; break;
        case 2: out.arrow = DrawingStyle::Arrow::Open; break;
        case 3: out.arrow = DrawingStyle::Arrow::Stroke; break;
        case 4: out.arrow = DrawingStyle::Arrow::Dot; break;
        default: break;
    }
    return out;
}

DrawingStandard Sheet::numbers() const {
    if (decimalSign == 1) {
        return standard == DrawingStandard::ASME || standard == DrawingStandard::JIS ? DrawingStandard::ISO : standard;
    }
    if (decimalSign == 2) {
        return DrawingStandard::ASME;
    }
    return standard;
}

const DrawingView* Drawing::findView(ViewId id) const {
    for (const Sheet& sheet : sheets) {
        for (const DrawingView& view : sheet.views) {
            if (view.id == id) {
                return &view;
            }
        }
    }
    return nullptr;
}

DrawingView* Drawing::findView(ViewId id) {
    return const_cast<DrawingView*>(static_cast<const Drawing*>(this)->findView(id));
}

std::optional<std::size_t> Drawing::sheetOf(ViewId id) const {
    for (std::size_t i = 0; i < sheets.size(); ++i) {
        for (const DrawingView& view : sheets[i].views) {
            if (view.id == id) {
                return i;
            }
        }
    }
    return std::nullopt;
}

double Drawing::viewScale(const DrawingView& view) const {
    if (view.scale > 0.0) {
        return view.scale;
    }
    // A projected view and a section keep their parent's scale; a detail is twice as large.
    if (view.parent != 0) {
        if (const DrawingView* parent = findView(view.parent); parent != nullptr && parent != &view &&
                                                                 view.kind == ViewKind::Detail) {
            return 2.0 * viewScale(*parent);
        }
        if (const DrawingView* parent = findView(view.parent); parent != nullptr && parent != &view) {
            return viewScale(*parent);
        }
    }
    const auto sheet = sheetOf(view.id);
    return sheet ? sheets[*sheet].scale() : 1.0;
}

Point2 Drawing::viewPosition(const DrawingView& view) const {
    if (!view.projected()) {
        return view.position;
    }
    const DrawingView* parent = findView(view.parent);
    if (parent == nullptr || parent == &view) {
        return view.position;
    }
    Point2 at = viewPosition(*parent);
    switch (view.side) {
        case ViewSide::Above: at.y += view.offset; break;
        case ViewSide::Below: at.y -= view.offset; break;
        case ViewSide::Left: at.x -= view.offset; break;
        case ViewSide::Right: at.x += view.offset; break;
    }
    return at;
}

ViewOrientation Drawing::viewOrientation(const DrawingView& view) const {
    if (view.parent == 0) {
        return view.orientation;
    }
    const DrawingView* parent = findView(view.parent);
    if (parent != nullptr && parent != &view && view.kind == ViewKind::Detail) {
        return viewOrientation(*parent);
    }
    if (parent != nullptr && parent != &view && (view.kind == ViewKind::Section || view.kind == ViewKind::Auxiliary)) {
        const auto path = sectionPath(view);
        ViewOrientation seen = sectionOrientation(viewOrientation(*parent), {path[0], path[1]}, view.flip);
        if (view.kind == ViewKind::Section) {
            // A section stands as a view from that side would: the model's up (+Y) up when it lies
            // in the cut, else as a top view (from above) or a bottom view - whichever way its line
            // was drawn and whichever side it is looked at from.
            const Vec3d& e = seen.eye;
            const double ey = e[1];
            Vec3d up;
            if (std::abs(ey) < 0.999) {
                up = {-ey * e[0], 1.0 - ey * e[1], -ey * e[2]};
            } else {
                up = {0.0, 0.0, ey > 0.0 ? -1.0 : 1.0};
            }
            const double ul = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
            for (double& c : up) {
                c /= ul;
            }
            // right = up x eye
            seen.right = {up[1] * e[2] - up[2] * e[1], up[2] * e[0] - up[0] * e[2], up[0] * e[1] - up[1] * e[0]};
        }
        return seen;
    }
    // A view lies on its parent's sheet (one still being placed is not on any yet).
    const auto sheet = sheetOf(view.parent);
    if (parent == nullptr || parent == &view || !sheet) {
        return view.orientation;
    }
    return projectedOrientation(viewOrientation(*parent), view.side, sheets[*sheet].projection);
}

std::string Drawing::viewSource(const DrawingView& view) const {
    if (view.parent == 0) {
        return view.source;
    }
    const DrawingView* parent = findView(view.parent);
    return parent == nullptr || parent == &view ? view.source : viewSource(*parent);
}

std::string Drawing::modelKey(const DrawingView& view) const {
    if (view.projected() && view.explode.empty() && view.pose.empty()) {
        // A projected view shows its parent as exploded.
        const DrawingView* parent = findView(view.parent);
        if (parent != nullptr && parent != &view) {
            return modelKey(*parent);
        }
    }
    std::string key = viewSource(view);
    if (!view.explode.empty()) {
        key += "#explode:";
        char part[160];
        for (const Explode& step : view.explode) {
            std::snprintf(part, sizeof part, "%llu=%.6f,%.6f,%.6f;", static_cast<unsigned long long>(step.component), step.offset[0],
                          step.offset[1], step.offset[2]);
            key += part;
        }
    }
    if (!view.pose.empty()) {
        key += "#pose:" + view.pose;
    }
    return key;
}

std::string Drawing::alternateKey(const DrawingView& view, const std::string& pose) const {
    std::string key = modelKey(view);
    std::string against;
    if (const std::size_t at = key.find("#pose:"); at != std::string::npos) {
        against = key.substr(at + 6);
        key.erase(at);
    }
    return key + "#pose:" + pose + "#against:" + against;
}

// ---------------------------------------------------------------------------
// Annotations

const char* toString(AnnotationKind kind) {
    switch (kind) {
        case AnnotationKind::Horizontal: return "horizontal";
        case AnnotationKind::Vertical: return "vertical";
        case AnnotationKind::Aligned: return "aligned";
        case AnnotationKind::Angle: return "angle";
        case AnnotationKind::Radius: return "radius";
        case AnnotationKind::Diameter: return "diameter";
        case AnnotationKind::Note: return "note";
        case AnnotationKind::Surface: return "surface";
        case AnnotationKind::Balloon: return "balloon";
        case AnnotationKind::HoleTable: return "hole_table";
        case AnnotationKind::OrdinateHorizontal: return "ordinate_horizontal";
        case AnnotationKind::OrdinateVertical: return "ordinate_vertical";
        case AnnotationKind::Geometric: return "geometric";
        case AnnotationKind::Datum: return "datum";
        case AnnotationKind::Weld: return "weld";
        case AnnotationKind::RevisionMark: return "revision_mark";
        case AnnotationKind::Chamfer: return "chamfer";
        case AnnotationKind::CentreLine: return "centre_line";
        case AnnotationKind::WeldBead: return "weld_bead";
        case AnnotationKind::Sketch: return "sketch";
        case AnnotationKind::Underlay: return "underlay";
    }
    return "aligned";
}

std::optional<AnnotationKind> annotationKindFrom(const std::string& name) {
    for (const AnnotationKind kind :
         {AnnotationKind::Horizontal, AnnotationKind::Vertical, AnnotationKind::Aligned, AnnotationKind::Angle,
          AnnotationKind::Radius, AnnotationKind::Diameter, AnnotationKind::Note, AnnotationKind::Surface,
          AnnotationKind::Balloon, AnnotationKind::HoleTable, AnnotationKind::OrdinateHorizontal,
          AnnotationKind::OrdinateVertical, AnnotationKind::Geometric, AnnotationKind::Datum, AnnotationKind::Weld,
          AnnotationKind::RevisionMark, AnnotationKind::Chamfer, AnnotationKind::CentreLine, AnnotationKind::WeldBead,
          AnnotationKind::Sketch, AnnotationKind::Underlay}) {
        if (name == toString(kind)) {
            return kind;
        }
    }
    return std::nullopt;
}

namespace {
const std::pair<WeldKind, const char*> kWeldKinds[] = {
    {WeldKind::None, "none"},   {WeldKind::Fillet, "fillet"}, {WeldKind::SquareButt, "square"},
    {WeldKind::V, "v"},         {WeldKind::Bevel, "bevel"},   {WeldKind::Y, "y"},
    {WeldKind::BevelY, "bevel_y"}, {WeldKind::U, "u"},        {WeldKind::J, "j"},
    {WeldKind::Plug, "plug"},   {WeldKind::Spot, "spot"},     {WeldKind::Seam, "seam"}};
const std::pair<WeldContour, const char*> kWeldContours[] = {
    {WeldContour::None, "none"}, {WeldContour::Flat, "flat"}, {WeldContour::Convex, "convex"}, {WeldContour::Concave, "concave"}};
}  // namespace

const char* toString(WeldKind kind) {
    for (const auto& [k, name] : kWeldKinds) if (k == kind) return name;
    return "none";
}
std::optional<WeldKind> weldKindFrom(const std::string& name) {
    for (const auto& [k, n] : kWeldKinds) if (name == n) return k;
    return std::nullopt;
}
const char* toString(WeldContour contour) {
    for (const auto& [k, name] : kWeldContours) if (k == contour) return name;
    return "none";
}
std::optional<WeldContour> weldContourFrom(const std::string& name) {
    for (const auto& [k, n] : kWeldContours) if (name == n) return k;
    return std::nullopt;
}

const char* toString(ToleranceKind kind) {
    switch (kind) {
        case ToleranceKind::None: return "none";
        case ToleranceKind::Symmetric: return "symmetric";
        case ToleranceKind::Deviation: return "deviation";
        case ToleranceKind::Fit: return "fit";
        case ToleranceKind::Basic: return "basic";
        case ToleranceKind::Reference: return "reference";
    }
    return "none";
}

std::optional<ToleranceKind> toleranceKindFrom(const std::string& name) {
    for (const ToleranceKind kind : {ToleranceKind::None, ToleranceKind::Symmetric, ToleranceKind::Deviation,
                                     ToleranceKind::Fit, ToleranceKind::Basic, ToleranceKind::Reference}) {
        if (name == toString(kind)) {
            return kind;
        }
    }
    return std::nullopt;
}

namespace {

// Where two lines meet, and how far along each the point P lies from there: P - V = a da + b db.
struct Crossing {
    Point2 vertex;
    Point2 da, db;
};

std::optional<Crossing> crossing(const Annotation& annotation) {
    if (annotation.points.size() < 4) {
        return std::nullopt;
    }
    const Point2 a0 = annotation.points[0], a1 = annotation.points[1];
    const Point2 b0 = annotation.points[2], b1 = annotation.points[3];
    const Point2 da{a1.x - a0.x, a1.y - a0.y}, db{b1.x - b0.x, b1.y - b0.y};
    const double cross = da.x * db.y - da.y * db.x;
    const double la = std::hypot(da.x, da.y), lb = std::hypot(db.x, db.y);
    if (la < 1e-9 || lb < 1e-9 || std::abs(cross) < 1e-9 * la * lb) {
        return std::nullopt;
    }
    const double t = ((b0.x - a0.x) * db.y - (b0.y - a0.y) * db.x) / cross;
    return Crossing{{a0.x + t * da.x, a0.y + t * da.y}, {da.x / la, da.y / la}, {db.x / lb, db.y / lb}};
}

}  // namespace

std::optional<std::array<Point2, 2>> angleRays(const Annotation& annotation, Point2* vertex) {
    const auto cut = crossing(annotation);
    if (!cut) {
        return std::nullopt;
    }
    // The sector the place lies in: P - V = alpha da + beta db, the rays turned to the signs.
    const Point2 p{annotation.place.x - cut->vertex.x, annotation.place.y - cut->vertex.y};
    const double det = cut->da.x * cut->db.y - cut->da.y * cut->db.x;
    const double alpha = (p.x * cut->db.y - p.y * cut->db.x) / det;
    const double beta = (cut->da.x * p.y - cut->da.y * p.x) / det;
    const double sa = alpha < 0.0 ? -1.0 : 1.0, sb = beta < 0.0 ? -1.0 : 1.0;
    if (vertex != nullptr) {
        *vertex = cut->vertex;
    }
    return std::array<Point2, 2>{Point2{cut->da.x * sa, cut->da.y * sa}, Point2{cut->db.x * sb, cut->db.y * sb}};
}

std::optional<double> measuredValue(const Annotation& annotation) {
    const auto& p = annotation.points;
    switch (annotation.kind) {
        case AnnotationKind::Horizontal:
        case AnnotationKind::Vertical:
        case AnnotationKind::Aligned: {
            if (p.size() < 2) {
                return std::nullopt;
            }
            const double dx = p[1].x - p[0].x, dy = p[1].y - p[0].y;
            const double value = annotation.kind == AnnotationKind::Horizontal ? std::abs(dx)
                                 : annotation.kind == AnnotationKind::Vertical ? std::abs(dy)
                                                                               : std::hypot(dx, dy);
            return value > 1e-9 ? std::optional<double>(value) : std::nullopt;
        }
        case AnnotationKind::Angle: {
            const auto rays = angleRays(annotation, nullptr);
            if (!rays) {
                return std::nullopt;
            }
            const double dot = (*rays)[0].x * (*rays)[1].x + (*rays)[0].y * (*rays)[1].y;
            return std::acos(std::clamp(dot, -1.0, 1.0)) * 180.0 / 3.14159265358979323846;
        }
        case AnnotationKind::Chamfer: {
            const auto c = chamferSize(annotation);
            return c ? std::optional<double>((*c)[0]) : std::nullopt;
        }
        case AnnotationKind::Radius:
            return annotation.radius > 1e-9 ? std::optional<double>(annotation.radius) : std::nullopt;
        case AnnotationKind::Diameter:
            return annotation.radius > 1e-9 ? std::optional<double>(2.0 * annotation.radius) : std::nullopt;
        case AnnotationKind::OrdinateHorizontal:
        case AnnotationKind::OrdinateVertical: {
            // The farthest point's: an ordinate set with all its points on the origin gives none.
            double far = 0.0;
            for (std::size_t i = 1; i < p.size(); ++i) {
                far = std::max(far, std::abs(annotation.kind == AnnotationKind::OrdinateHorizontal ? p[i].x - p[0].x : p[i].y - p[0].y));
            }
            return far > 1e-9 ? std::optional<double>(far) : std::nullopt;
        }
        case AnnotationKind::Note:
        case AnnotationKind::Surface:
        case AnnotationKind::Balloon:
        case AnnotationKind::HoleTable:
        case AnnotationKind::Geometric:
        case AnnotationKind::Datum:
        case AnnotationKind::Weld:
        case AnnotationKind::RevisionMark:
        case AnnotationKind::CentreLine:
        case AnnotationKind::WeldBead:
        case AnnotationKind::Sketch:
        case AnnotationKind::Underlay:
            break;
    }
    return std::nullopt;
}

namespace {
struct CharacteristicName {
    GeometricCharacteristic characteristic;
    const char* name;
    const char* sign;
    bool datums;
};
constexpr CharacteristicName kCharacteristics[] = {
    {GeometricCharacteristic::Straightness, "straightness", "\u23E4", false},
    {GeometricCharacteristic::Flatness, "flatness", "\u23E5", false},
    {GeometricCharacteristic::Circularity, "circularity", "\u25CB", false},
    {GeometricCharacteristic::Cylindricity, "cylindricity", "\u232D", false},
    {GeometricCharacteristic::LineProfile, "line_profile", "\u2312", true},
    {GeometricCharacteristic::SurfaceProfile, "surface_profile", "\u2313", true},
    {GeometricCharacteristic::Parallelism, "parallelism", "\u2225", true},
    {GeometricCharacteristic::Perpendicularity, "perpendicularity", "\u27C2", true},
    {GeometricCharacteristic::Angularity, "angularity", "\u2220", true},
    {GeometricCharacteristic::Position, "position", "\u2316", true},
    {GeometricCharacteristic::Concentricity, "concentricity", "\u25CE", true},
    {GeometricCharacteristic::Symmetry, "symmetry", "\u232F", true},
    {GeometricCharacteristic::CircularRunout, "circular_runout", "\u2197", true},
    {GeometricCharacteristic::TotalRunout, "total_runout", "\u2330", true},
};
}  // namespace

const char* toString(GeometricCharacteristic characteristic) {
    for (const auto& c : kCharacteristics) {
        if (c.characteristic == characteristic) return c.name;
    }
    return "position";
}

std::optional<GeometricCharacteristic> geometricCharacteristicFrom(const std::string& name) {
    for (const auto& c : kCharacteristics) {
        if (name == c.name) return c.characteristic;
    }
    return std::nullopt;
}

const char* signOf(GeometricCharacteristic characteristic) {
    for (const auto& c : kCharacteristics) {
        if (c.characteristic == characteristic) return c.sign;
    }
    return "?";
}

bool takesDatums(GeometricCharacteristic characteristic) {
    for (const auto& c : kCharacteristics) {
        if (c.characteristic == characteristic) return c.datums;
    }
    return true;
}

std::string nextDatumLetter(const Sheet& sheet) {
    for (char c = 'A'; c <= 'Z'; ++c) {
        if (c == 'I' || c == 'O' || c == 'Q') {
            continue;
        }
        const std::string letter(1, c);
        const bool taken = std::any_of(sheet.annotations.begin(), sheet.annotations.end(), [&](const Annotation& a) {
            return a.kind == AnnotationKind::Datum && a.text == letter;
        });
        if (!taken) {
            return letter;
        }
    }
    return "A";
}

const std::vector<std::string>& hatchPatterns() {
    static const std::vector<std::string> patterns{"general", "steel", "non-ferrous", "light-metal", "plastic", "rubber", "wood"};
    return patterns;
}

std::string hatchPatternOf(const std::string& material) {
    if (material == "steel" || material == "stainless" || material == "titanium") return "steel";
    if (material == "brass" || material == "bronze" || material == "copper") return "non-ferrous";
    if (material == "aluminium") return "light-metal";
    if (material == "abs" || material == "pla" || material == "petg" || material == "nylon" || material == "pom") return "plastic";
    if (material == "rubber") return "rubber";
    if (material == "wood") return "wood";
    return "general";
}

std::optional<std::array<double, 2>> chamferSize(const Annotation& annotation) {
    if (annotation.kind != AnnotationKind::Chamfer || annotation.points.size() < 4) {
        return std::nullopt;
    }
    const auto& p = annotation.points;
    const double cx = p[1].x - p[0].x, cy = p[1].y - p[0].y, rx = p[3].x - p[2].x, ry = p[3].y - p[2].y;
    const double lc = std::hypot(cx, cy), lr = std::hypot(rx, ry);
    if (lc < 1e-9 || lr < 1e-9) {
        return std::nullopt;
    }
    const double along = std::abs(cx * rx + cy * ry) / lr;
    if (along < 1e-9) {
        return std::nullopt;  // square to the reference: no chamfer
    }
    const double angle = std::acos(std::clamp(along / lc, 0.0, 1.0)) * 180.0 / 3.14159265358979323846;
    if (angle < 1e-6) {
        return std::nullopt;  // along it
    }
    // The angle to a tenth of a degree, as a chamfer is made.
    return std::array<double, 2>{along, std::round(angle * 10.0) / 10.0};
}

std::string nextRevisionLetter(const Sheet& sheet) {
    static const std::string letters = "ABCDEFGHJKLMNPRTUVWY";
    if (sheet.revisions.empty()) {
        return "A";
    }
    // The last letter as a number in base 20 over those letters (A = 1, AA = 21 ...), plus one.
    const std::string& last = sheet.revisions.back().letter;
    long value = 0;
    for (const char c : last) {
        const auto at = letters.find(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
        if (at == std::string::npos) {
            return letters.substr(0, 1);  // not a letter of the series: start it
        }
        value = value * 20 + static_cast<long>(at) + 1;
    }
    ++value;
    std::string out;
    while (value > 0) {
        --value;
        out.insert(out.begin(), letters[static_cast<std::size_t>(value % 20)]);
        value /= 20;
    }
    return out;
}

bool isOrdinate(AnnotationKind kind) {
    return kind == AnnotationKind::OrdinateHorizontal || kind == AnnotationKind::OrdinateVertical;
}

std::vector<Annotation> dimensionSet(bool chain, bool vertical, std::vector<Point2> points, Point2 place, double spacing) {
    std::vector<Annotation> out;
    if (points.size() < 2) {
        return out;
    }
    const auto along = [vertical](const Point2& p) { return vertical ? p.y : p.x; };
    const auto across = [vertical](const Point2& p) { return vertical ? p.x : p.y; };
    // Which way the lines stack: away from the points.
    double middle = 0.0;
    for (const Point2& p : points) {
        middle += across(p);
    }
    middle /= static_cast<double>(points.size());
    const double away = across(place) >= middle ? 1.0 : -1.0;
    const auto make = [&](const Point2& a, const Point2& b, double level) {
        Annotation dimension;
        dimension.kind = vertical ? AnnotationKind::Vertical : AnnotationKind::Horizontal;
        dimension.points = {a, b};
        const double mid = (along(a) + along(b)) / 2.0;
        dimension.place = vertical ? Point2{level, mid} : Point2{mid, level};
        return dimension;
    };
    if (chain) {
        std::sort(points.begin(), points.end(), [&](const Point2& a, const Point2& b) { return along(a) < along(b); });
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            if (std::abs(along(points[i + 1]) - along(points[i])) > 1e-9) {
                out.push_back(make(points[i], points[i + 1], across(place)));
            }
        }
        return out;
    }
    const Point2 base = points.front();
    std::vector<Point2> others(points.begin() + 1, points.end());
    std::stable_sort(others.begin(), others.end(), [&](const Point2& a, const Point2& b) {
        return std::abs(along(a) - along(base)) < std::abs(along(b) - along(base));
    });
    double level = across(place);
    std::vector<double> done;
    for (const Point2& p : others) {
        // Once for each distance: points level with one dimensioned already need none.
        const bool again = std::any_of(done.begin(), done.end(), [&](double d) { return std::abs(d - along(p)) <= 1e-9; });
        if (std::abs(along(p) - along(base)) <= 1e-9 || again) {
            continue;
        }
        done.push_back(along(p));
        out.push_back(make(base, p, level));
        level += away * spacing;
    }
    return out;
}

std::string formatValue(double value, int decimals, DrawingStandard standard) {
    const int places = decimals >= 0 ? std::min(decimals, 6) : 2;
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.*f", places, value);
    std::string text = buffer;
    if (decimals < 0 && text.find('.') != std::string::npos) {
        while (text.back() == '0') {
            text.pop_back();
        }
        if (text.back() == '.') {
            text.pop_back();
        }
    }
    if (text == "-0") {
        text = "0";
    }
    if (standard != DrawingStandard::ASME && standard != DrawingStandard::JIS) {
        std::replace(text.begin(), text.end(), '.', ',');
    }
    return text;
}

void Underlay::measure() {
    bool none = true;
    const auto grow = [&](const Point2& p) {
        if (none) {
            low = high = p;
            none = false;
        } else {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
    };
    for (const Path& path : paths) {
        for (const Point2& p : path.points) {
            grow(p);
        }
    }
    for (const Text& text : texts) {
        grow(text.at);
        grow({text.at.x + 0.6 * text.height * static_cast<double>(text.text.size()), text.at.y + text.height});
    }
    if (none) {
        low = high = {};
    }
}

const char* toString(SketchShape shape) {
    switch (shape) {
        case SketchShape::Line: return "line";
        case SketchShape::Polyline: return "polyline";
        case SketchShape::Rectangle: return "rectangle";
        case SketchShape::Circle: return "circle";
        case SketchShape::Arc: return "arc";
        case SketchShape::Text: return "text";
    }
    return "line";
}

std::optional<SketchShape> sketchShapeFrom(const std::string& name) {
    for (const SketchShape each : {SketchShape::Line, SketchShape::Polyline, SketchShape::Rectangle, SketchShape::Circle,
                                   SketchShape::Arc, SketchShape::Text}) {
        if (name == toString(each)) {
            return each;
        }
    }
    return std::nullopt;
}

const char* toString(PaperLine line) {
    switch (line) {
        case PaperLine::Visible: return "visible";
        case PaperLine::Thin: return "thin";
        case PaperLine::Hidden: return "hidden";
        case PaperLine::Centre: return "centre";
        case PaperLine::Phantom: return "phantom";
    }
    return "visible";
}

std::optional<PaperLine> paperLineFrom(const std::string& name) {
    for (const PaperLine each : {PaperLine::Visible, PaperLine::Thin, PaperLine::Hidden, PaperLine::Centre, PaperLine::Phantom}) {
        if (name == toString(each)) {
            return each;
        }
    }
    return std::nullopt;
}

const char* toString(FitDisplay display) {
    switch (display) {
        case FitDisplay::Code: return "code";
        case FitDisplay::CodeAndDeviations: return "code_and_deviations";
        case FitDisplay::Deviations: return "deviations";
        case FitDisplay::Limits: return "limits";
    }
    return "code";
}

std::optional<FitDisplay> fitDisplayFrom(const std::string& name) {
    for (const FitDisplay each : {FitDisplay::Code, FitDisplay::CodeAndDeviations, FitDisplay::Deviations, FitDisplay::Limits}) {
        if (name == toString(each)) {
            return each;
        }
    }
    return std::nullopt;
}

namespace {

// ISO 286-1 sizes: the upper end of each range, the finer steps some deviations take.
constexpr std::array<double, 25> kFitSteps{3, 6, 10, 14, 18, 24, 30, 40, 50, 65, 80, 100, 120,
                                           140, 160, 180, 200, 225, 250, 280, 315, 355, 400, 450, 500};
// Which of the 13 main ranges each fine step lies in (for the standard tolerances).
constexpr std::array<int, 25> kMainOf{0, 1, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9, 10, 10, 11, 11, 12, 12};
// Standard tolerances IT1 to IT11 in µm by main range (IT12 to IT18 are ten times IT7 to IT13 in µm... as below).
constexpr double kIt[18][13] = {
    {0.8, 1, 1, 1.2, 1.5, 1.5, 2, 2.5, 3.5, 4.5, 6, 7, 8},
    {1.2, 1.5, 1.5, 2, 2.5, 2.5, 3, 4, 5, 7, 8, 9, 10},
    {2, 2.5, 2.5, 3, 4, 4, 5, 6, 8, 10, 12, 13, 15},
    {3, 4, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20},
    {4, 5, 6, 8, 9, 11, 13, 15, 18, 20, 23, 25, 27},
    {6, 8, 9, 11, 13, 16, 19, 22, 25, 29, 32, 36, 40},
    {10, 12, 15, 18, 21, 25, 30, 35, 40, 46, 52, 57, 63},
    {14, 18, 22, 27, 33, 39, 46, 54, 63, 72, 81, 89, 97},
    {25, 30, 36, 43, 52, 62, 74, 87, 100, 115, 130, 140, 155},
    {40, 48, 58, 70, 84, 100, 120, 140, 160, 185, 210, 230, 250},
    {60, 75, 90, 110, 130, 160, 190, 220, 250, 290, 320, 360, 400},
    {100, 120, 150, 180, 210, 250, 300, 350, 400, 460, 520, 570, 630},
    {140, 180, 220, 270, 330, 390, 460, 540, 630, 720, 810, 890, 970},
    {250, 300, 360, 430, 520, 620, 740, 870, 1000, 1150, 1300, 1400, 1550},
    {400, 480, 580, 700, 840, 1000, 1200, 1400, 1600, 1850, 2100, 2300, 2500},
    {600, 750, 900, 1100, 1300, 1600, 1900, 2200, 2500, 2900, 3200, 3600, 4000},
    {1000, 1200, 1500, 1800, 2100, 2500, 3000, 3500, 4000, 4600, 5200, 5700, 6300},
    {1400, 1800, 2200, 2700, 3300, 3900, 4600, 5400, 6300, 7200, 8100, 8900, 9700},
};
// Shafts' fundamental deviations in µm by fine step: the upper (es, a to h, as written:
// negative) and the lower (ei, k to z, positive).
struct Deviation {
    const char* letter;
    bool upper;  // es: the upper deviation; else ei
    std::array<double, 25> values;
};
const std::array<Deviation, 18> kShaft{{
    {"a", true, {-270, -270, -280, -290, -290, -300, -300, -310, -320, -340, -360, -380, -410, -460, -520, -580, -660, -740, -820, -920, -1050, -1200, -1350, -1500, -1650}},
    {"b", true, {-140, -140, -150, -150, -150, -160, -160, -170, -180, -190, -200, -220, -240, -260, -280, -310, -340, -380, -420, -480, -540, -600, -680, -760, -840}},
    {"c", true, {-60, -70, -80, -95, -95, -110, -110, -120, -130, -140, -150, -170, -180, -200, -210, -230, -240, -260, -280, -300, -330, -360, -400, -440, -480}},
    {"d", true, {-20, -30, -40, -50, -50, -65, -65, -80, -80, -100, -100, -120, -120, -145, -145, -145, -170, -170, -170, -190, -190, -210, -210, -230, -230}},
    {"e", true, {-14, -20, -25, -32, -32, -40, -40, -50, -50, -60, -60, -72, -72, -85, -85, -85, -100, -100, -100, -110, -110, -125, -125, -135, -135}},
    {"f", true, {-6, -10, -13, -16, -16, -20, -20, -25, -25, -30, -30, -36, -36, -43, -43, -43, -50, -50, -50, -56, -56, -62, -62, -68, -68}},
    {"g", true, {-2, -4, -5, -6, -6, -7, -7, -9, -9, -10, -10, -12, -12, -14, -14, -14, -15, -15, -15, -17, -17, -18, -18, -20, -20}},
    {"h", true, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
    {"k", false, {0, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 5, 5}},
    {"m", false, {2, 4, 6, 7, 7, 8, 8, 9, 9, 11, 11, 13, 13, 15, 15, 15, 17, 17, 17, 20, 20, 21, 21, 23, 23}},
    {"n", false, {4, 8, 10, 12, 12, 15, 15, 17, 17, 20, 20, 23, 23, 27, 27, 27, 31, 31, 31, 34, 34, 37, 37, 40, 40}},
    {"p", false, {6, 12, 15, 18, 18, 22, 22, 26, 26, 32, 32, 37, 37, 43, 43, 43, 50, 50, 50, 56, 56, 62, 62, 68, 68}},
    {"r", false, {10, 15, 19, 23, 23, 28, 28, 34, 34, 41, 43, 51, 54, 63, 65, 68, 77, 80, 84, 94, 98, 108, 114, 126, 132}},
    {"s", false, {14, 19, 23, 28, 28, 35, 35, 43, 43, 53, 59, 71, 79, 92, 100, 108, 122, 130, 140, 158, 170, 190, 208, 232, 252}},
    {"t", false, {NAN, NAN, NAN, NAN, NAN, NAN, 41, 48, 54, 66, 75, 91, 104, 122, 134, 146, 166, 180, 196, 218, 240, 268, 294, 330, 360}},
    {"u", false, {18, 23, 28, 33, 33, 41, 48, 60, 70, 87, 102, 124, 144, 170, 190, 210, 236, 258, 284, 315, 350, 390, 435, 490, 540}},
    {"x", false, {20, 28, 34, 40, 45, 54, 64, 80, 97, 122, 146, 178, 210, 248, 280, 310, 350, 385, 425, 475, 525, 590, 660, 740, 820}},
    {"z", false, {26, 35, 42, 50, 60, 73, 88, 112, 136, 172, 210, 258, 310, 365, 415, 465, 520, 575, 640, 710, 790, 900, 1000, 1100, 1250}},
}};
// A shaft j's lower deviation (IT5 and IT6, IT7) and a hole J's upper one (IT6, IT7, IT8), µm.
constexpr std::array<double, 25> kShaftJ56{-2, -2, -2, -3, -3, -4, -4, -5, -5, -7, -7, -9, -9, -11, -11, -11, -13, -13, -13, -16, -16, -18, -18, -20, -20};
constexpr std::array<double, 25> kShaftJ7{-4, -4, -5, -6, -6, -8, -8, -10, -10, -12, -12, -15, -15, -18, -18, -18, -21, -21, -21, -26, -26, -28, -28, -32, -32};
constexpr std::array<double, 25> kHoleJ6{2, 5, 5, 6, 6, 8, 8, 10, 10, 13, 13, 16, 16, 18, 18, 18, 22, 22, 22, 25, 25, 29, 29, 33, 33};
constexpr std::array<double, 25> kHoleJ7{4, 6, 8, 10, 10, 12, 12, 14, 14, 18, 18, 22, 22, 26, 26, 26, 30, 30, 30, 36, 36, 39, 39, 43, 43};
constexpr std::array<double, 25> kHoleJ8{6, 10, 12, 15, 15, 20, 20, 24, 24, 28, 28, 34, 34, 41, 41, 41, 47, 47, 47, 55, 55, 60, 60, 66, 66};

int fitStep(double nominal) {
    if (!(nominal > 0.0) || nominal > 500.0 + 1e-9) {
        return -1;
    }
    for (std::size_t i = 0; i < kFitSteps.size(); ++i) {
        if (nominal <= kFitSteps[i] + 1e-9) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

}  // namespace

double standardTolerance(double nominal, int grade) {
    const int step = fitStep(nominal);
    if (step < 0 || grade < 1 || grade > 18) {
        return 0.0;
    }
    return kIt[grade - 1][kMainOf[step]] / 1000.0;
}

std::optional<std::array<double, 2>> isoDeviations(double nominal, const std::string& toleranceClass) {
    const int step = fitStep(nominal);
    std::size_t split = 0;
    while (split < toleranceClass.size() && std::isalpha(static_cast<unsigned char>(toleranceClass[split]))) {
        ++split;
    }
    if (step < 0 || split == 0 || split == toleranceClass.size()) {
        return std::nullopt;
    }
    std::string letters = toleranceClass.substr(0, split);
    int grade = 0;
    try {
        std::size_t used = 0;
        grade = std::stoi(toleranceClass.substr(split), &used);
        if (used != toleranceClass.size() - split) {
            return std::nullopt;
        }
    } catch (...) {
        return std::nullopt;
    }
    if (grade < 1 || grade > 18) {
        return std::nullopt;
    }
    const bool hole = std::isupper(static_cast<unsigned char>(letters[0])) != 0;
    for (char& c : letters) {
        if ((std::isupper(static_cast<unsigned char>(c)) != 0) != hole) {
            return std::nullopt;  // "Js7"
        }
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    const double it = kIt[grade - 1][kMainOf[step]];
    const auto out = [&](double upper, double lower) { return std::array<double, 2>{upper / 1000.0 + 0.0, lower / 1000.0 + 0.0}; };
    if (letters == "js") {
        // ±IT/2, an odd IT in µm first made the even one below it.
        double half = it / 2.0;
        if (it == std::floor(it) && static_cast<long long>(it) % 2 == 1) {
            half = (it - 1.0) / 2.0;
        }
        return out(half, -half);
    }
    if (letters == "j") {
        if (hole) {
            const std::array<double, 25>* table = grade == 6 ? &kHoleJ6 : grade == 7 ? &kHoleJ7 : grade == 8 ? &kHoleJ8 : nullptr;
            if (table == nullptr) {
                return std::nullopt;
            }
            return out((*table)[step], (*table)[step] - it);
        }
        if (grade < 5 || grade > 7) {
            return std::nullopt;
        }
        const double ei = grade == 7 ? kShaftJ7[step] : kShaftJ56[step];
        return out(ei + it, ei);
    }
    const auto found = std::find_if(kShaft.begin(), kShaft.end(), [&](const Deviation& d) { return letters == d.letter; });
    if (found == kShaft.end()) {
        return std::nullopt;
    }
    double fundamental = found->values[step];
    if (std::isnan(fundamental)) {
        return std::nullopt;
    }
    if (!hole) {
        if (letters == "k" && (grade < 4 || grade > 7)) {
            fundamental = 0.0;  // k up to IT3 and from IT8 on
        }
        return found->upper ? out(fundamental, fundamental - it) : out(fundamental + it, fundamental);
    }
    // Holes mirror the shafts (ISO 286-1): A to H by the general rule, EI = -es.
    if (found->upper) {
        return out(-fundamental + it, -fundamental);
    }
    // K to Z: ES = -ei, with Δ = ITn - IT(n-1) added for K, M, N up to IT8 and P to Z up to IT7.
    const double delta = (step == 0 || grade < 2) ? 0.0 : it - kIt[grade - 2][kMainOf[step]];
    double es = -fundamental;
    if (letters == "k" || letters == "m" || letters == "n") {
        if (step == 0) {
            es = letters == "k" ? 0.0 : letters == "m" ? -2.0 : -4.0;  // up to 3 mm
        } else if (grade <= 8) {
            es += delta;
        } else if (letters != "m") {
            es = 0.0;  // K and N from IT9 on
        }
    } else if (grade <= 7) {
        es += delta;
    }
    return out(es, es - it);
}

const std::vector<std::string>& preferredFits() {
    static const std::vector<std::string> fits{
        "H7/g6", "H7/h6", "H7/js6", "H7/k6", "H7/n6", "H7/p6", "H7/r6", "H7/s6", "H8/f7", "H8/h7", "H9/d9", "H11/c11",
        "H11/h11", "G7/h6", "F8/h7", "K7/h6", "N7/h6", "P7/h6",
        "H6", "H7", "H8", "H9", "H11", "G7", "F7", "F8", "E9", "D10", "JS7", "K7", "M7", "N7", "P7",
        "g6", "h6", "h7", "h9", "h11", "f7", "e8", "d9", "js6", "k6", "m6", "n6", "p6", "r6", "s6"};
    return fits;
}

std::optional<std::array<double, 2>> fitDeviations(const Annotation& annotation) {
    if (annotation.tolerance != ToleranceKind::Fit || annotation.fit.empty() ||
        annotation.fit.find('/') != std::string::npos || annotation.kind == AnnotationKind::Angle) {
        return std::nullopt;
    }
    const auto value = measuredValue(annotation);
    if (!value) {
        return std::nullopt;
    }
    return isoDeviations(std::abs(*value), annotation.fit);
}

std::optional<std::array<std::string, 2>> dimensionStack(const Annotation& annotation, DrawingStandard standard) {
    if (annotation.tolerance == ToleranceKind::Deviation) {
        return std::array<std::string, 2>{formatDeviation(annotation.upper, standard), formatDeviation(annotation.lower, standard)};
    }
    if (annotation.tolerance != ToleranceKind::Fit || annotation.fitDisplay == FitDisplay::Code) {
        return std::nullopt;
    }
    const auto deviations = fitDeviations(annotation);
    if (!deviations) {
        return std::nullopt;
    }
    if (annotation.fitDisplay == FitDisplay::Limits) {
        const double size = std::abs(*measuredValue(annotation));
        return std::array<std::string, 2>{formatValue(size + (*deviations)[0], 3, standard),
                                          formatValue(size + (*deviations)[1], 3, standard)};
    }
    return std::array<std::string, 2>{formatDeviation((*deviations)[0], standard), formatDeviation((*deviations)[1], standard)};
}

const char* toString(PartsLevel level) {
    switch (level) {
        case PartsLevel::TopLevel: return "top_level";
        case PartsLevel::PartsOnly: return "parts_only";
        case PartsLevel::Indented: return "indented";
    }
    return "top_level";
}

std::optional<PartsLevel> partsLevelFrom(const std::string& name) {
    for (const PartsLevel each : {PartsLevel::TopLevel, PartsLevel::PartsOnly, PartsLevel::Indented}) {
        if (name == toString(each)) {
            return each;
        }
    }
    return std::nullopt;
}

std::vector<PartsColumn> defaultPartsColumns() {
    return {{"item", "", 14.0}, {"quantity", "", 14.0}, {"name", "", 70.0}, {"file", "", 47.0}, {"material", "", 0.0}};
}

bool linksProperties(const std::string& text) {
    return text.find("$PRP:\"") != std::string::npos;
}

std::string expandProperties(const std::string& text, const std::map<std::string, std::string>& properties) {
    const auto lower = [](std::string word) {
        std::transform(word.begin(), word.end(), word.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return word;
    };
    std::string out;
    std::size_t at = 0;
    while (true) {
        const std::size_t mark = text.find("$PRP:\"", at);
        const std::size_t close = mark == std::string::npos ? std::string::npos : text.find('"', mark + 6);
        if (close == std::string::npos) {
            out += text.substr(at);
            return out;
        }
        out += text.substr(at, mark - at);
        const std::string key = lower(text.substr(mark + 6, close - mark - 6));
        for (const auto& [name, value] : properties) {
            if (lower(name) == key) {
                out += value;
                break;
            }
        }
        at = close + 1;
    }
}

std::string formatDeviation(double value, DrawingStandard standard) {
    if (std::abs(value) < 1e-12) {
        return "0";
    }
    // Deviations keep up to three decimals: 0,025.
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.3f", std::abs(value));
    std::string text = buffer;
    while (text.back() == '0') {
        text.pop_back();
    }
    if (text.back() == '.') {
        text.pop_back();
    }
    if (standard != DrawingStandard::ASME && standard != DrawingStandard::JIS) {
        std::replace(text.begin(), text.end(), '.', ',');
    }
    return (value > 0.0 ? "+" : "-") + text;
}

std::string dimensionText(const Annotation& annotation, DrawingStandard standard) {
    if (annotation.kind == AnnotationKind::Note || annotation.kind == AnnotationKind::Surface ||
        annotation.kind == AnnotationKind::Balloon || annotation.kind == AnnotationKind::HoleTable) {
        return annotation.text;
    }
    if (annotation.kind == AnnotationKind::Datum || annotation.kind == AnnotationKind::RevisionMark) {
        return annotation.text;
    }
    if (annotation.kind == AnnotationKind::Underlay) {
        if (!annotation.underlay) {
            return {};
        }
        const std::string& source = annotation.underlay->source;
        const std::u8string name = std::filesystem::path(std::u8string(source.begin(), source.end())).filename().u8string();
        return std::string(name.begin(), name.end());
    }
    if (annotation.kind == AnnotationKind::Weld) {
        // "a5 fillet 4×50 / other: ... | 135": each side as written, then the tail.
        const auto side = [](const WeldSide& w) {
            std::string out = w.size;
            if (w.kind != WeldKind::None) out += (out.empty() ? "" : " ") + std::string(toString(w.kind));
            if (!w.length.empty()) out += (out.empty() ? "" : " ") + w.length;
            return out;
        };
        std::string all = side(annotation.weldArrow);
        if (annotation.weldOther.kind != WeldKind::None) all += (all.empty() ? "/ " : " / ") + side(annotation.weldOther);
        if (annotation.allAround) all += " (all round)";
        if (annotation.fieldWeld) all += " (site)";
        if (!annotation.text.empty()) all += " | " + annotation.text;
        return all;
    }
    if (annotation.kind == AnnotationKind::Geometric) {
        // "⌖ | ⌀0,1 Ⓜ | A | B": the frame's compartments in a row.
        std::string all = signOf(annotation.characteristic);
        all += " | ";
        if (annotation.zoneDiameter) all += "\u2300";
        all += formatValue(annotation.upper, annotation.decimals, standard);
        if (annotation.modifier == "M") all += " \u24C2";
        else if (annotation.modifier == "L") all += " \u24C1";
        for (const std::string& datum : annotation.datums) {
            if (!datum.empty()) all += " | " + datum;
        }
        return all;
    }
    if (isOrdinate(annotation.kind) && annotation.points.size() >= 2) {
        // The values one after another, as they are written at their lines.
        std::string all;
        for (std::size_t i = 0; i < annotation.points.size(); ++i) {
            const double v = annotation.kind == AnnotationKind::OrdinateHorizontal ? annotation.points[i].x - annotation.points[0].x
                                                                                    : annotation.points[i].y - annotation.points[0].y;
            all += (i == 0 ? "" : "  ") + formatValue(std::abs(v) < 1e-9 ? 0.0 : v, annotation.decimals, standard);
        }
        return all;
    }
    const auto value = measuredValue(annotation);
    std::string number = value ? formatValue(*value, annotation.decimals, standard) : std::string("?");
    if (annotation.kind == AnnotationKind::Diameter) {
        number = "\xE2\x8C\x80" + number;
    } else if (annotation.kind == AnnotationKind::Radius) {
        number = "R" + number;
    } else if (annotation.kind == AnnotationKind::Angle) {
        number += "\xC2\xB0";
    } else if (annotation.kind == AnnotationKind::Chamfer) {
        if (const auto c = chamferSize(annotation)) {
            number += (standard == DrawingStandard::ASME ? " X " : " \xC3\x97 ") + formatValue((*c)[1], -1, standard) + "\xC2\xB0";
        }
    }
    std::string body;
    if (annotation.text.empty()) {
        body = number;
    } else {
        body = annotation.text;
        for (std::size_t at = body.find("<>"); at != std::string::npos; at = body.find("<>", at + number.size())) {
            body.replace(at, 2, number);
        }
    }
    std::string text = annotation.prefix + body + annotation.suffix;
    switch (annotation.tolerance) {
        case ToleranceKind::Symmetric:
            text += " \xC2\xB1" + formatValue(std::abs(annotation.upper), -1, standard);
            break;
        case ToleranceKind::Fit:
            if (!annotation.fit.empty() && annotation.fitDisplay != FitDisplay::Code && fitDeviations(annotation)) {
                if (annotation.fitDisplay == FitDisplay::CodeAndDeviations) {
                    text += " " + annotation.fit;
                } else if (annotation.fitDisplay == FitDisplay::Limits) {
                    // The limits are written in the value's place.
                    text = annotation.prefix + (annotation.kind == AnnotationKind::Diameter ? "\xE2\x8C\x80"
                                                : annotation.kind == AnnotationKind::Radius ? "R" : "") + annotation.suffix;
                }
            } else if (!annotation.fit.empty()) {
                text += " " + annotation.fit;
            }
            break;
        case ToleranceKind::Reference:
            text = "(" + text + ")";
            break;
        default:
            break;
    }
    return text;
}

int nextBalloonNumber(const Sheet& sheet) {
    int highest = 0;
    for (const Annotation& annotation : sheet.annotations) {
        if (annotation.kind == AnnotationKind::Balloon) {
            std::vector<std::string> numbers = annotation.stack;
            numbers.push_back(annotation.text);
            for (const std::string& number : numbers) {
                try {
                    highest = std::max(highest, std::stoi(number));
                } catch (...) {
                }
            }
        }
    }
    return highest + 1;
}

const Annotation* Drawing::findAnnotation(AnnotationId id) const {
    for (const Sheet& sheet : sheets) {
        for (const Annotation& annotation : sheet.annotations) {
            if (annotation.id == id) {
                return &annotation;
            }
        }
    }
    return nullptr;
}

std::optional<std::size_t> Drawing::sheetOfAnnotation(AnnotationId id) const {
    for (std::size_t i = 0; i < sheets.size(); ++i) {
        for (const Annotation& annotation : sheets[i].annotations) {
            if (annotation.id == id) {
                return i;
            }
        }
    }
    return std::nullopt;
}

Annotation* Drawing::findAnnotation(AnnotationId id) {
    return const_cast<Annotation*>(static_cast<const Drawing*>(this)->findAnnotation(id));
}

std::vector<ViewId> Drawing::removeView(ViewId id) {
    const auto index = sheetOf(id);
    if (!index) {
        return {};
    }
    Sheet& sheet = sheets[*index];
    std::vector<ViewId> gone{id};
    for (bool more = true; more;) {
        more = false;
        for (const DrawingView& view : sheet.views) {
            if (view.parent != 0 && std::find(gone.begin(), gone.end(), view.parent) != gone.end() &&
                std::find(gone.begin(), gone.end(), view.id) == gone.end()) {
                gone.push_back(view.id);
                more = true;
            }
        }
    }
    const auto taken = [&](ViewId view) { return std::find(gone.begin(), gone.end(), view) != gone.end(); };
    sheet.views.erase(std::remove_if(sheet.views.begin(), sheet.views.end(),
                                     [&](const DrawingView& view) { return taken(view.id); }),
                      sheet.views.end());
    sheet.annotations.erase(std::remove_if(sheet.annotations.begin(), sheet.annotations.end(),
                                           [&](const Annotation& annotation) { return taken(annotation.view); }),
                            sheet.annotations.end());
    return gone;
}

const char* toString(ViewKind kind) {
    switch (kind) {
        case ViewKind::Model: return "model";
        case ViewKind::Section: return "section";
        case ViewKind::Detail: return "detail";
        case ViewKind::Flat: return "flat";
        case ViewKind::Auxiliary: return "auxiliary";
    }
    return "model";
}

std::optional<ViewKind> viewKindFrom(const std::string& name) {
    for (const ViewKind kind : {ViewKind::Model, ViewKind::Section, ViewKind::Detail, ViewKind::Flat, ViewKind::Auxiliary}) {
        if (name == toString(kind)) {
            return kind;
        }
    }
    return std::nullopt;
}

namespace {

// The cutting line on the paper: along it, and the way the arrows point.
std::array<Point2, 2> cutFrame(const std::array<Point2, 2>& cut, bool flip) {
    double dx = cut[1].x - cut[0].x, dy = cut[1].y - cut[0].y;
    const double l = std::hypot(dx, dy);
    if (l < 1e-12) {
        dx = 1.0;
        dy = 0.0;
    } else {
        dx /= l;
        dy /= l;
    }
    const double s = flip ? -1.0 : 1.0;
    return {Point2{dx, dy}, Point2{-dy * s, dx * s}};
}

Vec3d combine(const Vec3d& a, double ka, const Vec3d& b, double kb) {
    return {a[0] * ka + b[0] * kb, a[1] * ka + b[1] * kb, a[2] * ka + b[2] * kb};
}

}  // namespace

ViewOrientation sectionOrientation(const ViewOrientation& parent, const std::array<Point2, 2>& cut, bool flip) {
    const auto [along, arrows] = cutFrame(cut, flip);
    const Vec3d up = parent.up();
    // The line in the model, and the way one looks: the arrows' way.
    const Vec3d line = combine(parent.right, along.x, up, along.y);
    const Vec3d look = combine(parent.right, arrows.x, up, arrows.y);
    // Laid out as a view seen from the arrows' side would be (first angle: the way they point):
    // the line keeps its way on the paper, the parent's eye goes the arrows' way.
    ViewOrientation out;
    out.eye = {-look[0], -look[1], -look[2]};
    out.right = combine(line, along.x, parent.eye, arrows.x);
    return out;
}

Vec3d sectionPoint(const ViewOrientation& parent, const std::array<Point2, 2>& cut) {
    return combine(parent.right, cut[0].x, parent.up(), cut[0].y);
}

std::vector<Point2> sectionPath(const DrawingView& view) {
    std::vector<Point2> path{view.cut[0]};
    if (view.kind == ViewKind::Section) {
        path.insert(path.end(), view.jogs.begin(), view.jogs.end());
    }
    path.push_back(view.cut[1]);
    if (view.kind == ViewKind::Section && view.half) {
        const Point2& a = path[path.size() - 2];
        const Point2& b = path.back();
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        const auto frame = cutFrame({path[0], path[1]}, view.flip);
        path.push_back({b.x - frame[1].x * length, b.y - frame[1].y * length});
    }
    return path;
}

std::vector<Vec3d> sectionPath3d(const ViewOrientation& parent, const DrawingView& view) {
    std::vector<Vec3d> out;
    const Vec3d up = parent.up();
    for (const Point2& p : sectionPath(view)) {
        out.push_back(combine(parent.right, p.x, up, p.y));
    }
    return out;
}

std::string nextViewLetter(const Drawing& drawing) {
    for (char letter = 'A'; letter <= 'Z'; ++letter) {
        if (letter == 'I' || letter == 'O' || letter == 'Q' || letter == 'X') {
            continue;
        }
        bool taken = false;
        for (const Sheet& sheet : drawing.sheets) {
            for (const DrawingView& view : sheet.views) {
                taken = taken || view.letter == std::string(1, letter);
            }
        }
        if (!taken) {
            return std::string(1, letter);
        }
    }
    return "Z";
}

Drawing templateOf(const Drawing& drawing) {
    Drawing out = drawing;
    for (Sheet& sheet : out.sheets) {
        sheet.views.clear();
        std::erase_if(sheet.annotations, [](const Annotation& a) { return a.view != 0; });
        sheet.revisions.clear();
        sheet.listView = 0;
        sheet.partsEdits.clear();
        for (const char* key : {"title", "number", "date", "revision", "mass"}) {
            sheet.titleBlock.fields.erase(key);
        }
    }
    out.nextViewId = 1;
    return out;
}

Drawing fromTemplate(const Drawing& templ) {
    Drawing out = templateOf(templ);
    return out;
}

}  // namespace ctrl3d::core
