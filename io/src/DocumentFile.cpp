#include "ctrl3d/io/DocumentFile.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <nlohmann/json.hpp>

namespace ctrl3d::io {
namespace {

using json = nlohmann::json;
using namespace ctrl3d::core;

// Thrown while reading when the file does not have the expected shape.
struct FormatError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

json vecJson(const core::Vec3d& v) { return json::array({v[0], v[1], v[2]}); }

core::Vec3d vecFrom(const json& item, const core::Vec3d& fallback) {
    if (!item.is_array() || item.size() != 3) {
        return fallback;
    }
    return {item[0].get<double>(), item[1].get<double>(), item[2].get<double>()};
}

json layoutJson(const core::TitleLayout& layout) {
    json cells = json::array();
    for (const core::TitleCell& cell : layout.cells) {
        json item = {{"box", json::array({cell.x, cell.y, cell.width, cell.height})}, {"field", cell.field}};
        if (!cell.caption.empty()) item["caption"] = cell.caption;
        if (cell.textHeight > 0.0) item["textHeight"] = cell.textHeight;
        if (cell.centred) item["centred"] = true;
        cells.push_back(std::move(item));
    }
    json result = {{"name", layout.name}, {"size", json::array({layout.width, layout.height})}, {"cells", std::move(cells)}};
    if (!layout.logoPng.empty()) {
        result["logo"] = {{"png", layout.logoPng}, {"rgb", layout.logoRgb}, {"pixels", json::array({layout.logoWidth, layout.logoHeight})}};
    }
    return result;
}

core::TitleLayout layoutFrom(const json& item) {
    core::TitleLayout layout;
    layout.name = item.value("name", std::string());
    if (item.contains("size") && item.at("size").is_array() && item.at("size").size() == 2) {
        layout.width = item.at("size")[0].get<double>();
        layout.height = item.at("size")[1].get<double>();
    }
    if (!(layout.width > 0.0) || !(layout.height > 0.0)) {
        throw FormatError("a title block has no size");
    }
    for (const json& entry : item.value("cells", json::array())) {
        core::TitleCell cell;
        const json box = entry.value("box", json::array());
        if (!box.is_array() || box.size() != 4) {
            throw FormatError("a box of a title block has no place");
        }
        cell.x = box[0].get<double>();
        cell.y = box[1].get<double>();
        cell.width = box[2].get<double>();
        cell.height = box[3].get<double>();
        cell.field = entry.value("field", std::string());
        cell.caption = entry.value("caption", std::string());
        cell.textHeight = entry.value("textHeight", 0.0);
        cell.centred = entry.value("centred", false);
        layout.cells.push_back(std::move(cell));
    }
    if (item.contains("logo") && item.at("logo").is_object()) {
        const json& logo = item.at("logo");
        layout.logoPng = logo.value("png", std::string());
        layout.logoRgb = logo.value("rgb", std::string());
        const json pixels = logo.value("pixels", json::array());
        if (pixels.is_array() && pixels.size() == 2) {
            layout.logoWidth = pixels[0].get<int>();
            layout.logoHeight = pixels[1].get<int>();
        }
    }
    return layout;
}

json drawingJson(const core::Drawing& drawing) {
    json sheets = json::array();
    for (const core::Sheet& sheet : drawing.sheets) {
        json views = json::array();
        for (const core::DrawingView& view : sheet.views) {
            json item = {{"id", view.id},
                         {"name", view.name},
                         {"eye", vecJson(view.orientation.eye)},
                         {"right", vecJson(view.orientation.right)},
                         {"position", json::array({view.position.x, view.position.y})},
                         {"scale", view.scale},
                         {"hiddenLines", view.hiddenLines},
                         {"tangentLines", view.tangentLines},
                         {"centreMarks", view.centreMarks}, {"centreLines", view.centreLines}};
        if (!view.explode.empty()) {
            json moves = json::array();
            for (const core::Explode& step : view.explode) {
                moves.push_back({{"component", step.component}, {"offset", vecJson(step.offset)}});
            }
            item["explode"] = std::move(moves);
            if (!view.explodeLines) item["explodeLines"] = false;
        }
        if (!view.pose.empty()) item["pose"] = view.pose;
        if (!view.alternates.empty()) item["alternates"] = view.alternates;
        if (view.crop.size() >= 3) {
            json crop = json::array();
            for (const core::Point2& p : view.crop) crop.push_back({p.x, p.y});
            item["crop"] = std::move(crop);
        }
        if (view.centreOvershoot > 0.0) {
            item["centreOvershoot"] = view.centreOvershoot;
        }
        if (!view.hiddenCentres.empty()) {
            json hidden = json::array();
            for (const core::Point2& p : view.hiddenCentres) hidden.push_back({p.x, p.y});
            item["hiddenCentres"] = std::move(hidden);
        }
        if (!view.hatches.empty()) {
            json hatches = json::array();
            for (const core::HatchStyle& style : view.hatches) {
                json each = {{"solid", style.solid}};
                if (!std::isnan(style.angle)) each["angle"] = style.angle;
                if (style.spacing > 0.0) each["spacing"] = style.spacing;
                if (!style.pattern.empty()) each["pattern"] = style.pattern;
                hatches.push_back(std::move(each));
            }
            item["hatches"] = std::move(hatches);
        }
        if (!view.brokenOuts.empty()) {
            json cuts = json::array();
            for (const core::BrokenOut& cut : view.brokenOuts) {
                json outline = json::array();
                for (const core::Point2& p : cut.outline) outline.push_back({p.x, p.y});
                cuts.push_back({{"outline", std::move(outline)}, {"depth", cut.depth}});
            }
            item["brokenOuts"] = std::move(cuts);
        }
            if (!view.source.empty()) {
                item["source"] = view.source;
            }
            if (view.parent != 0) {
                item["parent"] = view.parent;
                item["side"] = core::toString(view.side);
                item["offset"] = view.offset;
            }
            if (view.kind != core::ViewKind::Model) {
                item["kind"] = core::toString(view.kind);
            }
            if (!view.breaks.empty()) {
                json breaks = json::array();
                for (const auto& cut : view.breaks) {
                    breaks.push_back({{"alongY", cut.alongY}, {"from", cut.from}, {"to", cut.to}});
                }
                item["breaks"] = std::move(breaks);
            }
            if (view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Auxiliary) {
                item["cut"] = json::array({json::array({view.cut[0].x, view.cut[0].y}), json::array({view.cut[1].x, view.cut[1].y})});
                item["flip"] = view.flip;
                if (!view.jogs.empty()) {
                    json jogs = json::array();
                    for (const auto& p : view.jogs) {
                        jogs.push_back(json::array({p.x, p.y}));
                    }
                    item["jogs"] = std::move(jogs);
                }
                if (view.half) {
                    item["half"] = true;
                }
                if (view.aligned) {
                    item["aligned"] = true;
                }
                if (view.profileOnly) {
                    item["profileOnly"] = true;
                }
                if (view.revolved) {
                    item["revolved"] = true;
                }
            }
            if (view.kind == core::ViewKind::Detail) {
                item["detail"] = {{"centre", json::array({view.detailCentre.x, view.detailCentre.y})}, {"radius", view.detailRadius}};
            }
            if (view.kind == core::ViewKind::Flat) {
                item["bendTable"] = view.bendTable;
            }
            if (!view.letter.empty()) {
                item["letter"] = view.letter;
            }
            if (!view.label.empty()) {
                item["label"] = view.label;
            }
            views.push_back(std::move(item));
        }
        json annotations = json::array();
        for (const core::Annotation& annotation : sheet.annotations) {
            json points = json::array();
            for (const core::Point2& point : annotation.points) {
                points.push_back(json::array({point.x, point.y}));
            }
            json item = {{"id", annotation.id},
                         {"view", annotation.view},
                         {"kind", core::toString(annotation.kind)},
                         {"points", std::move(points)},
                         {"place", json::array({annotation.place.x, annotation.place.y})}};
            if (annotation.kind == core::AnnotationKind::Radius || annotation.kind == core::AnnotationKind::Diameter) {
                item["centre"] = json::array({annotation.centre.x, annotation.centre.y});
                item["radius"] = annotation.radius;
            }
            if (annotation.anchorsHold() &&
                std::any_of(annotation.anchors.begin(), annotation.anchors.end(), [](std::uint8_t k) { return k != 0; })) {
                json anchors = json::array();
                for (const std::uint8_t k : annotation.anchors) anchors.push_back(static_cast<int>(k));
                item["anchors"] = std::move(anchors);
            }
            if (!annotation.layer.empty()) item["layer"] = annotation.layer;
            if (annotation.colour >= 0) item["colour"] = annotation.colour;
            if (annotation.lineWidth > 0.0) item["lineWidth"] = annotation.lineWidth;
            if (!annotation.stack.empty()) {
                item["stack"] = annotation.stack;
                item["stackSide"] = annotation.stackSide;
            }
            if (annotation.kind == core::AnnotationKind::Underlay && annotation.underlay) {
                const core::Underlay& u = *annotation.underlay;
                json paths = json::array(), texts = json::array();
                for (const core::Underlay::Path& path : u.paths) {
                    json flat = json::array();
                    for (const core::Point2& p : path.points) {
                        flat.push_back(p.x);
                        flat.push_back(p.y);
                    }
                    json entry = {{"p", std::move(flat)}};
                    if (path.closed) entry["closed"] = true;
                    if (path.filled) entry["filled"] = true;
                    if (!path.layer.empty()) entry["layer"] = path.layer;
                    if (path.colour >= 0) entry["colour"] = path.colour;
                    if (path.line != 1) entry["line"] = path.line;
                    if (path.width > 0.0) entry["width"] = path.width;
                    paths.push_back(std::move(entry));
                }
                for (const core::Underlay::Text& text : u.texts) {
                    json entry = {{"at", json::array({text.at.x, text.at.y})}, {"height", text.height}, {"text", text.text}};
                    if (text.angle != 0.0) entry["angle"] = text.angle;
                    if (text.align != 0) entry["align"] = text.align;
                    if (text.valign != 0) entry["valign"] = text.valign;
                    if (!text.layer.empty()) entry["layer"] = text.layer;
                    if (text.colour >= 0) entry["colour"] = text.colour;
                    texts.push_back(std::move(entry));
                }
                item["underlay"] = {{"source", u.source}, {"paths", std::move(paths)}, {"texts", std::move(texts)}};
                item["scale"] = annotation.radius;
                item["rotation"] = annotation.upper;
                if (annotation.framed) item["titleBlock"] = true;
            }
            if (annotation.kind == core::AnnotationKind::Sketch) {
                item["shape"] = core::toString(annotation.shape);
                item["line"] = core::toString(annotation.line);
                item["centre"] = json::array({annotation.centre.x, annotation.centre.y});
                item["radius"] = annotation.radius;
                item["start"] = annotation.upper;
                item["end"] = annotation.lower;
                if (annotation.closed) item["closed"] = true;
                if (annotation.framed) item["framed"] = true;
            }
            if (!annotation.text.empty()) item["text"] = annotation.text;
            if (!annotation.prefix.empty()) item["prefix"] = annotation.prefix;
            if (!annotation.suffix.empty()) item["suffix"] = annotation.suffix;
            if (annotation.tolerance != core::ToleranceKind::None) {
                item["tolerance"] = core::toString(annotation.tolerance);
                item["upper"] = annotation.upper;
                item["lower"] = annotation.lower;
                if (!annotation.fit.empty()) item["fit"] = annotation.fit;
                if (annotation.fitDisplay != core::FitDisplay::Code) item["fitDisplay"] = core::toString(annotation.fitDisplay);
            }
            if (annotation.decimals >= 0) item["decimals"] = annotation.decimals;
            if (annotation.kind == core::AnnotationKind::WeldBead) {
                item["width"] = annotation.upper;
                if (annotation.weldSection) item["section"] = true;
                if (annotation.flip) item["flip"] = true;
            }
            if (annotation.kind == core::AnnotationKind::Surface) item["process"] = static_cast<int>(annotation.process);
            if (annotation.kind == core::AnnotationKind::Geometric) {
                item["characteristic"] = core::toString(annotation.characteristic);
                if (annotation.zoneDiameter) item["zone_diameter"] = true;
                if (!annotation.modifier.empty()) item["modifier"] = annotation.modifier;
                if (!annotation.datums.empty()) item["datums"] = annotation.datums;
            }
            if (annotation.kind == core::AnnotationKind::Weld) {
                const auto side = [](const core::WeldSide& w) {
                    json out = {{"kind", core::toString(w.kind)}};
                    if (!w.size.empty()) out["size"] = w.size;
                    if (!w.length.empty()) out["length"] = w.length;
                    if (w.contour != core::WeldContour::None) out["contour"] = core::toString(w.contour);
                    return out;
                };
                item["arrow_side"] = side(annotation.weldArrow);
                if (annotation.weldOther.kind != core::WeldKind::None) item["other_side"] = side(annotation.weldOther);
                if (annotation.allAround) item["all_around"] = true;
                if (annotation.fieldWeld) item["field_weld"] = true;
            }
            annotations.push_back(std::move(item));
        }
        json fields = json::object();
        for (const auto& [key, value] : sheet.titleBlock.fields) {
            fields[key] = value;
        }
        json captions = json::object();
        for (const auto& [key, value] : sheet.titleBlock.captions) {
            captions[key] = value;
        }
        json item = {{"name", sheet.name},
                     {"format", core::toString(sheet.format)},
                     {"landscape", sheet.landscape},
                     {"scale", json::array({sheet.scaleNumerator, sheet.scaleDenominator})},
                     {"projection", core::toString(sheet.projection)},
                     {"standard", core::toString(sheet.standard)},
                     {"titleBlock", {{"fields", std::move(fields)}, {"captions", std::move(captions)}}},
                     {"views", std::move(views)},
                     {"annotations", std::move(annotations)}};
        if (!sheet.titleBlock.layout.cells.empty()) {
            item["titleBlock"]["layout"] = layoutJson(sheet.titleBlock.layout);
        }
        if (!sheet.revisions.empty()) {
            json revisions = json::array();
            for (const core::Revision& revision : sheet.revisions) {
                revisions.push_back({{"letter", revision.letter}, {"description", revision.description},
                                     {"date", revision.date}, {"by", revision.by}});
            }
            item["revisions"] = std::move(revisions);
        }
        if (sheet.hatchByMaterial) {
            item["hatchByMaterial"] = true;
        }
        if (sheet.fitTable) {
            item["fitTable"] = true;
        }
        if (sheet.partsList) {
            item["partsList"] = {{"view", sheet.listView}};
        }
        if (!sheet.partsColumns.empty() || !sheet.partsSort.empty() || sheet.partsRenumber || !sheet.partsEdits.empty() ||
            !sheet.partsExtra.empty() || sheet.partsLevel != core::PartsLevel::TopLevel) {
            json columns = json::array();
            for (const core::PartsColumn& column : sheet.partsColumns) {
                columns.push_back({{"key", column.key}, {"caption", column.caption}, {"width", column.width}});
            }
            json edits = json::array();
            for (const core::PartsEdit& edit : sheet.partsEdits) {
                json one = {{"file", edit.file}, {"cells", edit.cells}};
                if (edit.hidden) one["hidden"] = true;
                edits.push_back(std::move(one));
            }
            item["partsTable"] = {{"columns", std::move(columns)}, {"sort", sheet.partsSort}, {"descending", sheet.partsDescending},
                                  {"renumber", sheet.partsRenumber}, {"edits", std::move(edits)}, {"extra", sheet.partsExtra},
                                  {"level", core::toString(sheet.partsLevel)}};
        }
        if (!sheet.tables.empty()) {
            json tables = json::array();
            for (const core::DrawingTable& table : sheet.tables) {
                tables.push_back({{"id", table.id}, {"at", {table.at.x, table.at.y}}, {"widths", table.widths}, {"cells", table.cells},
                                  {"header", table.header}, {"rowHeight", table.rowHeight}});
            }
            item["tables"] = std::move(tables);
        }
        if (sheet.lineThick > 0.0 || sheet.lineThin > 0.0 || sheet.textHeight > 0.0 || sheet.decimalSign != 0 ||
            sheet.arrowKind != 0 || sheet.frameWidth > 0.0 || sheet.captionHeight > 0.0 || sheet.titleHeight > 0.0 ||
            sheet.arrowLength > 0.0 || sheet.extensionGap > 0.0 || sheet.extensionOver > 0.0 || sheet.textGap > 0.0 ||
            sheet.textPlacement != 0) {
            item["style"] = {{"lineThick", sheet.lineThick}, {"lineThin", sheet.lineThin}, {"textHeight", sheet.textHeight},
                             {"decimalSign", sheet.decimalSign}, {"arrows", sheet.arrowKind}};
            json& style = item["style"];
            const auto put = [&](const char* key, double v) {
                if (v > 0.0) style[key] = v;
            };
            put("frame", sheet.frameWidth);
            put("captionHeight", sheet.captionHeight);
            put("titleHeight", sheet.titleHeight);
            put("arrowLength", sheet.arrowLength);
            put("extensionGap", sheet.extensionGap);
            put("extensionOver", sheet.extensionOver);
            put("textGap", sheet.textGap);
            if (sheet.textPlacement != 0) style["textPlacement"] = sheet.textPlacement;
        }
        if (sheet.format == core::SheetFormat::Custom) {
            item["size"] = json::array({sheet.customWidth, sheet.customHeight});
        }
        sheets.push_back(std::move(item));
    }
    json out = {{"sheets", std::move(sheets)}, {"nextViewId", drawing.nextViewId}, {"nextAnnotationId", drawing.nextAnnotationId}};
    if (!drawing.layers.empty()) {
        json layers = json::array();
        for (const core::DrawingLayer& layer : drawing.layers) {
            layers.push_back({{"name", layer.name}, {"colour", layer.colour}, {"width", layer.width}, {"shown", layer.shown},
                              {"printed", layer.printed}});
        }
        out["layers"] = std::move(layers);
    }
    return out;
}

core::Drawing drawingFrom(const json& root) {
    core::Drawing drawing;
    drawing.sheets.clear();
    for (const json& item : root.value("sheets", json::array())) {
        core::Sheet sheet;
        sheet.name = item.value("name", std::string("Sheet1"));
        if (const auto format = core::sheetFormatFrom(item.value("format", std::string("A3")))) {
            sheet.format = *format;
        } else {
            throw FormatError("unknown sheet format");
        }
        sheet.landscape = item.value("landscape", true);
        if (item.contains("size") && item.at("size").is_array() && item.at("size").size() == 2) {
            sheet.customWidth = item.at("size")[0].get<double>();
            sheet.customHeight = item.at("size")[1].get<double>();
        }
        if (item.contains("scale") && item.at("scale").is_array() && item.at("scale").size() == 2) {
            sheet.scaleNumerator = item.at("scale")[0].get<double>();
            sheet.scaleDenominator = item.at("scale")[1].get<double>();
            if (!(sheet.scaleNumerator > 0.0) || !(sheet.scaleDenominator > 0.0)) {
                throw FormatError("a sheet has no scale");
            }
        }
        if (const auto standard = core::standardFrom(item.value("standard", std::string("ISO")))) {
            sheet.standard = *standard;
        }
        if (const auto projection = core::projectionFrom(item.value("projection", std::string("first_angle")))) {
            sheet.projection = *projection;
        }
        if (item.contains("titleBlock")) {
            const json& block = item.at("titleBlock");
            // (Kept: iterating the items of a temporary would read freed memory.)
            const json fields = block.value("fields", json::object());
            const json captions = block.value("captions", json::object());
            for (const auto& [key, value] : fields.items()) {
                sheet.titleBlock.fields[key] = value.get<std::string>();
            }
            for (const auto& [key, value] : captions.items()) {
                sheet.titleBlock.captions[key] = value.get<std::string>();
            }
            if (block.contains("layout") && block.at("layout").is_object()) {
                sheet.titleBlock.layout = layoutFrom(block.at("layout"));
            }
        }
        for (const json& entry : item.value("views", json::array())) {
            core::DrawingView view;
            view.id = entry.at("id").get<int>();
            view.name = entry.value("name", std::string());
            view.source = entry.value("source", std::string());
            view.orientation.eye = vecFrom(entry.value("eye", json()), view.orientation.eye);
            view.orientation.right = vecFrom(entry.value("right", json()), view.orientation.right);
            if (entry.contains("position") && entry.at("position").is_array() && entry.at("position").size() == 2) {
                view.position = {entry.at("position")[0].get<double>(), entry.at("position")[1].get<double>()};
            }
            view.scale = entry.value("scale", 0.0);
            view.hiddenLines = entry.value("hiddenLines", false);
            view.tangentLines = entry.value("tangentLines", true);
            view.centreMarks = entry.value("centreMarks", true);
            view.centreLines = entry.value("centreLines", true);
            for (const json& move : entry.value("explode", json::array())) {
                core::Explode step;
                step.component = move.value("component", std::uint64_t{0});
                if (move.contains("offset") && move["offset"].is_array() && move["offset"].size() == 3) {
                    step.offset = {move["offset"][0].get<double>(), move["offset"][1].get<double>(), move["offset"][2].get<double>()};
                }
                if (step.component != 0) view.explode.push_back(step);
            }
            view.explodeLines = entry.value("explodeLines", true);
            view.pose = entry.value("pose", std::string());
            view.alternates = entry.value("alternates", std::vector<std::string>{});
            for (const json& p : entry.value("crop", json::array())) {
                if (p.is_array() && p.size() == 2) view.crop.push_back({p[0].get<double>(), p[1].get<double>()});
            }
            if (view.crop.size() < 3) view.crop.clear();
            view.centreOvershoot = entry.value("centreOvershoot", 0.0);
            for (const json& p : entry.value("hiddenCentres", json::array())) {
                if (p.is_array() && p.size() == 2) view.hiddenCentres.push_back({p[0].get<double>(), p[1].get<double>()});
            }
            for (const json& each : entry.value("hatches", json::array())) {
                core::HatchStyle style;
                style.solid = each.value("solid", -1);
                if (each.contains("angle") && each["angle"].is_number()) style.angle = each["angle"].get<double>();
                style.spacing = each.value("spacing", 0.0);
                style.pattern = each.value("pattern", std::string());
                view.hatches.push_back(style);
            }
            for (const json& cut : entry.value("brokenOuts", json::array())) {
                core::BrokenOut made;
                made.depth = cut.value("depth", 10.0);
                for (const json& p : cut.value("outline", json::array())) {
                    if (p.is_array() && p.size() == 2) made.outline.push_back({p[0].get<double>(), p[1].get<double>()});
                }
                if (made.outline.size() >= 3) view.brokenOuts.push_back(std::move(made));
            }
            view.parent = entry.value("parent", 0);
            if (const auto side = core::viewSideFrom(entry.value("side", std::string("right")))) {
                view.side = *side;
            }
            view.offset = entry.value("offset", 0.0);
            view.label = entry.value("label", std::string());
            if (entry.contains("kind")) {
                const auto kind = core::viewKindFrom(entry.value("kind", std::string()));
                if (!kind) {
                    throw FormatError("unknown kind of view");
                }
                view.kind = *kind;
            }
            const auto two = [](const json& item) {
                if (!item.is_array() || item.size() != 2) {
                    throw FormatError("a point of a view is not two numbers");
                }
                return core::Point2{item[0].get<double>(), item[1].get<double>()};
            };
            if (entry.contains("cut") && entry.at("cut").is_array() && entry.at("cut").size() == 2) {
                view.cut = {two(entry.at("cut")[0]), two(entry.at("cut")[1])};
            }
            view.flip = entry.value("flip", false);
            for (const json& p : entry.value("jogs", json::array())) {
                view.jogs.push_back(two(p));
            }
            view.half = entry.value("half", false);
            view.aligned = entry.value("aligned", false);
            view.profileOnly = entry.value("profileOnly", false);
            view.revolved = entry.value("revolved", false);
            if (entry.contains("detail")) {
                const json& detail = entry.at("detail");
                if (detail.contains("centre")) view.detailCentre = two(detail.at("centre"));
                view.detailRadius = detail.value("radius", 0.0);
            }
            view.bendTable = entry.value("bendTable", true);
            for (const json& cut : entry.value("breaks", json::array())) {
                core::DrawingView::Break gap;
                gap.alongY = cut.value("alongY", false);
                gap.from = cut.value("from", 0.0);
                gap.to = cut.value("to", 0.0);
                if (gap.to > gap.from) {
                    view.breaks.push_back(gap);
                }
            }
            view.letter = entry.value("letter", std::string());
            if ((view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Detail ||
                 view.kind == core::ViewKind::Auxiliary) && view.parent == 0) {
                throw FormatError("a section or a detail has no view it is of");
            }
            sheet.views.push_back(std::move(view));
        }
        if (item.contains("style") && item.at("style").is_object()) {
            const json& style = item.at("style");
            sheet.lineThick = std::max(0.0, style.value("lineThick", 0.0));
            sheet.lineThin = std::max(0.0, style.value("lineThin", 0.0));
            sheet.textHeight = std::max(0.0, style.value("textHeight", 0.0));
            sheet.decimalSign = std::clamp(style.value("decimalSign", 0), 0, 2);
            sheet.arrowKind = std::clamp(style.value("arrows", 0), 0, 4);
            sheet.frameWidth = std::max(0.0, style.value("frame", 0.0));
            sheet.captionHeight = std::max(0.0, style.value("captionHeight", 0.0));
            sheet.titleHeight = std::max(0.0, style.value("titleHeight", 0.0));
            sheet.arrowLength = std::max(0.0, style.value("arrowLength", 0.0));
            sheet.extensionGap = std::max(0.0, style.value("extensionGap", 0.0));
            sheet.extensionOver = std::max(0.0, style.value("extensionOver", 0.0));
            sheet.textGap = std::max(0.0, style.value("textGap", 0.0));
            sheet.textPlacement = std::clamp(style.value("textPlacement", 0), 0, 2);
        }
        for (const json& entry : item.value("revisions", json::array())) {
            if (entry.is_object()) {
                sheet.revisions.push_back({entry.value("letter", std::string()), entry.value("description", std::string()),
                                           entry.value("date", std::string()), entry.value("by", std::string())});
            }
        }
        sheet.hatchByMaterial = item.value("hatchByMaterial", false);
        sheet.fitTable = item.value("fitTable", false);
        if (item.contains("partsList") && item.at("partsList").is_object()) {
            sheet.partsList = true;
            sheet.listView = item.at("partsList").value("view", 0);
        }
        if (item.contains("partsTable") && item.at("partsTable").is_object()) {
            const json& parts = item.at("partsTable");
            for (const json& column : parts.value("columns", json::array())) {
                sheet.partsColumns.push_back({column.value("key", std::string()), column.value("caption", std::string()), column.value("width", 0.0)});
            }
            sheet.partsSort = parts.value("sort", std::string());
            sheet.partsDescending = parts.value("descending", false);
            sheet.partsRenumber = parts.value("renumber", false);
            sheet.partsLevel = core::partsLevelFrom(parts.value("level", std::string("top_level"))).value_or(core::PartsLevel::TopLevel);
            for (const json& edit : parts.value("edits", json::array())) {
                core::PartsEdit one;
                one.file = edit.value("file", std::string());
                one.cells = edit.value("cells", std::map<std::string, std::string>{});
                one.hidden = edit.value("hidden", false);
                sheet.partsEdits.push_back(std::move(one));
            }
            sheet.partsExtra = parts.value("extra", std::vector<std::map<std::string, std::string>>{});
        }
        for (const json& entry : item.value("tables", json::array())) {
            core::DrawingTable table;
            table.id = entry.value("id", 0);
            const auto at = entry.value("at", std::array<double, 2>{20.0, 20.0});
            table.at = {at[0], at[1]};
            table.widths = entry.value("widths", std::vector<double>{});
            table.cells = entry.value("cells", std::vector<std::vector<std::string>>{});
            table.header = entry.value("header", true);
            table.rowHeight = entry.value("rowHeight", 7.0);
            sheet.tables.push_back(std::move(table));
        }
        const auto pointFrom = [](const json& item) {
            if (!item.is_array() || item.size() != 2) {
                throw FormatError("a point of an annotation is not two numbers");
            }
            return core::Point2{item[0].get<double>(), item[1].get<double>()};
        };
        for (const json& entry : item.value("annotations", json::array())) {
            core::Annotation annotation;
            annotation.id = entry.at("id").get<int>();
            annotation.view = entry.at("view").get<int>();
            const auto kind = core::annotationKindFrom(entry.value("kind", std::string()));
            if (!kind) {
                throw FormatError("unknown kind of annotation");
            }
            annotation.kind = *kind;
            for (const json& point : entry.value("points", json::array())) {
                annotation.points.push_back(pointFrom(point));
            }
            if (entry.contains("place")) annotation.place = pointFrom(entry.at("place"));
            if (entry.contains("centre")) annotation.centre = pointFrom(entry.at("centre"));
            annotation.radius = entry.value("radius", 0.0);
            annotation.text = entry.value("text", std::string());
            annotation.prefix = entry.value("prefix", std::string());
            annotation.suffix = entry.value("suffix", std::string());
            annotation.tolerance = core::toleranceKindFrom(entry.value("tolerance", std::string("none")))
                                       .value_or(core::ToleranceKind::None);
            annotation.upper = entry.value("upper", 0.0);
            annotation.lower = entry.value("lower", 0.0);
            annotation.fit = entry.value("fit", std::string());
            annotation.fitDisplay = core::fitDisplayFrom(entry.value("fitDisplay", std::string("code"))).value_or(core::FitDisplay::Code);
            annotation.decimals = entry.value("decimals", -1);
            if (entry.contains("anchors") && entry["anchors"].is_array() && entry["anchors"].size() == annotation.points.size()) {
                for (const json& k : entry["anchors"]) annotation.anchors.push_back(static_cast<std::uint8_t>(std::clamp(k.get<int>(), 0, 3)));
                annotation.anchored = annotation.points;
            }
            annotation.layer = entry.value("layer", std::string());
            annotation.colour = entry.value("colour", -1);
            annotation.lineWidth = entry.value("lineWidth", 0.0);
            annotation.stack = entry.value("stack", std::vector<std::string>{});
            annotation.stackSide = std::clamp(entry.value("stackSide", 0), 0, 3);
            if (annotation.kind == core::AnnotationKind::Underlay && entry.contains("underlay") && entry["underlay"].is_object()) {
                const json& data = entry["underlay"];
                auto u = std::make_shared<core::Underlay>();
                u->source = data.value("source", std::string());
                for (const json& path : data.value("paths", json::array())) {
                    core::Underlay::Path own;
                    const json flat = path.value("p", json::array());
                    for (std::size_t k = 0; k + 1 < flat.size(); k += 2) {
                        own.points.push_back({flat[k].get<double>(), flat[k + 1].get<double>()});
                    }
                    own.closed = path.value("closed", false);
                    own.filled = path.value("filled", false);
                    own.layer = path.value("layer", std::string());
                    own.colour = path.value("colour", -1);
                    own.line = std::clamp(path.value("line", 1), 1, 4);
                    own.width = path.value("width", 0.0);
                    u->paths.push_back(std::move(own));
                }
                for (const json& text : data.value("texts", json::array())) {
                    core::Underlay::Text own;
                    const json at = text.value("at", json::array({0.0, 0.0}));
                    if (at.size() == 2) own.at = {at[0].get<double>(), at[1].get<double>()};
                    own.height = text.value("height", 2.5);
                    own.text = text.value("text", std::string());
                    own.angle = text.value("angle", 0.0);
                    own.align = text.value("align", 0);
                    own.valign = text.value("valign", 0);
                    own.layer = text.value("layer", std::string());
                    own.colour = text.value("colour", -1);
                    u->texts.push_back(std::move(own));
                }
                u->measure();
                annotation.underlay = std::move(u);
                annotation.radius = entry.value("scale", 1.0);
                annotation.upper = entry.value("rotation", 0.0);
                annotation.framed = entry.value("titleBlock", false);
            }
            if (annotation.kind == core::AnnotationKind::Sketch) {
                annotation.shape = core::sketchShapeFrom(entry.value("shape", std::string("line"))).value_or(core::SketchShape::Line);
                annotation.line = core::paperLineFrom(entry.value("line", std::string("visible"))).value_or(core::PaperLine::Visible);
                annotation.upper = entry.value("start", 0.0);
                annotation.lower = entry.value("end", 0.0);
                annotation.closed = entry.value("closed", false);
                annotation.framed = entry.value("framed", false);
            }
            if (annotation.kind == core::AnnotationKind::WeldBead) {
                annotation.upper = entry.value("width", 4.0);
                annotation.weldSection = entry.value("section", false);
                annotation.flip = entry.value("flip", false);
            }
            annotation.process = static_cast<core::SurfaceProcess>(std::clamp(entry.value("process", 1), 0, 2));
            if (const auto characteristic = core::geometricCharacteristicFrom(entry.value("characteristic", std::string()))) {
                annotation.characteristic = *characteristic;
            }
            annotation.zoneDiameter = entry.value("zone_diameter", false);
            annotation.modifier = entry.value("modifier", std::string());
            for (const json& datum : entry.value("datums", json::array())) {
                if (datum.is_string()) annotation.datums.push_back(datum.get<std::string>());
            }
            const auto weldSide = [](const json& from) {
                core::WeldSide w;
                if (!from.is_object()) return w;
                w.kind = core::weldKindFrom(from.value("kind", std::string("none"))).value_or(core::WeldKind::None);
                w.size = from.value("size", std::string());
                w.length = from.value("length", std::string());
                w.contour = core::weldContourFrom(from.value("contour", std::string("none"))).value_or(core::WeldContour::None);
                return w;
            };
            annotation.weldArrow = weldSide(entry.value("arrow_side", json()));
            annotation.weldOther = weldSide(entry.value("other_side", json()));
            annotation.allAround = entry.value("all_around", false);
            annotation.fieldWeld = entry.value("field_weld", false);
            sheet.annotations.push_back(std::move(annotation));
        }
        drawing.sheets.push_back(std::move(sheet));
    }
    if (drawing.sheets.empty()) {
        drawing.sheets.emplace_back();
    }
    int highest = 0;
    for (const core::Sheet& sheet : drawing.sheets) {
        for (const core::DrawingView& view : sheet.views) {
            if (view.id <= 0 || drawing.findView(view.id) != &view) {
                throw FormatError("two views share an id");
            }
            highest = std::max(highest, view.id);
        }
    }
    for (const core::Sheet& sheet : drawing.sheets) {
        for (const core::DrawingView& view : sheet.views) {
            // A view projected from one that is not there, or round in a ring, is not a drawing.
            int steps = 0;
            for (const core::DrawingView* at = &view; at->parent != 0; ++steps) {
                at = drawing.findView(at->parent);
                if (at == nullptr || steps > 64) {
                    throw FormatError("a view is projected from one that is not there");
                }
            }
        }
    }
    drawing.nextViewId = std::max(root.value("nextViewId", 1), highest + 1);
    int highestAnnotation = 0;
    for (const core::Sheet& sheet : drawing.sheets) {
        for (const core::Annotation& annotation : sheet.annotations) {
            if (annotation.id <= 0 || drawing.findAnnotation(annotation.id) != &annotation) {
                throw FormatError("two annotations share an id");
            }
            const core::DrawingView* view = drawing.findView(annotation.view);
            if (annotation.view == 0) {
                // On the sheet itself.
            } else if (view == nullptr || drawing.sheetOf(annotation.view) != std::optional<std::size_t>(&sheet - drawing.sheets.data())) {
                throw FormatError("an annotation is in a view that is not on its sheet");
            }
            highestAnnotation = std::max(highestAnnotation, annotation.id);
        }
    }
    drawing.nextAnnotationId = std::max(root.value("nextAnnotationId", 1), highestAnnotation + 1);
    for (const json& entry : root.value("layers", json::array())) {
        core::DrawingLayer layer;
        layer.name = entry.value("name", std::string());
        layer.colour = entry.value("colour", -1);
        layer.width = entry.value("width", 0.0);
        layer.shown = entry.value("shown", true);
        layer.printed = entry.value("printed", true);
        if (!layer.name.empty()) {
            drawing.layers.push_back(std::move(layer));
        }
    }
    return drawing;
}

const char* planeName(SketchPlane plane) {
    switch (plane) {
        case SketchPlane::Top:   return "Top";
        case SketchPlane::Right: return "Right";
        case SketchPlane::Front: break;
    }
    return "Front";
}

SketchPlane planeFrom(const std::string& name) {
    if (name == "Front") return SketchPlane::Front;
    if (name == "Top") return SketchPlane::Top;
    if (name == "Right") return SketchPlane::Right;
    throw FormatError("unknown sketch plane '" + name + "'");
}

struct ConstraintName {
    ConstraintType type;
    const char* name;
};
constexpr ConstraintName kConstraintNames[] = {
    {ConstraintType::Horizontal, "Horizontal"},       {ConstraintType::Vertical, "Vertical"},
    {ConstraintType::Length, "Length"},               {ConstraintType::Diameter, "Diameter"},
    {ConstraintType::DistanceX, "DistanceX"},         {ConstraintType::DistanceY, "DistanceY"},
    {ConstraintType::Parallel, "Parallel"},           {ConstraintType::Perpendicular, "Perpendicular"},
    {ConstraintType::Equal, "Equal"},                 {ConstraintType::EqualRadius, "EqualRadius"},
    {ConstraintType::Concentric, "Concentric"},       {ConstraintType::Tangent, "Tangent"},
    {ConstraintType::Coincident, "Coincident"},       {ConstraintType::Radius, "Radius"},
    {ConstraintType::TangentArc, "TangentArc"},       {ConstraintType::PointOnLine, "PointOnLine"},
    {ConstraintType::Distance, "Distance"},           {ConstraintType::LineDistance, "LineDistance"},
    {ConstraintType::Angle, "Angle"},                 {ConstraintType::EdgeDistance, "EdgeDistance"},
    {ConstraintType::EdgeAngle, "EdgeAngle"},
};

const char* constraintName(ConstraintType type) {
    for (const ConstraintName& entry : kConstraintNames) {
        if (entry.type == type) {
            return entry.name;
        }
    }
    return "Horizontal";
}

ConstraintType constraintFrom(const std::string& name) {
    for (const ConstraintName& entry : kConstraintNames) {
        if (name == entry.name) {
            return entry.type;
        }
    }
    throw FormatError("unknown constraint '" + name + "'");
}

const char* pointKindName(PointKind kind) {
    switch (kind) {
        case PointKind::LineStart:    return "LineStart";
        case PointKind::LineEnd:      return "LineEnd";
        case PointKind::CircleCenter: return "CircleCenter";
        case PointKind::ArcStart:     return "ArcStart";
        case PointKind::ArcEnd:       return "ArcEnd";
        case PointKind::ArcCenter:    return "ArcCenter";
        case PointKind::Fixed:        return "Fixed";
        case PointKind::Origin:       break;
    }
    return "Origin";
}

PointKind pointKindFrom(const std::string& name) {
    if (name == "Origin") return PointKind::Origin;
    if (name == "LineStart") return PointKind::LineStart;
    if (name == "LineEnd") return PointKind::LineEnd;
    if (name == "CircleCenter") return PointKind::CircleCenter;
    if (name == "ArcStart") return PointKind::ArcStart;
    if (name == "ArcEnd") return PointKind::ArcEnd;
    if (name == "ArcCenter") return PointKind::ArcCenter;
    if (name == "Fixed") return PointKind::Fixed;
    throw FormatError("unknown point kind '" + name + "'");
}

json pointRefJson(const PointRef& ref) {
    if (ref.kind == PointKind::Fixed) {
        json fixed = {{"kind", pointKindName(ref.kind)}, {"index", -1}, {"at", {ref.at.x, ref.at.y}}};
        if (ref.model.part != ctrl3d::core::ModelRef::Part::None) {
            fixed["model"] = {{"edge", ref.model.edge}, {"part", static_cast<int>(ref.model.part)}};
        }
        return fixed;
    }
    return {{"kind", pointKindName(ref.kind)}, {"index", ref.index}};
}

PointRef pointRefFrom(const json& value) {
    PointRef ref;
    ref.kind = pointKindFrom(value.at("kind").get<std::string>());
    ref.index = value.value("index", -1);
    if (ref.kind == PointKind::Fixed) {
        const json at = value.value("at", json::array());
        if (!at.is_array() || at.size() != 2) {
            throw FormatError("a fixed point needs its position");
        }
        ref.at = {at[0].get<double>(), at[1].get<double>()};
        if (value.contains("model") && value.at("model").is_object()) {
            const json& model = value.at("model");
            const int part = model.value("part", 0);
            if (part >= 1 && part <= 4) {
                ref.model.part = static_cast<ctrl3d::core::ModelRef::Part>(part);
                ref.model.edge = model.value("edge", -1);
            }
        }
    }
    return ref;
}

json sketchJson(const Sketch& sketch) {
    json lines = json::array();
    for (const SketchLine& line : sketch.lines) {
        json item = {line.a.x, line.a.y, line.b.x, line.b.y};
        if (line.construction) {
            item.push_back(1);
        }
        lines.push_back(std::move(item));
    }
    json circles = json::array();
    for (const SketchCircle& circle : sketch.circles) {
        circles.push_back({circle.center.x, circle.center.y, circle.radius});
    }
    json arcs = json::array();
    for (const SketchArc& arc : sketch.arcs) {
        arcs.push_back({arc.center.x, arc.center.y, arc.a.x, arc.a.y, arc.b.x, arc.b.y});
    }
    json constraints = json::array();
    for (const SketchConstraint& constraint : sketch.constraints) {
        json item = {{"type", constraintName(constraint.type)}};
        if (firstEntityKind(constraint.type) != EntityKind::None) {
            item["entity"] = constraint.entity;
        }
        if (secondEntityKind(constraint.type) != EntityKind::None) {
            item["entity2"] = constraint.entity2;
        }
        if (usesPoints(constraint.type)) {
            item["a"] = pointRefJson(constraint.a);
            item["b"] = pointRefJson(constraint.b);
        }
        if (constraint.isDimension()) {
            item["value"] = constraint.value;
            item["label"] = {constraint.label.x, constraint.label.y};
            if (constraint.sector != 0) {
                item["sector"] = constraint.sector;
            }
            if (constraint.driven) {
                item["driven"] = true;
            }
            if (constraint.axis.x != 0.0 || constraint.axis.y != 0.0) {
                item["axis"] = {constraint.axis.x, constraint.axis.y};
            }
        }
        constraints.push_back(std::move(item));
    }
    json result = {{"plane", planeName(sketch.plane)},
                   {"offset", sketch.offset},
                   {"flipped", sketch.flipped},
                   {"lines", std::move(lines)},
                   {"circles", std::move(circles)},
                   {"arcs", std::move(arcs)},
                   {"constraints", std::move(constraints)}};
    if (sketch.supportFace >= 0) {
        result["supportFace"] = sketch.supportFace;
    }
    if (sketch.frame) {
        result["frame"] = {{"origin", sketch.frame->origin},
                           {"x", sketch.frame->x},
                           {"y", sketch.frame->y}};
    }
    return result;
}

Sketch sketchFrom(const json& value) {
    Sketch sketch;
    sketch.plane = planeFrom(value.at("plane").get<std::string>());
    sketch.offset = value.value("offset", 0.0);
    sketch.flipped = value.value("flipped", false);
    sketch.supportFace = value.value("supportFace", -1);
    if (value.contains("frame")) {
        const json& frame = value.at("frame");
        sketch.frame = core::makeFrame(frame.at("origin").get<std::array<double, 3>>(),
                                       frame.at("x").get<std::array<double, 3>>(),
                                       frame.at("y").get<std::array<double, 3>>());
        if (!sketch.frame) {
            throw FormatError("the axes of a sketch plane do not span a plane");
        }
    }
    for (const json& line : value.value("lines", json::array())) {
        // Four numbers, and a fifth that is 1 for a construction line.
        if (!line.is_array() || (line.size() != 4 && line.size() != 5)) {
            throw FormatError("a sketch line needs four numbers");
        }
        sketch.lines.push_back({{line[0].get<double>(), line[1].get<double>()},
                                {line[2].get<double>(), line[3].get<double>()},
                                line.size() == 5 && line[4].get<double>() != 0.0});
    }
    for (const json& circle : value.value("circles", json::array())) {
        if (!circle.is_array() || circle.size() != 3) {
            throw FormatError("a sketch circle needs three numbers");
        }
        sketch.circles.push_back({{circle[0].get<double>(), circle[1].get<double>()},
                                  circle[2].get<double>()});
    }
    for (const json& arc : value.value("arcs", json::array())) {
        if (!arc.is_array() || arc.size() != 6) {
            throw FormatError("a sketch arc needs six numbers");
        }
        sketch.arcs.push_back({{arc[0].get<double>(), arc[1].get<double>()},
                               {arc[2].get<double>(), arc[3].get<double>()},
                               {arc[4].get<double>(), arc[5].get<double>()}});
    }
    const int lineCount = static_cast<int>(sketch.lines.size());
    const int circleCount = static_cast<int>(sketch.circles.size());
    const int arcCount = static_cast<int>(sketch.arcs.size());
    const auto checkPoint = [&](const PointRef& ref) {
        const bool onArc = ref.kind == PointKind::ArcStart || ref.kind == PointKind::ArcEnd ||
                           ref.kind == PointKind::ArcCenter;
        const int count = onArc ? arcCount
                          : ref.kind == PointKind::CircleCenter ? circleCount : lineCount;
        if (ref.kind != PointKind::Origin && ref.kind != PointKind::Fixed &&
            (ref.index < 0 || ref.index >= count)) {
            throw FormatError("a dimension refers to a point that does not exist");
        }
    };
    for (const json& item : value.value("constraints", json::array())) {
        SketchConstraint constraint;
        constraint.type = constraintFrom(item.at("type").get<std::string>());
        constraint.entity = item.value("entity", -1);
        constraint.entity2 = item.value("entity2", -1);
        if (item.contains("a")) {
            constraint.a = pointRefFrom(item.at("a"));
        }
        if (item.contains("b")) {
            constraint.b = pointRefFrom(item.at("b"));
        }
        const auto checkEntity = [&](EntityKind kind, int index) {
            const int count = kind == EntityKind::Line ? lineCount
                              : kind == EntityKind::Arc ? arcCount : circleCount;
            if (kind != EntityKind::None && (index < 0 || index >= count)) {
                throw FormatError("a constraint refers to an entity that does not exist");
            }
        };
        checkEntity(firstEntityKind(constraint.type), constraint.entity);
        checkEntity(secondEntityKind(constraint.type), constraint.entity2);
        if (usesPoints(constraint.type)) {
            checkPoint(constraint.a);
            checkPoint(constraint.b);
        }
        if (constraint.isDimension()) {
            constraint.value = item.at("value").get<double>();
            const json label = item.value("label", json::array({0.0, 0.0}));
            if (label.is_array() && label.size() == 2) {
                constraint.label = {label[0].get<double>(), label[1].get<double>()};
            }
            constraint.sector = item.value("sector", 0) & 3;
            constraint.driven = item.value("driven", false);
            const json axis = item.value("axis", json::array({0.0, 0.0}));
            if (axis.is_array() && axis.size() == 2) {
                constraint.axis = {axis[0].get<double>(), axis[1].get<double>()};
            }
        }
        sketch.constraints.push_back(constraint);
    }
    return sketch;
}

json featureJson(const Feature& feature) {
    json item = {{"id", feature.id},
                 {"type", std::string(toString(feature.type))},
                 {"name", feature.name}};
    if (feature.suppressed) {
        item["suppressed"] = true;
    }
    if (!feature.params.empty()) {
        json params = json::object();
        for (const auto& [key, value] : feature.params) {
            params[key] = value;
        }
        item["params"] = std::move(params);
    }
    if (feature.sketch) {
        item["sketch"] = sketchJson(*feature.sketch);
    }
    if (!feature.edges.empty()) {
        item["edges"] = feature.edges;
    }
    if (!feature.faces.empty()) {
        item["faces"] = feature.faces;
    }
    if (!feature.sketches.empty()) {
        item["sketches"] = feature.sketches;
    }
    if (!feature.sources.empty()) {
        item["sources"] = feature.sources;
    }
    if (!feature.path.empty()) {
        item["path"] = feature.path;
    }
    return item;
}

Feature featureFrom(const json& item) {
    Feature feature;
    feature.id = item.at("id").get<FeatureId>();
    const std::string typeName = item.at("type").get<std::string>();
    const auto type = featureTypeFromString(typeName);
    if (!type) {
        throw FormatError("unknown feature type '" + typeName + "'");
    }
    feature.type = *type;
    feature.name = item.at("name").get<std::string>();
    if (feature.name.empty()) {
        throw FormatError("a feature has no name");
    }
    feature.suppressed = item.value("suppressed", false);
    if (item.contains("params")) {
        for (const auto& [key, value] : item.at("params").items()) {
            feature.params[key] = value.get<double>();
        }
    }
    if (item.contains("sketch")) {
        feature.sketch = sketchFrom(item.at("sketch"));
    } else if (feature.type == FeatureType::Sketch) {
        feature.sketch = Sketch{};
    }
    if (item.contains("edges")) {
        feature.edges = item.at("edges").get<std::vector<int>>();
    }
    if (item.contains("faces")) {
        feature.faces = item.at("faces").get<std::vector<int>>();
    }
    if (item.contains("sketches")) {
        feature.sketches = item.at("sketches").get<std::vector<FeatureId>>();
    }
    if (item.contains("sources")) {
        feature.sources = item.at("sources").get<std::vector<FeatureId>>();
    }
    feature.path = item.value("path", std::string());
    return feature;
}

// A UTF-8 path as a filesystem path, on every platform.
std::filesystem::path pathOf(const std::string& utf8) {
    return std::filesystem::path(std::u8string(utf8.begin(), utf8.end()));
}

}  // namespace

std::string toJson(const Document& document) {
    json features = json::array();
    const auto& all = document.features();
    // The origin and the base planes are the same in every part; only what
    // the user added is stored.
    const std::size_t base =
        document.type() == DocumentType::Drawing ? 0 : Document::kBaseFeatureCount;
    for (std::size_t i = base; i < all.size(); ++i) {
        features.push_back(featureJson(all[i]));
    }
    json root = {{"format", "ctrl3d"},
                 {"version", kFormatVersion},
                 {"type", document.type() == DocumentType::Assembly   ? "Assembly"
                          : document.type() == DocumentType::Drawing ? "Drawing"
                                                                     : "Part"},
                 {"name", document.name()},
                 {"units", "mm"},
                 {"rollback", document.rollback()},
                 {"features", std::move(features)}};
    if (document.type() == DocumentType::Assembly) {
        json components = json::array();
        for (const core::Component& component : document.components()) {
            json item = {{"id", component.id},
                         {"name", component.name},
                         {"path", component.path},
                         {"placement", component.placement.m}};
            if (component.color != 0) {
                item["color"] = component.color & 0xFFFFFFu;
            }
            if (component.fixed) {
                item["fixed"] = true;
            }
            if (component.hidden) {
                item["hidden"] = true;
            }
            components.push_back(std::move(item));
        }
        root["components"] = std::move(components);
        json mates = json::array();
        const auto anchorJson = [](const core::MateAnchor& anchor) {
            json value = {{"component", anchor.component},
                          {"kind", core::toString(anchor.kind)},
                          {"point", anchor.point},
                          {"direction", anchor.direction}};
            if (anchor.radius > 0.0) {
                value["radius"] = anchor.radius;
            }
            return value;
        };
        for (const core::Mate& mate : document.mates()) {
            json item = {{"id", mate.id},
                         {"name", mate.name},
                         {"type", core::toString(mate.type)},
                         {"a", anchorJson(mate.a)},
                         {"b", anchorJson(mate.b)}};
            if (mate.type == core::Mate::Type::Distance) {
                item["distance"] = mate.distance;
            }
            if (mate.type == core::Mate::Type::Angle) {
                item["angle"] = mate.angle;
            }
            if (mate.aligned) {
                item["aligned"] = true;
            }
            if (mate.suppressed) {
                item["suppressed"] = true;
            }
            mates.push_back(std::move(item));
        }
        if (!mates.empty()) {
            root["mates"] = std::move(mates);
        }
        json joints = json::array();
        for (const core::Joint& joint : document.joints()) {
            json item = json::object();
            item["id"] = joint.id;
            item["name"] = joint.name;
            item["type"] = core::toString(joint.type);
            item["base"] = joint.base;
            item["moving"] = joint.moving;
            item["point"] = joint.point;
            item["direction"] = joint.direction;
            item["rest"] = joint.rest.m;
            item["value"] = joint.value;
            item["low"] = joint.low;
            item["high"] = joint.high;
            if (joint.speed > 0.0) {
                item["speed"] = joint.speed;
            }
            if (joint.driver != 0) {
                item["driver"] = joint.driver;
                item["ratio"] = joint.ratio;
                item["offset"] = joint.offset;
            }
            joints.push_back(std::move(item));
        }
        if (!joints.empty()) {
            root["joints"] = std::move(joints);
        }
        json poses = json::array();
        for (const core::Pose& pose : document.poses()) {
            json values = json::array();
            for (const auto& [id, value] : pose.values) {
                values.push_back({{"joint", id}, {"value", value}});
            }
            json item = {{"id", pose.id}, {"name", pose.name}, {"seconds", pose.seconds}, {"values", std::move(values)}};
            if (pose.hold > 0.0) {
                item["hold"] = pose.hold;
            }
            if (pose.arrive != core::Pose::Arrive::Stop) {
                item["arrive"] = core::toString(pose.arrive);
            }
            if (pose.straight) {
                item["straight"] = true;
            }
            if (pose.tip != 0) {
                item["tip"] = pose.tip;
                item["tool"] = pose.tool.m;
            }
            poses.push_back(std::move(item));
        }
        if (!poses.empty()) {
            root["poses"] = std::move(poses);
        }
    }
    const core::Appearance& appearance = document.appearance();
    if (!appearance.material.empty() || appearance.color != 0 || appearance.wholeInSections || appearance.opacity < 100) {
        json look = json::object();
        if (appearance.wholeInSections) {
            look["whole_in_sections"] = true;
        }
        if (appearance.opacity < 100) {
            look["opacity"] = appearance.opacity;
        }
        if (!appearance.material.empty()) {
            look["material"] = appearance.material;
        }
        if (appearance.color != 0) {
            look["color"] = appearance.color & 0xFFFFFFu;
        }
        root["appearance"] = std::move(look);
    }
    if (!document.properties().empty()) {
        root["properties"] = document.properties();
    }
    if (!document.faceColors().empty()) {
        json colors = json::array();
        for (const auto& [face, color] : document.faceColors()) {
            colors.push_back({face, color & 0xFFFFFFu});
        }
        root["faceColors"] = std::move(colors);
    }
    if (document.type() == DocumentType::Drawing) {
        root["drawing"] = drawingJson(document.drawing());
    }
    return root.dump(2) + "\n";
}

std::string titleLayoutToJson(const core::TitleLayout& layout) {
    json root = layoutJson(layout);
    root["format"] = "ctrl3d-title-block";
    return root.dump(1) + "\n";
}

bool titleLayoutFromJson(const std::string& text, core::TitleLayout& layout, std::string& error) {
    try {
        const json root = json::parse(text);
        if (!root.is_object() || !root.contains("cells")) {
            throw FormatError("this is not a title block");
        }
        layout = layoutFrom(root);
        return true;
    } catch (const FormatError& failure) {
        error = failure.what();
    } catch (const json::exception& failure) {
        error = std::string("broken file: ") + failure.what();
    }
    return false;
}

bool fromJson(const std::string& text, Document& document, std::string& error) {
    try {
        const json root = json::parse(text);
        if (!root.is_object() || root.value("format", "") != "ctrl3d") {
            throw FormatError("this is not a ctrl3CAD file");
        }
        const int version = root.value("version", 0);
        if (version < 1 || version > kFormatVersion) {
            throw FormatError("the file was made by a newer version of ctrl3CAD (format " +
                              std::to_string(version) + ")");
        }
        const std::string type = root.value("type", "Part");
        if (type != "Part" && type != "Assembly" && type != "Drawing") {
            throw FormatError("this kind of document is not supported");
        }
        const bool isAssembly = type == "Assembly";
        if (type == "Drawing") {
            Document drawing(DocumentType::Drawing, root.value("name", std::string("Drawing1")));
            drawing.setDrawing(drawingFrom(root.value("drawing", json::object())));
            drawing.markSaved();
            document = std::move(drawing);
            return true;
        }

        std::vector<Feature> features;
        for (const json& item : root.value("features", json::array())) {
            features.push_back(featureFrom(item));
        }
        Document loaded(isAssembly ? DocumentType::Assembly : DocumentType::Part,
                        root.value("name", std::string(isAssembly ? "Assembly1" : "Part1")));
        if (!loaded.restore(std::move(features))) {
            throw FormatError("two features share an id");
        }
        if (root.contains("rollback")) {
            loaded.setRollback(root.at("rollback").get<std::size_t>());
        }
        if (isAssembly) {
            std::vector<core::Component> components;
            for (const json& item : root.value("components", json::array())) {
                core::Component component;
                component.id = item.at("id").get<core::ComponentId>();
                component.name = item.value("name", std::string());
                component.path = item.at("path").get<std::string>();
                const json placement = item.value("placement", json::array());
                if (!placement.is_array() || placement.size() != 12) {
                    throw FormatError("a component placement needs twelve numbers");
                }
                for (std::size_t i = 0; i < 12; ++i) {
                    component.placement.m[i] = placement[i].get<double>();
                }
                if (item.contains("color")) {
                    component.color =
                        0xFF000000u | (item.at("color").get<std::uint32_t>() & 0xFFFFFFu);
                }
                component.fixed = item.value("fixed", false);
                component.hidden = item.value("hidden", false);
                components.push_back(std::move(component));
            }
            std::vector<core::Mate> mates;
            const auto anchorFrom = [](const json& value) {
                core::MateAnchor anchor;
                anchor.component = value.at("component").get<core::ComponentId>();
                const std::string held = value.value("kind", std::string("Plane"));
                if (!core::anchorKindFromString(held, anchor.kind)) {
                    throw FormatError("a mate holds on to something this version does not know: '" + held + "'");
                }
                const json point = value.value("point", json::array());
                const json direction = value.value("direction", json::array());
                if (!point.is_array() || point.size() != 3 || !direction.is_array() ||
                    direction.size() != 3) {
                    throw FormatError("a mate needs a point and a direction on each side");
                }
                for (std::size_t i = 0; i < 3; ++i) {
                    anchor.point[i] = point[i].get<double>();
                    anchor.direction[i] = direction[i].get<double>();
                }
                anchor.radius = value.value("radius", 0.0);
                return anchor;
            };
            for (const json& item : root.value("mates", json::array())) {
                core::Mate mate;
                mate.id = item.at("id").get<core::MateId>();
                mate.name = item.value("name", std::string());
                const std::string kind = item.value("type", std::string("Coincident"));
                if (!core::mateTypeFromString(kind, mate.type)) {
                    throw FormatError("unknown mate type '" + kind + "'");
                }
                mate.angle = item.value("angle", 0.0);
                mate.a = anchorFrom(item.at("a"));
                mate.b = anchorFrom(item.at("b"));
                mate.distance = item.value("distance", 0.0);
                mate.aligned = item.value("aligned", false);
                mate.suppressed = item.value("suppressed", false);
                if (mate.id == 0) {
                    throw FormatError("a mate has no id");
                }
                mates.push_back(std::move(mate));
            }
            if (!loaded.setAssembly(std::move(components), std::move(mates))) {
                throw FormatError("two components or two mates share an id");
            }
            std::vector<core::Joint> joints;
            for (const json& item : root.value("joints", json::array())) {
                core::Joint joint;
                joint.id = item.at("id").get<core::JointId>();
                joint.name = item.value("name", std::string());
                const std::string kind = item.value("type", std::string("Revolute"));
                if (!core::jointTypeFromString(kind, joint.type)) {
                    throw FormatError("unknown joint type '" + kind + "'");
                }
                joint.base = item.at("base").get<core::ComponentId>();
                joint.moving = item.at("moving").get<core::ComponentId>();
                joint.point = item.at("point").get<std::array<double, 3>>();
                joint.direction = item.at("direction").get<std::array<double, 3>>();
                joint.rest.m = item.at("rest").get<std::array<double, 12>>();
                joint.value = item.value("value", 0.0);
                joint.low = item.value("low", -180.0);
                joint.high = item.value("high", 180.0);
                joint.speed = item.value("speed", 0.0);
                joint.driver = item.value("driver", core::JointId{0});
                joint.ratio = item.value("ratio", 1.0);
                joint.offset = item.value("offset", 0.0);
                joints.push_back(std::move(joint));
            }
            if (!loaded.setJoints(std::move(joints))) {
                throw FormatError("two joints share an id or move the same component");
            }
            std::vector<core::Pose> poses;
            for (const json& item : root.value("poses", json::array())) {
                core::Pose pose;
                pose.id = item.at("id").get<core::PoseId>();
                pose.name = item.value("name", std::string());
                pose.seconds = item.value("seconds", 1.0);
                pose.hold = item.value("hold", 0.0);
                if (!core::arriveFromString(item.value("arrive", std::string("stop")), pose.arrive)) {
                    pose.arrive = core::Pose::Arrive::Stop;
                }
                pose.straight = item.value("straight", false);
                pose.tip = item.value("tip", core::ComponentId{0});
                if (item.contains("tool")) {
                    pose.tool.m = item.at("tool").get<std::array<double, 12>>();
                }
                for (const json& value : item.value("values", json::array())) {
                    pose.values.emplace_back(value.at("joint").get<core::JointId>(), value.at("value").get<double>());
                }
                poses.push_back(std::move(pose));
            }
            if (!loaded.setPoses(std::move(poses))) {
                throw FormatError("two poses share an id");
            }
        }
        if (root.contains("appearance") && root.at("appearance").is_object()) {
            const json& look = root.at("appearance");
            core::Appearance appearance;
            appearance.material = look.value("material", std::string());
            if (core::findMaterial(appearance.material) == nullptr) {
                appearance.material.clear();  // a material this version does not know
            }
            if (look.contains("color")) {
                appearance.color = 0xFF000000u | (look.at("color").get<std::uint32_t>() & 0xFFFFFFu);
            }
            appearance.wholeInSections = look.value("whole_in_sections", false);
            appearance.opacity = std::clamp(look.value("opacity", 100), 5, 100);
            loaded.setAppearance(std::move(appearance));
        }
        if (root.contains("properties") && root.at("properties").is_object()) {
            std::map<std::string, std::string> properties;
            for (const auto& [key, value] : root.at("properties").items()) {
                if (value.is_string()) {
                    properties[key] = value.get<std::string>();
                }
            }
            loaded.setProperties(std::move(properties));
        }
        if (root.contains("faceColors") && root.at("faceColors").is_array()) {
            std::map<int, std::uint32_t> colors;
            for (const json& entry : root.at("faceColors")) {
                if (entry.is_array() && entry.size() == 2 && entry[0].is_number_integer() && entry[1].is_number_integer()) {
                    colors[entry[0].get<int>()] = 0xFF000000u | (entry[1].get<std::uint32_t>() & 0xFFFFFFu);
                }
            }
            loaded.setFaceColors(std::move(colors));
        }
        loaded.markSaved();
        document = std::move(loaded);
        return true;
    } catch (const FormatError& failure) {
        error = failure.what();
    } catch (const json::exception& failure) {
        error = std::string("the file is damaged: ") + failure.what();
    }
    return false;
}

namespace {

// Component paths are absolute in memory and relative to the assembly file
// on disk, so an assembly can be moved together with its parts.
std::string utf8Of(const std::filesystem::path& path) {
    const std::u8string text = path.generic_u8string();
    return std::string(text.begin(), text.end());
}

// Also the files of Import features in parts.
Document withComponentPaths(const Document& document, const std::string& filePath, bool toRelative) {
    Document copy = document;
    std::error_code ignored;
    const std::filesystem::path folder =
        std::filesystem::absolute(pathOf(filePath), ignored).parent_path();
    const auto convert = [&](std::string& path) {
        if (path.empty()) {
            return;
        }
        const std::filesystem::path original = pathOf(path);
        if (toRelative) {
            if (original.is_absolute()) {
                std::error_code failed;
                const std::filesystem::path relative = std::filesystem::relative(original, folder, failed);
                if (!failed && !relative.empty()) {
                    path = utf8Of(relative);
                }
            }
        } else if (original.is_relative()) {
            path = utf8Of((folder / original).lexically_normal());
        }
    };

    if (copy.type() == DocumentType::Drawing) {
        core::Drawing drawing = copy.drawing();
        for (core::Sheet& sheet : drawing.sheets) {
            for (core::DrawingView& view : sheet.views) {
                convert(view.source);
            }
        }
        const bool modified = copy.modified();
        copy.setDrawing(std::move(drawing));
        if (!modified) {
            copy.markSaved();
        }
        return copy;
    }
    if (copy.type() == DocumentType::Assembly) {
        std::vector<core::Component> components = copy.components();
        for (core::Component& component : components) {
            convert(component.path);
        }
        copy.restoreComponents(std::move(components));
        return copy;
    }
    bool anyImport = false;
    for (const Feature& feature : copy.features()) {
        anyImport = anyImport || (feature.type == FeatureType::Import && !feature.path.empty());
    }
    if (anyImport) {
        const std::size_t rollback = copy.rollback();
        std::vector<Feature> features(copy.features().begin() +
                                          static_cast<std::ptrdiff_t>(Document::kBaseFeatureCount),
                                      copy.features().end());
        for (Feature& feature : features) {
            if (feature.type == FeatureType::Import) {
                convert(feature.path);
            }
        }
        if (copy.restore(std::move(features))) {
            copy.setRollback(rollback);
        } else {
            copy = document;
        }
    }
    return copy;
}

}  // namespace

bool save(const Document& document, const std::string& path, std::string& error) {
    std::ofstream file(pathOf(path), std::ios::binary | std::ios::trunc);
    if (!file) {
        error = "the file could not be opened for writing";
        return false;
    }
    file << toJson(withComponentPaths(document, path, true));
    file.close();
    if (!file) {
        error = "writing the file failed";
        return false;
    }
    return true;
}

bool load(const std::string& path, Document& document, std::string& error) {
    std::ifstream file(pathOf(path), std::ios::binary);
    if (!file) {
        error = "the file could not be opened";
        return false;
    }
    std::ostringstream text;
    text << file.rdbuf();
    if (!fromJson(text.str(), document, error)) {
        return false;
    }
    document = withComponentPaths(document, path, false);
    document.markSaved();
    return true;
}

}  // namespace ctrl3d::io
