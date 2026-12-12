#include "ctrl3d/geom/Nesting.h"

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {
namespace {

using Item = DrawingItem;
using Pen = DrawingItem::Pen;
constexpr double kPi = 3.14159265358979323846;

void loopItems(std::vector<Item>& items, const core::Loop& loop, Pen pen, const std::string& layer) {
    if (loop.isCircle) {
        Item circle;
        circle.kind = Item::Kind::Circle;
        circle.pen = pen;
        circle.centre = {loop.center.x, loop.center.y};
        circle.radius = loop.radius;
        circle.from = 0.0;
        circle.to = 2.0 * kPi;
        circle.layer = layer;
        items.push_back(circle);
        return;
    }
    Item polyline;
    polyline.kind = Item::Kind::Polyline;
    polyline.pen = pen;
    polyline.layer = layer;
    for (const core::Point2& p : core::outline(loop, 0.05)) {
        polyline.points.push_back({p.x, p.y});
    }
    if (!polyline.points.empty()) {
        polyline.points.push_back(polyline.points.front());
    }
    items.push_back(std::move(polyline));
}

}  // namespace

NestSource nestSourceOf(Kernel& kernel, const core::Document& document, const std::string& name) {
    NestSource source;
    source.part.name = name;
    std::string error;
    const auto sheet = flatSheetOf(kernel, document, &error);
    if (!sheet || sheet->drawing.outlines.empty()) {
        source.error = error.empty() ? "the part is not a sheet that can be laid flat" : error;
        return source;
    }
    if (sheet->drawing.overlapping) {
        source.error = "its flat sheet overlaps itself: it cannot be cut from one piece";
        return source;
    }
    source.part.drawing = sheet->drawing;
    for (const core::Feature& feature : document.features()) {
        const auto found = feature.params.find(kParamThickness);
        if (found != feature.params.end() && found->second > 0.0) {
            source.thickness = found->second;
            break;
        }
    }
    if (const core::Material* material = core::findMaterial(document.appearance().material)) {
        source.material = material->name;
    }
    return source;
}

SheetPicture nestedSheetPicture(const std::vector<core::NestPart>& parts, const core::NestResult& result,
                                std::size_t sheetIndex, const std::vector<core::NestStock>& stock, const std::string& caption) {
    SheetPicture picture;
    if (sheetIndex >= result.sheets.size()) {
        return picture;
    }
    const core::NestedSheet& sheet = result.sheets[sheetIndex];
    const core::NestStock& kind = stock[sheet.stock];
    // The paper: the sheet with room round it for the line under it.
    const double room = std::max(10.0, std::min(kind.width, kind.height) * 0.04);
    picture.width = kind.width + 2.0 * room;
    picture.height = kind.height + 3.0 * room;
    picture.style = core::styleOf(core::DrawingStandard::ISO);
    // Line widths that still show on a sheet three metres long printed small.
    const double thick = std::max(0.5, kind.width / 1000.0);
    picture.style.visible = thick;
    picture.style.thin = thick / 2.0;
    picture.style.frame = thick * 1.4;
    picture.style.centreDash = {thick * 24.0, thick * 3.0, thick * 2.0, thick * 3.0};
    const double ox = room, oy = 2.0 * room;
    std::vector<Item>& items = picture.items;
    Item outline;
    outline.kind = Item::Kind::Polyline;
    outline.pen = Pen::Frame;
    outline.layer = "SHEET";
    outline.points = {{ox, oy}, {ox + kind.width, oy}, {ox + kind.width, oy + kind.height}, {ox, oy + kind.height}, {ox, oy}};
    items.push_back(outline);
    // What is left: a thin line where the used length ends.
    if (sheet.usedLength < kind.width - 1.0) {
        Item rest;
        rest.kind = Item::Kind::Line;
        rest.pen = Pen::Hidden;
        rest.layer = "SHEET";
        rest.points = {{ox + sheet.usedLength, oy}, {ox + sheet.usedLength, oy + kind.height}};
        items.push_back(rest);
    }
    for (const core::NestPlacement& placement : sheet.placements) {
        core::FlatDrawing placed = core::placedDrawing(parts[placement.part], placement);
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (core::Loop& loop : placed.outlines) {
            // Onto the paper.
            core::NestPlacement shift;
            shift.x = ox;
            shift.y = oy;
            core::NestPart moved;
            moved.drawing.outlines = {loop};
            loop = core::placedDrawing(moved, shift).outlines.front();
            loopItems(items, loop, Pen::Visible, "CUT");
            for (const core::Point2& p : core::outline(loop, 0.3)) {
                x0 = std::min(x0, p.x);
                y0 = std::min(y0, p.y);
                x1 = std::max(x1, p.x);
                y1 = std::max(y1, p.y);
            }
        }
        for (const auto& bend : placed.bendLines) {
            Item line;
            line.kind = Item::Kind::Line;
            line.pen = Pen::Centre;
            line.layer = "BEND";
            line.points = {{bend[0].x + ox, bend[0].y + oy}, {bend[1].x + ox, bend[1].y + oy}};
            items.push_back(line);
        }
        const std::string& name = parts[placement.part].name;
        if (!name.empty() && x1 > x0) {
            Item label;
            label.kind = Item::Kind::Text;
            label.pen = Pen::Text;
            label.layer = "LABEL";
            label.points = {{(x0 + x1) / 2.0, (y0 + y1) / 2.0}};
            label.text = name;
            label.height = std::clamp(std::min(x1 - x0, y1 - y0) / 6.0, 2.0, room * 0.6);
            // Not wider than the part.
            label.height = std::min(label.height, (x1 - x0) / (0.75 * std::max<std::size_t>(name.size(), 1)));
            label.align = 1;
            label.valign = 1;
            items.push_back(label);
        }
    }
    Item words;
    words.kind = Item::Kind::Text;
    words.pen = Pen::Text;
    words.layer = "TEXT";
    words.points = {{ox, room}};
    words.text = caption;
    words.height = room * 0.45;
    words.valign = 1;
    items.push_back(words);
    return picture;
}

}  // namespace ctrl3d::geom
