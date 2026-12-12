#include "ctrl3d/geom/DrawingModel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <sstream>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {
namespace {

using Item = DrawingItem;
using Pen = DrawingItem::Pen;
constexpr double kPi = 3.14159265358979323846;

std::string lower(std::string text) {
    for (char& c : text) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return text;
}

std::string extensionOf(const std::string& path) {
    const auto dot = path.find_last_of('.');
    return dot == std::string::npos ? std::string() : lower(path.substr(dot + 1));
}

long long stampOf(const std::string& path) {
    std::error_code failed;
    const auto u8 = std::u8string(path.begin(), path.end());
    const auto time = std::filesystem::last_write_time(std::filesystem::path(u8), failed);
    if (failed) {
        return -2;
    }
    return static_cast<long long>(time.time_since_epoch().count());
}

std::string keyOf(const std::string& source, const core::ViewOrientation& orientation) {
    std::ostringstream key;
    key.precision(9);
    key << source << '|' << orientation.eye[0] << ',' << orientation.eye[1] << ',' << orientation.eye[2] << '|'
        << orientation.right[0] << ',' << orientation.right[1] << ',' << orientation.right[2];
    return key.str();
}

Item line_(double x0, double y0, double x1, double y1) {
    Item item;
    item.kind = Item::Kind::Line;
    item.pen = Pen::Thin;
    item.points = {{x0, y0}, {x1, y1}};
    item.layer = "PARTS";
    return item;
}

Item line(double x0, double y0, double x1, double y1, Pen pen, core::ViewId view = 0) {
    Item item;
    item.kind = Item::Kind::Line;
    item.pen = pen;
    item.points = {{x0, y0}, {x1, y1}};
    item.view = view;
    return item;
}

Item text(double x, double y, std::string words, double height, int align = 0, int valign = 0, double angle = 0.0) {
    Item item;
    item.kind = Item::Kind::Text;
    item.pen = Pen::Text;
    item.points = {{x, y}};
    item.text = std::move(words);
    item.height = height;
    item.align = align;
    item.valign = valign;
    item.angle = angle;
    item.layer = "TEXT";
    return item;
}

void rectangle(std::vector<Item>& items, double x0, double y0, double x1, double y1, Pen pen, const std::string& layer) {
    Item item;
    item.kind = Item::Kind::Polyline;
    item.pen = pen;
    item.points = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}, {x0, y0}};
    item.layer = layer;
    items.push_back(std::move(item));
}

std::string massText(double kg) {
    char text[32];
    if (kg >= 100.0) {
        std::snprintf(text, sizeof text, "%.1f kg", kg);
    } else if (kg >= 1.0) {
        std::snprintf(text, sizeof text, "%.2f kg", kg);
    } else {
        std::snprintf(text, sizeof text, "%.3f kg", kg);
    }
    return text;
}

// The letters of the zones down the frame: no I and no O, which look like 1 and 0.
std::string zoneLetter(int index) {
    static const char* letters = "ABCDEFGHJKLMNPQRSTUVWXYZ";
    std::string out;
    if (index >= 24) {
        out += letters[index / 24 - 1];
    }
    out += letters[index % 24];
    return out;
}

}  // namespace

const std::map<std::string, std::string>& titleBlockCaptions() {
    static const std::map<std::string, std::string> captions = {
        {"title", "Title"},          {"number", "Drawing number"}, {"material", "Material"},
        {"mass", "Mass"},            {"scale", "Scale"},           {"format", "Format"},
        {"drawnBy", "Drawn by"},     {"checkedBy", "Checked by"},  {"approvedBy", "Approved by"},
        {"date", "Date"},            {"company", "Company"},       {"revision", "Rev."},
        {"sheet", "Sheet"},          {"projection", "Projection"}, {"tolerance", "General tolerances"},
        {"surface", "Surface"},
        // The parts list.
        {"item", "Item"},            {"quantity", "Qty"},          {"partName", "Name"},
        {"file", "Drawing number / file"},
    };
    return captions;
}

DrawingBuilder::DrawingBuilder(Kernel& kernel, DocumentLoader loader) : m_kernel(kernel), m_loader(std::move(loader)) {}

void DrawingBuilder::clear() {
    m_models.clear();
    m_projections.clear();
}

const DrawingBuilder::Model& DrawingBuilder::model(const std::string& source) {
    const long long stamp = stampOf(source);
    auto found = m_models.find(source);
    if (found != m_models.end() && found->second.stamp == stamp) {
        return found->second;
    }
    // Read again: its projections are stale too.
    for (auto at = m_projections.begin(); at != m_projections.end();) {
        at = at->first.rfind(source + "|", 0) == 0 ? m_projections.erase(at) : std::next(at);
    }
    Model made;
    made.stamp = stamp;
    if (source.empty()) {
        made.error = "the view shows no model";
    } else if (stamp == -2) {
        made.error = "the model file is not there: " + source;
    } else {
        const std::string extension = extensionOf(source);
        if (extension == "step" || extension == "stp") {
            made.shape = m_kernel.importStep(source);
        } else if (extension == "brep" || extension == "brp") {
            made.shape = m_kernel.importBrep(source);
        } else {
            core::Document document;
            std::string error;
            if (!m_loader || !m_loader(source, document, error)) {
                made.error = error.empty() ? "the model file could not be read" : error;
            } else if (document.type() == core::DocumentType::Assembly) {
                std::vector<std::string> errors;
                AssemblyBuilder assembly(m_kernel, m_loader);
                made.shape = assembly.solids(document, errors);
                // Its parts list: one line for each file, counted.
                for (const core::Component& component : document.components()) {
                    auto row = std::find_if(made.parts.begin(), made.parts.end(),
                                            [&](const PartsRow& each) { return each.file == component.path; });
                    if (row != made.parts.end()) {
                        ++row->quantity;
                        continue;
                    }
                    PartsRow added;
                    added.item = static_cast<int>(made.parts.size()) + 1;
                    added.file = component.path;
                    added.quantity = 1;
                    const std::filesystem::path path(std::u8string(component.path.begin(), component.path.end()));
                    const std::u8string stem = path.stem().u8string();
                    added.name = std::string(stem.begin(), stem.end());
                    const std::string kind = extensionOf(component.path);
                    if (kind == "ctrl3d" || kind == "ctrl3dasm") {
                        core::Document part;
                        std::string ignored;
                        if (m_loader(component.path, part, ignored)) {
                            if (const core::Material* material = core::findMaterial(part.appearance().material)) {
                                added.material = material->name;
                            }
                        }
                    }
                    made.parts.push_back(std::move(added));
                }
            } else if (document.type() == core::DocumentType::Part) {
                made.shape = buildModel(m_kernel, document).shape;
                if (const core::Material* material = core::findMaterial(document.appearance().material)) {
                    made.material = material->name;
                }
                PartsRow self;
                self.item = 1;
                self.file = source;
                self.quantity = 1;
                const std::filesystem::path path(std::u8string(source.begin(), source.end()));
                const std::u8string stem = path.stem().u8string();
                self.name = std::string(stem.begin(), stem.end());
                self.material = made.material;
                made.parts.push_back(self);
                const double density = core::densityOf(document.appearance());
                if (density > 0.0 && !made.shape.isNull()) {
                    made.massKg = m_kernel.volume(made.shape) * density * 1e-9;
                }
            } else {
                made.error = "a drawing cannot show a drawing";
            }
        }
        if (made.error.empty() && made.shape.isNull()) {
            made.error = "the model has no body to show";
        }
    }
    return m_models[source] = std::move(made);
}

const ProjectedView* DrawingBuilder::projection(const std::string& source, const core::ViewOrientation& orientation) {
    const Model& found = model(source);
    if (found.shape.isNull()) {
        return nullptr;
    }
    const std::string key = keyOf(source, orientation);
    auto at = m_projections.find(key);
    if (at == m_projections.end()) {
        // Curves to within a hundredth of a millimetre of the model, whatever the scale: a
        // drawing at 5:1 still shows them smooth.
        const double extent = std::max(m_kernel.extent(found.shape), 1.0);
        const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
        at = m_projections.emplace(key, m_kernel.projectEdges(found.shape, orientation.eye, orientation.right, true, true,
                                                              tolerance))
                 .first;
    }
    return &at->second;
}

std::string DrawingBuilder::modelError(const std::string& source) { return model(source).error; }

std::vector<PartsRow> DrawingBuilder::partsList(const std::string& source) { return model(source).parts; }

std::pair<std::string, double> DrawingBuilder::modelMaterial(const std::string& source) {
    const Model& found = model(source);
    return {found.material, found.massKg};
}

std::optional<std::array<double, 2>> DrawingBuilder::modelSize(const std::string& source,
                                                              const core::ViewOrientation& orientation) {
    const ProjectedView* seen = projection(source, orientation);
    if (seen == nullptr || seen->edges.empty()) {
        return std::nullopt;
    }
    return std::array<double, 2>{seen->box[2] - seen->box[0], seen->box[3] - seen->box[1]};
}

std::optional<std::array<double, 2>> DrawingBuilder::viewHalfSize(const core::Drawing& drawing,
                                                                 const core::DrawingView& view) {
    const auto size = modelSize(drawing.viewSource(view), drawing.viewOrientation(view));
    if (!size) {
        return std::nullopt;
    }
    const double scale = drawing.viewScale(view);
    return std::array<double, 2>{(*size)[0] * scale / 2.0, (*size)[1] * scale / 2.0};
}

SheetPicture DrawingBuilder::draw(const core::Drawing& drawing, std::size_t sheetIndex) {
    SheetPicture picture;
    if (sheetIndex >= drawing.sheets.size()) {
        return picture;
    }
    const core::Sheet& sheet = drawing.sheets[sheetIndex];
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    picture.style = style;
    const auto size = sheet.size();
    picture.width = size[0];
    picture.height = size[1];
    std::vector<Item>& items = picture.items;
    const double W = size[0], H = size[1];
    const double fx0 = style.leftMargin, fy0 = style.margin, fx1 = W - style.margin, fy1 = H - style.margin;

    // The frame, its centring marks and the grid reference zones (ISO 5457, ASME Y14.1).
    rectangle(items, fx0, fy0, fx1, fy1, Pen::Frame, "FRAME");
    for (const auto& [a, b] : std::vector<std::array<std::array<double, 2>, 2>>{
             {{{W / 2.0, 0.0}, {W / 2.0, fy0 + 5.0}}},
             {{{W / 2.0, H}, {W / 2.0, fy1 - 5.0}}},
             {{{0.0, H / 2.0}, {fx0 + 5.0, H / 2.0}}},
             {{{W, H / 2.0}, {fx1 - 5.0, H / 2.0}}}}) {
        Item mark = line(a[0], a[1], b[0], b[1], Pen::Frame);
        mark.layer = "FRAME";
        items.push_back(mark);
    }
    {
        const int across = std::max(2, static_cast<int>(std::lround((fx1 - fx0) / style.zone / 2.0)) * 2);
        const int down = std::max(2, static_cast<int>(std::lround((fy1 - fy0) / style.zone / 2.0)) * 2);
        const double stepX = (fx1 - fx0) / across, stepY = (fy1 - fy0) / down;
        const double outer = std::min(style.margin, 5.0);
        for (int i = 0; i <= across; ++i) {
            const double x = fx0 + i * stepX;
            if (i > 0 && i < across) {
                for (const auto& [from, to] : {std::array<double, 2>{fy0, fy0 - outer}, std::array<double, 2>{fy1, fy1 + outer}}) {
                    Item tick = line(x, from, x, to, Pen::Thin);
                    tick.layer = "FRAME";
                    items.push_back(tick);
                }
            }
            if (i < across) {
                const std::string label = std::to_string(i + 1);
                Item low = text(x + stepX / 2.0, fy0 - outer / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                Item high = text(x + stepX / 2.0, fy1 + outer / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                low.layer = high.layer = "FRAME";
                items.push_back(low);
                items.push_back(high);
            }
        }
        for (int j = 0; j <= down; ++j) {
            const double y = fy1 - j * stepY;
            if (j > 0 && j < down) {
                for (const auto& [from, to] : {std::array<double, 2>{fx0, fx0 - outer}, std::array<double, 2>{fx1, fx1 + outer}}) {
                    Item tick = line(from, y, to, y, Pen::Thin);
                    tick.layer = "FRAME";
                    items.push_back(tick);
                }
            }
            if (j < down) {
                const std::string label = zoneLetter(j);
                Item left = text(fx0 - outer / 2.0, y - stepY / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                Item right = text(fx1 + outer / 2.0, y - stepY / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                left.layer = right.layer = "FRAME";
                items.push_back(left);
                items.push_back(right);
            }
        }
    }

    // The views.
    std::map<core::ViewId, const ProjectedView*> projections;
    for (const core::DrawingView& view : sheet.views) {
        const std::string source = drawing.viewSource(view);
        const core::ViewOrientation orientation = drawing.viewOrientation(view);
        const ProjectedView* seen = projection(source, orientation);
        const core::Point2 middle = drawing.viewPosition(view);
        const double scale = drawing.viewScale(view);
        if (seen == nullptr || seen->edges.empty()) {
            const std::string why = modelError(source);
            picture.warnings.push_back((view.name.empty() ? "a view" : view.name) + ": " +
                                       (why.empty() ? "nothing of the model is seen" : why));
            // A box where it would be, so that it can still be found and moved.
            rectangle(items, middle.x - 15.0, middle.y - 10.0, middle.x + 15.0, middle.y + 10.0, Pen::Thin, "VIEWS");
            items.back().view = view.id;
            picture.views[view.id] = {middle.x - 15.0, middle.y - 10.0, middle.x + 15.0, middle.y + 10.0};
            continue;
        }
        const double cx = (seen->box[0] + seen->box[2]) / 2.0, cy = (seen->box[1] + seen->box[3]) / 2.0;
        picture.frames[view.id] = ViewFrame{cx, cy, scale, middle};
        projections[view.id] = seen;
        const auto place = [&](const std::array<double, 2>& p) {
            return std::array<double, 2>{middle.x + (p[0] - cx) * scale, middle.y + (p[1] - cy) * scale};
        };
        for (const ProjectedEdge& edge : seen->edges) {
            const bool hidden = edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
            const bool smooth = edge.kind == ProjectedEdge::Kind::Smooth || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
            if ((hidden && !view.hiddenLines) || (smooth && !view.tangentLines) ||
                edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
                continue;
            }
            Item item;
            item.pen = hidden ? Pen::Hidden : smooth ? Pen::Thin : Pen::Visible;
            item.layer = hidden ? "HIDDEN" : smooth ? "TANGENT" : "VISIBLE";
            item.view = view.id;
            if (edge.round) {
                const bool whole = edge.to - edge.from > 2.0 * kPi - 1e-9;
                item.kind = whole ? Item::Kind::Circle : Item::Kind::Arc;
                item.centre = place(edge.centre);
                item.radius = edge.radius * scale;
                item.from = edge.from;
                item.to = edge.to;
                for (const auto& p : edge.points) {
                    item.points.push_back(place(p));
                }
            } else {
                item.kind = edge.points.size() == 2 ? Item::Kind::Line : Item::Kind::Polyline;
                for (const auto& p : edge.points) {
                    item.points.push_back(place(p));
                }
            }
            items.push_back(std::move(item));
        }
        const double hw = (seen->box[2] - seen->box[0]) * scale / 2.0, hh = (seen->box[3] - seen->box[1]) * scale / 2.0;
        picture.views[view.id] = {middle.x - hw, middle.y - hh, middle.x + hw, middle.y + hh};
        // A label under the view, with its scale when it has one of its own.
        std::string label = view.label;
        if (view.scale > 0.0 && std::abs(view.scale - sheet.scale()) > 1e-12) {
            const double n = view.scale >= 1.0 ? view.scale : 1.0, d = view.scale >= 1.0 ? 1.0 : 1.0 / view.scale;
            label += (label.empty() ? "" : " ") + std::string("(") + core::scaleText(n, d) + ")";
        }
        if (!label.empty()) {
            Item words = text(middle.x, middle.y - hh - 4.0, label, style.textHeight, 1, 2);
            words.view = view.id;
            items.push_back(words);
        }
    }

    drawAnnotations(picture, sheet, projections);

    // The title block (ISO 7200): 180 mm wide in the lower right corner of the frame.
    {
        const auto& defaults = titleBlockCaptions();
        const auto caption = [&](const std::string& key) {
            const auto own = sheet.titleBlock.captions.find(key);
            return own != sheet.titleBlock.captions.end() && !own->second.empty() ? own->second : defaults.at(key);
        };
        std::map<std::string, std::string> fields = sheet.titleBlock.fields;
        // Material and mass from the model of the first view, when not given.
        if (!sheet.views.empty()) {
            const auto [material, kg] = modelMaterial(drawing.viewSource(sheet.views.front()));
            if (fields["material"].empty() && !material.empty()) {
                fields["material"] = material;
            }
            if (fields["mass"].empty() && kg > 0.0) {
                fields["mass"] = massText(kg);
            }
        }
        fields["scale"] = core::scaleText(sheet.scaleNumerator, sheet.scaleDenominator);
        fields["format"] = sheet.format == core::SheetFormat::Custom ? std::string("-") : core::toString(sheet.format);
        if (fields["sheet"].empty()) {
            fields["sheet"] = std::to_string(sheetIndex + 1) + "/" + std::to_string(drawing.sheets.size());
        }
        const double bw = 180.0, row = 9.0, bh = 4.0 * row;
        const double x0 = fx1 - bw, y0 = fy0;
        const double cap = style.captionHeight, val = style.textHeight;
        rectangle(items, x0, y0, fx1, y0 + bh, Pen::Frame, "TITLE");
        const auto cell = [&](double cx0, double cy0, double cx1, double cy1, const std::string& key, double height = 0.0,
                              bool centred = false) {
            rectangle(items, cx0, cy0, cx1, cy1, Pen::Thin, "TITLE");
            items.push_back(text(cx0 + 1.0, cy1 - 1.0, caption(key), cap, 0, 2));
            items.back().layer = "TITLE";
            const std::string& value = fields[key];
            if (!value.empty()) {
                const double h = height > 0.0 ? height : val;
                items.push_back(centred ? text((cx0 + cx1) / 2.0, cy0 + (cy1 - cy0 - cap - 1.0) / 2.0, value, h, 1, 1)
                                        : text(cx0 + 1.5, cy0 + 1.5, value, h, 0, 0));
                items.back().layer = "TITLE";
            }
        };
        // Who: four rows on the left.
        cell(x0, y0 + 3 * row, x0 + 50.0, y0 + 4 * row, "drawnBy");
        cell(x0, y0 + 2 * row, x0 + 50.0, y0 + 3 * row, "checkedBy");
        cell(x0, y0 + 1 * row, x0 + 50.0, y0 + 2 * row, "approvedBy");
        cell(x0, y0, x0 + 50.0, y0 + row, "date");
        // What: the company, the title over two rows, the number.
        cell(x0 + 50.0, y0 + 3 * row, x0 + 130.0, y0 + 4 * row, "company");
        cell(x0 + 50.0, y0 + row, x0 + 130.0, y0 + 3 * row, "title", style.titleHeight * 0.75, true);
        cell(x0 + 50.0, y0, x0 + 130.0, y0 + row, "number", val * 1.2);
        // Of what and how: material, mass and scale, projection and format, revision and sheet.
        cell(x0 + 130.0, y0 + 3 * row, fx1, y0 + 4 * row, "material");
        cell(x0 + 130.0, y0 + 2 * row, x0 + 155.0, y0 + 3 * row, "mass");
        cell(x0 + 155.0, y0 + 2 * row, fx1, y0 + 3 * row, "scale");
        cell(x0 + 130.0, y0 + row, x0 + 155.0, y0 + 2 * row, "projection");
        cell(x0 + 155.0, y0 + row, fx1, y0 + 2 * row, "format");
        cell(x0 + 130.0, y0, x0 + 145.0, y0 + row, "revision");
        cell(x0 + 145.0, y0, fx1, y0 + row, "sheet");
        // The projection symbol (ISO 5456-2): a truncated cone seen from its side and its end.
        // First angle: its narrow end points away from the circles; third angle: towards them.
        {
            const double sx = x0 + 131.5, sy = y0 + row + 0.8, h = row - 4.6;  // below the caption
            const double big = h / 2.0, small = big * 0.5, mid = sy + big;
            const bool third = sheet.projection == core::Projection::ThirdAngle;
            const double t0 = sx, t1 = sx + h * 1.2;  // the side view, left
            const double nearEnd = third ? t1 : t0, farEnd = third ? t0 : t1;
            const auto add = [&](Item item) {
                item.layer = "TITLE";
                items.push_back(std::move(item));
            };
            add(line(farEnd, mid - big, farEnd, mid + big, Pen::Thin));
            add(line(nearEnd, mid - small, nearEnd, mid + small, Pen::Thin));
            add(line(farEnd, mid - big, nearEnd, mid - small, Pen::Thin));
            add(line(farEnd, mid + big, nearEnd, mid + small, Pen::Thin));
            Item axis = line(t0 - 1.0, mid, t1 + h * 1.6 + 1.0, mid, Pen::Centre);
            add(axis);
            for (const double r : {big, small}) {
                Item circle;
                circle.kind = Item::Kind::Circle;
                circle.pen = Pen::Thin;
                circle.centre = {t1 + h * 0.4 + big, mid};
                circle.radius = r;
                circle.from = 0.0;
                circle.to = 2.0 * kPi;
                add(circle);
            }
        }
        // General tolerances and surface over the title block, when given.
        if (!fields["tolerance"].empty() || !fields["surface"].empty()) {
            cell(x0, y0 + bh, x0 + 90.0, y0 + bh + row, "tolerance");
            cell(x0 + 90.0, y0 + bh, fx1, y0 + bh + row, "surface");
        }
        // The parts list (ISO 7573) on top of all that: its captions next to the title block,
        // the items above them from 1 up.
        if (sheet.partsList && !sheet.views.empty()) {
            const core::DrawingView* listed = drawing.findView(sheet.listView);
            const std::vector<PartsRow> parts =
                partsList(drawing.viewSource(listed != nullptr ? *listed : sheet.views.front()));
            const double bottom = y0 + bh + ((!fields["tolerance"].empty() || !fields["surface"].empty()) ? row : 0.0);
            const double line = 7.0;
            const std::array<double, 6> columns{x0, x0 + 14.0, x0 + 28.0, x0 + 98.0, x0 + 145.0, fx1};
            const auto writeRow = [&](double y, const std::array<std::string, 5>& words, double height, Pen pen) {
                rectangle(items, x0, y, fx1, y + line, pen, "PARTS");
                for (int c = 1; c < 5; ++c) {
                    Item divide = line_(columns[c], y, columns[c], y + line);
                    items.push_back(divide);
                }
                for (int c = 0; c < 5; ++c) {
                    if (words[c].empty()) {
                        continue;
                    }
                    const bool centred = c < 2;
                    Item word = text(centred ? (columns[c] + columns[c + 1]) / 2.0 : columns[c] + 1.5, y + line / 2.0, words[c],
                                     height, centred ? 1 : 0, 1);
                    word.layer = "PARTS";
                    items.push_back(word);
                }
            };
            writeRow(bottom, {caption("item"), caption("quantity"), caption("partName"), caption("file"), caption("material")},
                     style.captionHeight * 1.2, Pen::Frame);
            double y = bottom + line;
            for (const PartsRow& part : parts) {
                std::string file = part.file;
                const auto slash = file.find_last_of("/\\");
                if (slash != std::string::npos) {
                    file = file.substr(slash + 1);
                }
                writeRow(y, {std::to_string(part.item), std::to_string(part.quantity), part.name, file, part.material},
                         std::min(style.textHeight, 3.0), Pen::Thin);
                y += line;
            }
            picture.partsList = std::array<double, 4>{x0, bottom, fx1, y};
        }
    }
    return picture;
}

std::vector<core::ViewId> layoutStandardViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheetIndex,
                                              const std::string& source, bool isometric, const std::string& front) {
    if (sheetIndex >= drawing.sheets.size()) {
        return {};
    }
    core::Sheet& sheet = drawing.sheets[sheetIndex];
    const auto frontOrientation = core::namedOrientation(front);
    if (!frontOrientation) {
        return {};
    }
    // Above and to the right in third angle; below and to the right in first angle (the view
    // from the left then): the drawing reads from its front view down and across.
    const bool third = sheet.projection == core::Projection::ThirdAngle;
    const core::ViewSide vertical = third ? core::ViewSide::Above : core::ViewSide::Below;
    const core::ViewSide horizontal = core::ViewSide::Right;
    const core::ViewOrientation topOrientation = core::projectedOrientation(*frontOrientation, vertical, sheet.projection);
    const core::ViewOrientation sideOrientation = core::projectedOrientation(*frontOrientation, horizontal, sheet.projection);
    const auto f = builder.modelSize(source, *frontOrientation);
    const auto t = builder.modelSize(source, topOrientation);
    const auto s = builder.modelSize(source, sideOrientation);
    if (!f || !t || !s) {
        return {};
    }
    std::optional<std::array<double, 2>> iso;
    core::ViewOrientation isoOrientation;
    if (isometric) {
        isoOrientation = *core::namedOrientation("isometric");
        iso = builder.modelSize(source, isoOrientation);
    }
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    const auto size = sheet.size();
    // The room inside the frame, the title block's height kept free along the bottom.
    const double gap = 15.0;
    const double roomWidth = size[0] - style.leftMargin - style.margin - 2.0 * gap;
    const double roomHeight = size[1] - 2.0 * style.margin - 36.0 - 3.0 * gap;
    // Model mm across: front and side views side by side; up: front and top one above the other.
    const double across = (*f)[0] + (*s)[0];
    const double up = (*f)[1] + (*t)[1];
    const auto scale = core::fittingScale(across * 1.15, up * 1.15, roomWidth - gap, roomHeight - gap);
    sheet.scaleNumerator = scale[0];
    sheet.scaleDenominator = scale[1];
    const double k = scale[0] / scale[1];
    // Spread evenly: the gaps between views and to the frame alike.
    const double spaceX = std::max(gap, (roomWidth - across * k) / 3.0);
    const double spaceY = std::max(gap, (roomHeight - up * k) / 3.0);
    const double left = style.leftMargin + gap;
    const double bottom = style.margin + 36.0 + gap;
    core::DrawingView frontView;
    frontView.id = drawing.nextViewId++;
    frontView.name = "Front";
    frontView.source = source;
    frontView.orientation = *frontOrientation;
    frontView.position.x = left + spaceX + (*f)[0] * k / 2.0;
    // The front view in the upper half in first angle (its top view below it), lower in third.
    const double frontY = third ? bottom + spaceY + (*f)[1] * k / 2.0
                                : bottom + spaceY * 2.0 + (*t)[1] * k + (*f)[1] * k / 2.0;
    frontView.position.y = frontY;
    core::DrawingView topView;
    topView.id = drawing.nextViewId++;
    topView.name = third ? "Top" : "Top";
    topView.parent = frontView.id;
    topView.side = vertical;
    topView.offset = ((*f)[1] + (*t)[1]) * k / 2.0 + spaceY;
    core::DrawingView sideView;
    sideView.id = drawing.nextViewId++;
    sideView.name = third ? "Right" : "Left";
    sideView.parent = frontView.id;
    sideView.side = horizontal;
    sideView.offset = ((*f)[0] + (*s)[0]) * k / 2.0 + spaceX;
    std::vector<core::ViewId> made = {frontView.id, topView.id, sideView.id};
    sheet.views.push_back(frontView);
    sheet.views.push_back(topView);
    sheet.views.push_back(sideView);
    if (iso) {
        // In the free corner: beside the top view, above the title block or at the top right.
        core::DrawingView isoView;
        isoView.id = drawing.nextViewId++;
        isoView.name = "Isometric";
        isoView.source = source;
        isoView.orientation = isoOrientation;
        isoView.tangentLines = true;
        const double sideX = frontView.position.x + sideView.offset;
        const double topY = third ? frontY + topView.offset : frontY - topView.offset;
        isoView.position = {sideX, topY};
        // The room round that point: to the front view's column and the frame across, to the
        // front view's row and the frame (or the title block) up and down.
        const double frontRight = frontView.position.x + (*f)[0] * k / 2.0;
        const double cellWidth = 2.0 * std::min(sideX - frontRight - gap / 2.0, size[0] - style.margin - gap / 2.0 - sideX);
        const double towardsFront = std::abs(topY - frontY) - (*f)[1] * k / 2.0 - gap / 2.0;
        const double towardsEdge = third ? size[1] - style.margin - gap / 2.0 - topY : topY - (style.margin + 36.0 + gap / 2.0);
        const double cellHeight = 2.0 * std::min(towardsFront, towardsEdge);
        const auto fits = core::fittingScale((*iso)[0], (*iso)[1], std::max(cellWidth, 1.0), std::max(cellHeight, 1.0));
        const double isoScale = fits[0] / fits[1];
        if (isoScale < k - 1e-12) {
            isoView.scale = isoScale;
        }
        made.push_back(isoView.id);
        sheet.views.push_back(isoView);
    }
    return made;
}

const ProjectedView* DrawingBuilder::viewProjection(const core::Drawing& drawing, const core::DrawingView& view) {
    const ProjectedView* seen = projection(drawing.viewSource(view), drawing.viewOrientation(view));
    return seen != nullptr && !seen->edges.empty() ? seen : nullptr;
}

ViewGeometry viewGeometry(const ProjectedView& seen, bool hidden) {
    ViewGeometry geometry;
    const auto known = [&](const core::Point2& p) {
        for (const core::Point2& q : geometry.vertices) {
            if (std::hypot(p.x - q.x, p.y - q.y) < 1e-6) {
                return true;
            }
        }
        return false;
    };
    for (const ProjectedEdge& edge : seen.edges) {
        const bool isHidden = edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
        if ((isHidden && !hidden) || edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
            continue;
        }
        if (edge.round) {
            ViewGeometry::Circle circle;
            circle.centre = {edge.centre[0], edge.centre[1]};
            circle.radius = edge.radius;
            circle.whole = edge.to - edge.from > 2.0 * kPi - 1e-6;
            circle.hidden = isHidden;
            const bool twice = std::any_of(geometry.circles.begin(), geometry.circles.end(), [&](const auto& other) {
                return std::hypot(other.centre.x - circle.centre.x, other.centre.y - circle.centre.y) < 1e-6 &&
                       std::abs(other.radius - circle.radius) < 1e-6;
            });
            if (!twice) {
                geometry.circles.push_back(circle);
            }
            if (!circle.whole && !edge.points.empty()) {
                for (const auto& end : {edge.points.front(), edge.points.back()}) {
                    if (!known({end[0], end[1]})) {
                        geometry.vertices.push_back({end[0], end[1]});
                    }
                }
            }
            continue;
        }
        if (edge.points.size() < 2) {
            continue;
        }
        const core::Point2 a{edge.points.front()[0], edge.points.front()[1]};
        const core::Point2 b{edge.points.back()[0], edge.points.back()[1]};
        if (edge.points.size() == 2) {
            geometry.lines.push_back({a, b});
        }
        for (const core::Point2& p : {a, b}) {
            if (!known(p)) {
                geometry.vertices.push_back(p);
            }
        }
    }
    return geometry;
}

std::vector<core::Annotation> autoDimensions(const ProjectedView& seen, const ViewFrame& frame, core::ViewId view,
                                             const std::vector<core::Annotation>& existing) {
    std::vector<core::Annotation> made;
    // The points furthest out each way, among everything seen.
    std::array<double, 2> low{1e18, 1e18}, high{-1e18, -1e18};
    core::Point2 left{}, right{}, bottom{}, top{};
    const auto take = [&](double x, double y) {
        if (x < low[0]) { low[0] = x; left = {x, y}; }
        if (x > high[0]) { high[0] = x; right = {x, y}; }
        if (y < low[1]) { low[1] = y; bottom = {x, y}; }
        if (y > high[1]) { high[1] = y; top = {x, y}; }
    };
    for (const ProjectedEdge& edge : seen.edges) {
        if (edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
            continue;
        }
        for (const auto& p : edge.points) {
            take(p[0], p[1]);
        }
        if (edge.round) {
            // The points of a circle where it reaches furthest each way, when its arc gets there.
            for (int k = 0; k < 4; ++k) {
                double a = k * kPi / 2.0;
                while (a < edge.from) a += 2.0 * kPi;
                if (a <= edge.to + 1e-9) {
                    take(edge.centre[0] + edge.radius * std::cos(a), edge.centre[1] + edge.radius * std::sin(a));
                }
            }
        }
    }
    if (high[0] < low[0]) {
        return made;
    }
    const double gap = 10.0 / frame.scale;  // 10 mm on the paper
    if (high[0] - low[0] > 1e-6) {
        core::Annotation width;
        width.view = view;
        width.kind = core::AnnotationKind::Horizontal;
        width.points = {left, right};
        width.place = {(low[0] + high[0]) / 2.0, low[1] - gap};
        made.push_back(width);
    }
    if (high[1] - low[1] > 1e-6) {
        core::Annotation height;
        height.view = view;
        height.kind = core::AnnotationKind::Vertical;
        height.points = {bottom, top};
        height.place = {high[0] + gap, (low[1] + high[1]) / 2.0};
        made.push_back(height);
    }
    // Holes: whole circles seen, alike ones together.
    const ViewGeometry geometry = viewGeometry(seen, false);
    std::vector<std::pair<ViewGeometry::Circle, int>> kinds;
    for (const ViewGeometry::Circle& circle : geometry.circles) {
        if (!circle.whole) {
            continue;
        }
        // Not the outline of a round part: a circle as wide as the view is its outside.
        if (circle.radius * 2.0 >= 0.99 * std::min(high[0] - low[0], high[1] - low[1])) {
            continue;
        }
        bool counted = false;
        for (auto& [kind, count] : kinds) {
            if (std::abs(kind.radius - circle.radius) < 1e-6) {
                ++count;
                counted = true;
                break;
            }
        }
        if (!counted) {
            kinds.push_back({circle, 1});
        }
    }
    for (const auto& [circle, count] : kinds) {
        core::Annotation diameter;
        diameter.view = view;
        diameter.kind = core::AnnotationKind::Diameter;
        diameter.centre = circle.centre;
        diameter.radius = circle.radius;
        const double out = circle.radius + 8.0 / frame.scale;
        diameter.place = {circle.centre.x + out * 0.7071, circle.centre.y + out * 0.7071};
        if (count > 1) {
            diameter.prefix = std::to_string(count) + "\xC3\x97 ";
        }
        made.push_back(diameter);
    }
    std::erase_if(made, [&](const core::Annotation& candidate) {
        const auto value = core::measuredValue(candidate);
        return std::any_of(existing.begin(), existing.end(), [&](const core::Annotation& other) {
            const auto there = core::measuredValue(other);
            const bool sameKind = other.kind == candidate.kind ||
                                  (candidate.kind == core::AnnotationKind::Diameter && other.kind == core::AnnotationKind::Radius);
            return other.view == view && sameKind && value && there &&
                   std::abs((other.kind == core::AnnotationKind::Radius ? 2.0 : 1.0) * *there - *value) < 1e-6;
        });
    });
    return made;
}

}  // namespace ctrl3d::geom
