#include "ctrl3d/geom/JointDrawing.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <cstdio>
#include <filesystem>

namespace ctrl3d::geom {

namespace {

namespace fs = std::filesystem;
fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

core::Point2 seenAt(const core::ViewOrientation& view, const core::Vec3d& p) {
    const core::Vec3d up = view.up();
    return {p[0] * view.right[0] + p[1] * view.right[1] + p[2] * view.right[2], p[0] * up[0] + p[1] * up[1] + p[2] * up[2]};
}

// Puts a joint's dimensions, weld symbols and callouts on its views, laid out for the scale and
// place the views have now.
void annotate(DrawingBuilder& builder, core::Drawing& drawing, std::size_t index, const std::vector<core::JointView>& views) {
    core::Sheet& sheet = drawing.sheets[index];
    sheet.annotations.clear();
    const SheetPicture picture = builder.draw(drawing, index);
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    const double height = sheet.textHeight > 0.0 ? sheet.textHeight : style.textHeight;
    const double arrow = sheet.arrowLength > 0.0 ? sheet.arrowLength : style.arrowLength;
    std::vector<core::Annotation> made;
    for (std::size_t i = 0; i < views.size() && i < sheet.views.size(); ++i) {
        const core::DrawingView& view = sheet.views[i];
        const auto frame = picture.frames.find(view.id);
        const auto box = picture.views.find(view.id);
        if (frame == picture.frames.end() || box == picture.views.end()) continue;
        const double k = frame->second.scale;
        const core::ViewOrientation orientation = drawing.viewOrientation(view);
        core::Point2 low = frame->second.fromPaper(box->second[0], box->second[1]);
        core::Point2 high = frame->second.fromPaper(box->second[2], box->second[3]);
        const auto put = [&](core::Annotation annotation) {
            annotation.id = drawing.nextAnnotationId++;
            annotation.view = view.id;
            made.push_back(std::move(annotation));
        };
        for (const core::JointOutline& outline : views[i].outlines) {
            core::Annotation drawn;
            drawn.kind = core::AnnotationKind::Sketch;
            for (const core::Vec3d& p : outline.points) {
                drawn.points.push_back(seenAt(orientation, p));
                low = {std::min(low.x, drawn.points.back().x), std::min(low.y, drawn.points.back().y)};
                high = {std::max(high.x, drawn.points.back().x), std::max(high.y, drawn.points.back().y)};
            }
            drawn.closed = outline.closed;
            drawn.line = outline.chain ? core::PaperLine::Centre : core::PaperLine::Visible;
            put(std::move(drawn));
        }
        for (const core::JointDimension& dimension : views[i].dimensions) {
            std::vector<core::Point2> points;
            for (const core::Vec3d& p : dimension.points) points.push_back(seenAt(orientation, p));
            const double out = (8.0 + 8.0 * dimension.row) / k;  // mm on the paper
            if (dimension.aligned) {
                const double dx = points.back().x - points.front().x, dy = points.back().y - points.front().y;
                const double length = std::hypot(dx, dy), aside = (dimension.off + out) * (dimension.before ? -1.0 : 1.0);
                for (std::size_t n = 0; n + 1 < points.size() && length > 1e-9; ++n) {
                    core::Annotation each;
                    each.kind = core::AnnotationKind::Aligned;
                    each.points = {points[n], points[n + 1]};
                    each.place = {(points[n].x + points[n + 1].x) / 2.0 - dy / length * aside,
                                  (points[n].y + points[n + 1].y) / 2.0 + dx / length * aside};
                    put(std::move(each));
                }
                continue;
            }
            core::Point2 from = low, to = high;
            if (dimension.near) {
                from = to = points.front();
                for (const core::Point2& p : points) {
                    from = {std::min(from.x, p.x), std::min(from.y, p.y)};
                    to = {std::max(to.x, p.x), std::max(to.y, p.y)};
                }
            }
            const core::Point2 place = {dimension.before ? from.x - out : to.x + out, dimension.before ? from.y - out : to.y + out};
            auto chain = core::dimensionSet(true, dimension.vertical, points, place, 8.0 / k);
            for (std::size_t n = 0; n < chain.size(); ++n) {
                // A value wider than its span goes outside the chain when it is at an end of it.
                const auto along = [&](const core::Point2& p) { return dimension.vertical ? p.y : p.x; };
                const double a = along(chain[n].points[0]), b = along(chain[n].points[1]);
                const double width = textWidthOf(core::dimensionText(chain[n], sheet.numbers()), height);
                if ((b - a) * k < width + 1.0 && (n == 0 || n + 1 == chain.size())) {
                    const double beyond = (arrow + 3.0 + width / 2.0) / k;
                    (dimension.vertical ? chain[n].place.y : chain[n].place.x) = n + 1 == chain.size() ? b + beyond : a - beyond;
                }
                put(std::move(chain[n]));
            }
        }
        for (const core::JointAngle& angle : views[i].angles) {
            core::Annotation arc;
            arc.kind = core::AnnotationKind::Angle;
            arc.points = {seenAt(orientation, angle.a[0]), seenAt(orientation, angle.a[1]), seenAt(orientation, angle.b[0]), seenAt(orientation, angle.b[1])};
            arc.place = seenAt(orientation, angle.at);
            put(std::move(arc));
        }
        for (const auto& axis : views[i].axes) {
            core::Annotation line;
            line.kind = core::AnnotationKind::CentreLine;
            line.points = {seenAt(orientation, axis[0]), seenAt(orientation, axis[1])};
            put(std::move(line));
        }
        for (const core::JointWeld& weld : views[i].welds) {
            core::Annotation symbol;
            symbol.kind = core::AnnotationKind::Weld;
            symbol.points = {seenAt(orientation, weld.at)};
            symbol.place = {symbol.points[0].x + weld.lean.x / k, symbol.points[0].y + weld.lean.y / k};
            symbol.weldArrow = weld.arrow;
            symbol.weldOther = weld.other;
            symbol.allAround = weld.allAround;
            put(std::move(symbol));
        }
        for (const core::JointCallout& callout : views[i].callouts) {
            core::Annotation note;
            note.kind = core::AnnotationKind::Note;
            note.points = {seenAt(orientation, callout.at)};
            note.place = {note.points[0].x + callout.lean.x / k, note.points[0].y + callout.lean.y / k};
            note.text = callout.text;
            put(std::move(note));
        }
    }
    sheet.annotations = std::move(made);
}

// Puts the views projected from another just clear of it, their dimensions between them.
void spread(DrawingBuilder& builder, core::Drawing& drawing, std::size_t index) {
    core::Sheet& sheet = drawing.sheets[index];
    if (std::none_of(sheet.views.begin(), sheet.views.end(), [](const core::DrawingView& v) { return v.projected(); })) return;
    const SheetPicture picture = builder.draw(drawing, index);
    const auto boxOf = [&](core::ViewId id) {
        std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
        const auto take = [&](const std::array<double, 4>& b) {
            box = {std::min(box[0], b[0]), std::min(box[1], b[1]), std::max(box[2], b[2]), std::max(box[3], b[3])};
        };
        if (const auto own = picture.views.find(id); own != picture.views.end()) take(own->second);
        for (const core::Annotation& a : sheet.annotations) {
            const auto at = picture.annotations.find(a.id);
            if (a.view == id && at != picture.annotations.end()) take(at->second);
        }
        return box;
    };
    const double gap = 12.0;
    for (core::DrawingView& view : sheet.views) {
        if (!view.projected()) continue;
        const auto mine = boxOf(view.id), lead = boxOf(view.parent);
        if (mine[0] > mine[2] || lead[0] > lead[2]) continue;
        switch (view.side) {
            case core::ViewSide::Right: view.offset += lead[2] + gap - mine[0]; break;
            case core::ViewSide::Left:  view.offset += mine[2] + gap - lead[0]; break;
            case core::ViewSide::Above: view.offset += lead[3] + gap - mine[1]; break;
            case core::ViewSide::Below: view.offset += mine[3] + gap - lead[1]; break;
        }
    }
}

// The pieces of a large structure on as many sheets as they need, at the largest scale the longest one
// fits at: row by row, each with all that is written at it.
void shelve(DrawingBuilder& builder, core::Drawing& drawing, std::size_t index, bool bars, const std::function<void()>& measure) {
    using Box = std::array<double, 4>;
    const double margin = core::styleOf(drawing.sheets[index].standard).margin + 6.0, left = 28.0, gap = 9.0, titleWide = 190.0, titleHigh = 62.0;
    struct Group {
        std::vector<core::DrawingView> views;
        Box box{1e300, 1e300, -1e300, -1e300};
        double x = 0.0, y = 0.0;   // where its box's upper left goes
        std::size_t page = 0;
    };
    const core::SheetFormat largest = bars ? core::SheetFormat::A1 : core::SheetFormat::A2;
    std::vector<Group> groups;
    const auto sizeOf = [&](core::SheetFormat format) {
        core::Sheet s = drawing.sheets[index];
        s.format = format;
        return s.size();
    };
    for (const double denominator : bars ? std::vector<double>{10.0, 20.0, 25.0, 50.0, 100.0} : std::vector<double>{2.0, 5.0, 10.0, 20.0}) {
        core::Sheet& sheet = drawing.sheets[index];
        sheet.format = largest;
        sheet.scaleNumerator = 1.0, sheet.scaleDenominator = denominator;
        measure();
        spread(builder, drawing, index);
        const SheetPicture picture = builder.draw(drawing, index);
        groups.clear();
        std::map<core::ViewId, std::size_t> of;
        for (const core::DrawingView& view : sheet.views) {
            if (view.projected() && of.count(view.parent)) {
                of[view.id] = of[view.parent];
            } else {
                of[view.id] = groups.size();
                groups.push_back({});
            }
            groups[of[view.id]].views.push_back(view);
        }
        const auto take = [&](std::size_t group, const Box& b) {
            Box& all = groups[group].box;
            all = {std::min(all[0], b[0]), std::min(all[1], b[1]), std::max(all[2], b[2]), std::max(all[3], b[3])};
        };
        for (const auto& [id, box] : picture.views) take(of[id], box);
        for (const core::Annotation& each : sheet.annotations)
            if (const auto at = picture.annotations.find(each.id); at != picture.annotations.end()) take(of[each.view], at->second);
        const auto size = sizeOf(largest);
        const bool fits = std::all_of(groups.begin(), groups.end(), [&](const Group& g) { return g.box[2] - g.box[0] < size[0] - margin - left && g.box[3] - g.box[1] < size[1] - 2.0 * margin - titleHigh; });
        // Plates as large as half the paper are more than are needed to read them.
        const bool handy = bars || std::all_of(groups.begin(), groups.end(), [&](const Group& g) { return g.box[3] - g.box[1] < 0.62 * size[1]; });
        if (fits && handy) break;
    }
    // The tallest first; what is alike in height stands in one row.
    std::vector<std::size_t> order(groups.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return groups[a].box[3] - groups[a].box[1] > groups[b].box[3] - groups[b].box[1] + 1.0; });
    const auto pack = [&](core::SheetFormat format) {
        const auto size = sizeOf(format);
        const double right = size[0] - margin, top = size[1] - margin, low = margin;
        struct Row {
            std::size_t page;
            double top, high, x;
        };
        std::vector<Row> rows;
        std::vector<double> below = {top};      // of each page: where its next row begins
        for (const std::size_t i : order) {
            Group& g = groups[i];
            const double w = g.box[2] - g.box[0], h = g.box[3] - g.box[1];
            const auto room = [&](double rowTop, double high) { return rowTop - high < low + titleHigh ? right - titleWide : right; };
            auto row = std::find_if(rows.begin(), rows.end(), [&](const Row& r) { return h <= r.high + 0.01 && r.x + w <= room(r.top, r.high); });
            if (row == rows.end()) {
                std::size_t page = 0;
                while (page < below.size() && (below[page] - h < low || left + w > room(below[page], h))) ++page;
                if (page == below.size()) {
                    below.push_back(top);
                    if (top - h < low) return std::size_t{0};
                }
                rows.push_back({page, below[page], h, left});
                below[page] -= h + gap;
                row = std::prev(rows.end());
            }
            g.page = row->page, g.x = row->x, g.y = row->top;
            row->x += w + gap;
        }
        return below.size();
    };
    core::SheetFormat format = largest;
    std::size_t pages = 0;
    for (const core::SheetFormat each : {core::SheetFormat::A3, core::SheetFormat::A2, core::SheetFormat::A1}) {
        format = each;
        pages = pack(each);
        if (pages == 1 || each == largest) break;
    }
    pages = std::max<std::size_t>(pages, 1);
    const core::Sheet all = drawing.sheets[index];
    for (std::size_t page = 0; page < pages; ++page) {
        core::Sheet sheet = all;
        sheet.format = format;
        sheet.views.clear(), sheet.annotations.clear();
        if (page > 0) sheet.name += " " + std::to_string(page + 1);
        for (const Group& g : groups) {
            if (g.page != page) continue;
            for (core::DrawingView view : g.views) {
                if (!view.projected()) view.position.x += g.x - g.box[0], view.position.y += g.y - g.box[3];
                for (const core::Annotation& each : all.annotations)
                    if (each.view == view.id) sheet.annotations.push_back(each);
                sheet.views.push_back(std::move(view));
            }
        }
        if (page == 0) drawing.sheets[index] = std::move(sheet);
        else drawing.sheets.push_back(std::move(sheet));
    }
}

// An upright section in the same row as its parent stands level with it, unless it would then run
// into another view, the title block or the parts list; then the parent comes level with it.
void level(DrawingBuilder& builder, core::Drawing& drawing, std::size_t index) {
    core::Sheet& sheet = drawing.sheets[index];
    using Box = std::array<double, 4>;
    for (core::DrawingView& view : sheet.views) {
        core::DrawingView* lead = nullptr;
        for (core::DrawingView& each : sheet.views)
            if (view.kind == core::ViewKind::Section && each.id == view.parent) lead = &each;
        if (lead == nullptr || std::fabs(view.cut[0].x - view.cut[1].x) > 1e-6) continue;
        const double by = lead->position.y - view.position.y;
        if (std::fabs(by) > 40.0) continue;
        const SheetPicture picture = builder.draw(drawing, index);
        // Each view with its dimensions and notes, and the title block with the parts list.
        const auto boxOf = [&](core::ViewId id) {
            Box box{1e300, 1e300, -1e300, -1e300};
            const auto take = [&](const Box& b) { box = {std::min(box[0], b[0]), std::min(box[1], b[1]), std::max(box[2], b[2]), std::max(box[3], b[3])}; };
            if (const auto own = picture.views.find(id); own != picture.views.end()) take(own->second);
            for (const core::Annotation& a : sheet.annotations)
                if (const auto at = picture.annotations.find(a.id); a.view == id && at != picture.annotations.end()) take(at->second);
            return box;
        };
        Box title{1e300, 1e300, -1e300, -1e300};
        for (const DrawingItem& item : picture.items) {
            if (item.view != 0 || (item.layer != "TITLE" && item.layer != "PARTS")) continue;
            for (const auto& p : item.points) title = {std::min(title[0], p[0]), std::min(title[1], p[1]), std::max(title[2], p[0]), std::max(title[3], p[1])};
        }
        const double top = sheet.size()[1] - core::styleOf(sheet.standard).margin - 3.0;
        const auto clear = [&](core::ViewId id, double dy) {
            Box box = boxOf(id);
            if (box[0] > box[2]) return false;
            box = {box[0] - 3.0, box[1] + dy - 3.0, box[2] + 3.0, box[3] + dy + 3.0};
            if (box[3] > top + 3.0) return false;
            const auto meets = [&](const Box& other) { return box[0] < other[2] && box[2] > other[0] && box[1] < other[3] && box[3] > other[1]; };
            if (meets(title)) return false;
            return std::none_of(sheet.views.begin(), sheet.views.end(), [&](const core::DrawingView& each) { return each.id != id && meets(boxOf(each.id)); });
        };
        if (clear(view.id, by)) {
            view.position.y += by;
        } else if (std::none_of(sheet.views.begin(), sheet.views.end(), [&](const core::DrawingView& each) { return each.projected() && each.parent == view.parent; }) &&
                   clear(lead->id, -by)) {
            lead->position.y -= by;
        }
    }
}

}  // namespace

core::Document jointDrawing(DrawingBuilder& builder, const core::JointModel& given, const std::string& whole,
                            const core::Sheet& fresh) {
    // The parts of it that have sheets of their own come first, so that all the views have numbers of their own.
    std::vector<core::Sheet> others;
    core::Drawing drawing;
    core::JointModel model = given;
    const auto beside = [&](const core::JointModel& each) {
        const auto folder = pathOf(whole).parent_path();
        return utf8Of((each.apart ? folder / pathOf(each.name) : folder) / pathOf(each.name + ".ctrl3dasm"));
    };
    std::string assembly = whole;
    if (const auto stand = std::find_if(model.also.begin(), model.also.end(), [&](const core::JointModel& m) { return m.name == model.drawnAs; }); !model.drawnAs.empty() && stand != model.also.end()) {
        assembly = beside(*stand);
        model.also.erase(stand);
    }
    // A long parts list has a sheet of its own, with the view its numbers stand in.
    const auto stands = std::count_if(model.parts.begin(), model.parts.end(), [](const core::JointPart& p) { return !p.places.empty(); });
    const auto isometric = std::find_if(model.views.begin(), model.views.end(), [](const core::JointView& v) { return v.from == "isometric"; });
    const bool listed = model.large && (stands > 45 || (model.apart && stands > 25)) && model.views.size() > 1 && isometric != model.views.end();
    if (listed) {
        core::JointModel list = model;
        list.also.clear(), list.views = {*isometric};
        for (core::JointPart& p : list.parts) p.plateFrom.clear();
        model.views.erase(isometric);
        model.also.insert(model.also.begin(), std::move(list));
    }
    for (const core::JointModel& each : model.also) {
        const bool list = listed && &each == &model.also.front();
        core::Document made = jointDrawing(builder, each, list ? assembly : beside(each), fresh);
        const core::Drawing& own = made.drawing();
        const core::ViewId views = drawing.nextViewId;
        const core::AnnotationId notes = drawing.nextAnnotationId;
        for (std::size_t n = 0; n < own.sheets.size(); ++n) {
            core::Sheet sheet = own.sheets[n];
            if (n == 0) sheet.name = list ? "Parts list" : each.name;
            for (core::DrawingView& view : sheet.views) {
                view.id += views;
                if (view.parent != 0) view.parent += views;
            }
            for (core::Annotation& a : sheet.annotations) {
                a.id += notes;
                if (a.view != 0) a.view += views;
            }
            others.push_back(std::move(sheet));
        }
        drawing.nextViewId += own.nextViewId, drawing.nextAnnotationId += own.nextAnnotationId;
    }
    core::Sheet blank = fresh;
    blank.views.clear();
    blank.annotations.clear();
    blank.tables.clear();
    blank.landscape = true;
    blank.partsList = false;
    struct Paper {
        core::SheetFormat format;
        double denominator;
    };
    // The first paper and scale everything fits on. The dimensions keep their distance on the
    // paper, so a scale is tried with the dimensions laid out for it.
    const auto fit = [&](std::size_t index, const std::vector<Paper>& papers, const std::function<void()>& notes) {
        for (const Paper& paper : papers) {
            core::Sheet& sheet = drawing.sheets[index];
            sheet.format = paper.format;
            sheet.scaleNumerator = 1.0;
            sheet.scaleDenominator = paper.denominator;
            for (core::DrawingView& view : sheet.views) {
                if (view.name == "isometric" && model.views.size() > 1) view.scale = 0.5 / paper.denominator;
            }
            // Projected views as near each other as their dimensions leave them.
            notes();
            spread(builder, drawing, index);
            notes();
            if (arrangeViews(builder, drawing, index) && drawing.sheets[index].scale() >= 1.0 / paper.denominator - 1e-9) {
                drawing.sheets[index].scaleNumerator = 1.0;
                drawing.sheets[index].scaleDenominator = paper.denominator;
                spread(builder, drawing, index);
                level(builder, drawing, index);
                notes();
                return;
            }
        }
        notes();
    };

    drawing.sheets[0] = blank;
    core::Sheet& first = drawing.sheets[0];
    first.name = "Joint";
    first.titleBlock.fields["title"] = model.name;
    first.partsList = !listed;
    std::vector<std::pair<std::string, core::DrawingView>> wanted;
    for (const core::JointView& each : model.views) {
        core::DrawingView view;
        view.name = each.from;
        view.source = assembly;
        view.hiddenLines = each.hiddenLines;
        view.tangentLines = false;
        // A whole hall's bolts are dots at its scale: no centre lines on them.
        if (model.large && each.radius <= 0.0) view.centreMarks = view.centreLines = false;
        if (each.radius > 0.0) {
            view.kind = core::ViewKind::Detail;
            view.detailRadius = each.radius;
            view.scale = 1.0 / each.denominator;
            view.letter = std::string(1, each.letter);
            view.name = "Detail " + view.letter;
        }
        wanted.push_back({each.from, view});
    }
    // The first view leads; what is seen square to it lies projected beside it, the rest free.
    // Puts a view beside 'lead' where it is seen projected from it; else it stays free.
    const auto project = [&](core::DrawingView& view, const core::DrawingView& lead) {
        for (const core::ViewSide side : {core::ViewSide::Right, core::ViewSide::Below, core::ViewSide::Left, core::ViewSide::Above}) {
            const core::Vec3d eye = core::projectedOrientation(lead.orientation, side, blank.projection).eye;
            if (std::fabs(eye[0] - view.orientation.eye[0]) + std::fabs(eye[1] - view.orientation.eye[1]) +
                    std::fabs(eye[2] - view.orientation.eye[2]) < 1e-6) {
                view.parent = lead.id;
                view.side = side;
                view.offset = 100.0;
                return;
            }
        }
    };
    for (const auto& [from, given] : wanted) {
        core::DrawingView view = given;
        view.id = drawing.nextViewId++;
        view.orientation = core::namedOrientation(from).value_or(core::ViewOrientation{});
        view.position = {150.0, 150.0};
        if (const auto& cut = model.views[first.views.size()].cut; cut && !first.views.empty()) {
            const core::DrawingView& lead = first.views.front();
            view.kind = core::ViewKind::Section;
            view.parent = lead.id;
            view.letter = std::string(1, model.views[first.views.size()].letter);
            view.name = "Section " + view.letter + "-" + view.letter;
            view.cut = {seenAt(lead.orientation, (*cut)[0]), seenAt(lead.orientation, (*cut)[1])};
            const core::Vec3d seen = core::sectionOrientation(lead.orientation, view.cut, false).eye;
            view.flip = seen[0] * view.orientation.eye[0] + seen[1] * view.orientation.eye[1] + seen[2] * view.orientation.eye[2] < 0.0;
        } else if (view.kind == core::ViewKind::Detail) {
            view.parent = first.views.front().id;
            view.detailCentre = seenAt(first.views.front().orientation, model.views[first.views.size()].about);
        } else if (!first.views.empty()) {
            project(view, first.views.front());
        }
        first.views.push_back(std::move(view));
    }
    using core::SheetFormat;
    const std::vector<Paper> bays = {{SheetFormat::A2, 20.0}, {SheetFormat::A2, 25.0}, {SheetFormat::A1, 20.0}, {SheetFormat::A1, 25.0}, {SheetFormat::A2, 50.0}, {SheetFormat::A1, 50.0}, {SheetFormat::A1, 100.0}};
    // Of a whole hall the members alone: its bolts and gussets are found by their names.
    const auto wantsBalloon = [&](const PartsRow& row) {
        if (!model.large || model.parts.size() <= 16) return true;
        const auto part = std::find_if(model.parts.begin(), model.parts.end(), [&](const core::JointPart& each) { return row.name == each.name; });
        return part == model.parts.end() || part->bar;
    };
    // A single block with its bars is no hall.
    const std::vector<Paper> closer = {{SheetFormat::A2, 10.0}, {SheetFormat::A1, 10.0}, {SheetFormat::A2, 20.0}, {SheetFormat::A1, 20.0}, {SheetFormat::A1, 25.0}, {SheetFormat::A1, 50.0}, {SheetFormat::A1, 100.0}};
    fit(0, model.large && model.apart && stands < 12 ? closer : model.large ? bays : std::vector<Paper>{{SheetFormat::A3, 5.0}, {SheetFormat::A2, 5.0}, {SheetFormat::A3, 10.0}, {SheetFormat::A2, 10.0}, {SheetFormat::A1, 10.0}, {SheetFormat::A2, 20.0}, {SheetFormat::A1, 20.0}}, [&] {
        annotate(builder, drawing, 0, model.views);
        core::Sheet& sheet = drawing.sheets[0];
        for (std::size_t i = 0; i < model.views.size() && i < sheet.views.size(); ++i) {
            if (model.views[i].from != "isometric") continue;
            if (model.views.size() == 1) sheet.views[i].position.x += 24.0;   // room for the balloons on its left
            const SheetPicture seen = builder.draw(drawing, 0);
            const auto balloons = builder.autoBalloons(drawing, sheet.views[i].id, wantsBalloon);
            // Or to its left, when others stand on the right.
            const bool right = std::none_of(balloons.begin(), balloons.end(), [&](const core::Annotation& each) {
                const auto box = seen.views.find(sheet.views[i].id);
                return box != seen.views.end() && seen.frames.at(sheet.views[i].id).toPaper(each.place)[0] > box->second[2];
            });
            std::vector<std::array<double, 2>> put;  // where they stand on the paper
            if (const auto box = seen.views.find(sheet.views[i].id); box != seen.views.end()) {
                for (const core::Annotation& each : balloons) {
                    const auto at = seen.frames.at(sheet.views[i].id).toPaper(each.place);
                    if (at[1] >= box->second[1]) put.push_back({at[0], at[1]});
                }
            }
            for (core::Annotation balloon : balloons) {
                balloon.id = drawing.nextAnnotationId++;
                // Under the view its scale is written: a balloon from there goes to its right.
                if (const auto box = seen.views.find(sheet.views[i].id); box != seen.views.end()) {
                    const ViewFrame& frame = seen.frames.at(sheet.views[i].id);
                    if (frame.toPaper(balloon.place)[1] < box->second[1]) {
                        // Clear of the others: the nearest place down or up.
                        const double x = right ? box->second[2] + 12.0 : std::max(box->second[0] - 12.0, sheet.style().leftMargin + 10.0);
                        const double start = box->second[1] + 28.0;
                        double y = start;
                        const auto taken = [&] { return std::any_of(put.begin(), put.end(), [&](const std::array<double, 2>& p) { return std::hypot(p[0] - x, p[1] - y) < 16.0; }); };
                        for (int tries = 0; tries < 500 && (taken() || y < 20.0); ++tries) y = start + (tries % 2 == 0 ? -1.0 : 1.0) * (tries / 2 + 1);
                        balloon.place = frame.fromPaper(x, y);
                        put.push_back({x, y});
                    }
                }
                sheet.annotations.push_back(std::move(balloon));
            }
        }
    });

    for (const bool bars : {false, true}) {
    wanted.clear();
    std::vector<std::string> labels;
    std::vector<bool> cornered;  // measured to its outline's corners too
    int drawn = 0;  // parts
    for (const core::JointPart& part : model.parts) {
        if (part.plateFrom.empty() || part.bar != bars) continue;
        core::DrawingView view;
        view.name = part.name;
        view.source = utf8Of(pathOf(whole).parent_path() / pathOf(part.name + ".ctrl3d"));
        ++drawn;
        labels.push_back(part.name + " - " + part.grade + (part.places.empty() ? std::string() : " - " + std::to_string(part.places.size()) + "\xC3\x97") + (part.remark.empty() ? "" : " - " + part.remark));
        wanted.push_back({part.plateFrom, view});
        cornered.push_back(part.corners);
        if (!part.plateAlso.empty()) {
            labels.push_back({});
            wanted.push_back({part.plateAlso, view});
            cornered.push_back(part.corners);
        }
    }
    if (!wanted.empty()) {
        core::Sheet plates = blank;
        plates.name = bars ? "Bars" : "Plates";
        plates.titleBlock.fields["title"] = model.name + " - " + (bars ? model.bars : model.plates);
        if (drawn > 1) plates.titleBlock.fields["mass"] = "-";  // several parts: no one mass
        const std::size_t index = drawing.sheets.size();
        drawing.sheets.push_back(plates);
        for (const auto& [from, given] : wanted) {
            core::DrawingView view = given;
            view.id = drawing.nextViewId++;
            view.orientation = core::namedOrientation(from).value_or(core::ViewOrientation{});
            view.position = {150.0, 150.0};
            view.tangentLines = false;
            // An angle's other leg lies beside its first.
            if (const std::size_t at = drawing.sheets[index].views.size(); labels[at].empty()) {
                project(view, drawing.sheets[index].views.back());
                // The name stands over both of them.
                if (view.parent != 0 && view.side == core::ViewSide::Above) std::swap(labels[at - 1], labels[at]);
            }
            drawing.sheets[index].views.push_back(std::move(view));
        }
        const std::vector<Paper> papers = bars ? std::vector<Paper>{{SheetFormat::A3, 10.0}, {SheetFormat::A2, 10.0}, {SheetFormat::A3, 20.0}, {SheetFormat::A2, 20.0}, {SheetFormat::A2, 25.0}, {SheetFormat::A1, 25.0}, {SheetFormat::A1, 50.0}}
                                         : model.large ? std::vector<Paper>{{SheetFormat::A3, 2.0}, {SheetFormat::A2, 2.0}, {SheetFormat::A3, 5.0}, {SheetFormat::A2, 5.0}}
                                         : std::vector<Paper>{{SheetFormat::A3, 1.0}, {SheetFormat::A3, 2.0}, {SheetFormat::A3, 5.0}, {SheetFormat::A2, 5.0}, {SheetFormat::A2, 10.0}};
        const auto measure = [&] {
            core::Sheet& sheet = drawing.sheets[index];
            sheet.annotations.clear();
            const SheetPicture picture = builder.draw(drawing, index);
            for (const core::DrawingView& view : sheet.views) {
                const ProjectedView* seen = builder.viewProjection(drawing, view);
                const auto frame = picture.frames.find(view.id);
                if (seen == nullptr || frame == picture.frames.end()) continue;
                // The holes' size and number, everything else from the corner.
                std::vector<core::Annotation> made;
                for (core::Annotation& each : autoDimensions(*seen, frame->second, view.id)) {
                    if (each.kind == core::AnnotationKind::Diameter || each.kind == core::AnnotationKind::Radius) made.push_back(std::move(each));
                }
                const bool corners = cornered[static_cast<std::size_t>(&view - sheet.views.data())];
                const std::string& label = labels[static_cast<std::size_t>(&view - sheet.views.data())];
                if (!label.empty()) {
                    const auto box = picture.views.at(view.id);
                    core::Annotation name;
                    name.kind = core::AnnotationKind::Note;
                    name.view = view.id;
                    name.text = label;
                    name.place = frame->second.fromPaper(box[0], box[3] + (bars ? 16.0 : 9.0));  // over the holes' callout
                    made.push_back(std::move(name));
                }
                for (core::Annotation& each : autoOrdinates(*seen, frame->second, view.id, {}, corners)) {
                    // Of a slotted tube only what lies along it: its welds would crowd the other way.
                    if (!bars || !corners || each.kind == core::AnnotationKind::OrdinateHorizontal) made.push_back(std::move(each));
                }
                for (core::Annotation& each : made) {
                    each.id = drawing.nextAnnotationId++;
                    sheet.annotations.push_back(std::move(each));
                }
            }
        };
        if (model.large) shelve(builder, drawing, index, bars, measure);
        else fit(index, papers, measure);
    }
    }
    for (core::Sheet& sheet : others) drawing.sheets.push_back(std::move(sheet));
    builder.anchorAnnotations(drawing);
    core::Document out(core::DocumentType::Drawing, model.name);
    out.setDrawing(std::move(drawing));
    return out;
}

namespace {

// Pages of text, filled from the top.
class Pages {
public:
    static constexpr double kWidth = 210.0, kHeight = 297.0, kLeft = 20.0, kRight = 195.0, kTop = 280.0, kBottom = 20.0;
    explicit Pages(std::function<void(Pages&)> head) : m_head(std::move(head)) { next(); }

    std::vector<SheetPicture> pages;
    double y = kTop;

    void next() {
        SheetPicture page;
        page.width = kWidth;
        page.height = kHeight;
        page.style = core::styleOf(core::DrawingStandard::ISO);
        pages.push_back(std::move(page));
        y = kTop;
        m_head(*this);
    }
    // Room for this much, on a new page if need be.
    bool need(double height) {
        if (y - height >= kBottom) return false;
        next();
        return true;
    }
    void text(double x, const std::string& what, double height = 2.4, int align = 0, int colour = -1) {
        DrawingItem item;
        item.kind = DrawingItem::Kind::Text;
        item.pen = DrawingItem::Pen::Text;
        item.points = {{x, y}};
        item.text = what;
        item.height = height;
        item.align = align;
        item.colour = colour;
        pages.back().items.push_back(std::move(item));
    }
    void line(double x0, double x1, double at, double width = 0.13) {
        DrawingItem item;
        item.pen = DrawingItem::Pen::Thin;
        item.points = {{x0, at}, {x1, at}};
        item.width = width;
        pages.back().items.push_back(std::move(item));
    }
    void box(double x0, double y0, double x1, double y1, int colour) {
        DrawingItem item;
        item.kind = DrawingItem::Kind::Polyline;
        item.pen = DrawingItem::Pen::Thin;
        item.points = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}, {x0, y0}};
        item.filled = true;
        item.colour = colour;
        pages.back().items.push_back(std::move(item));
    }

private:
    std::function<void(Pages&)> m_head;
};

// A text in lines no wider than 'room'.
std::vector<std::string> wrapped(const std::string& text, double height, double room) {
    std::vector<std::string> lines{""};
    std::size_t at = 0;
    while (at < text.size()) {
        const std::size_t space = std::min(text.find(' ', at), text.size());
        const std::string word = text.substr(at, space - at);
        const std::string longer = lines.back().empty() ? word : lines.back() + " " + word;
        if (!lines.back().empty() && textWidthOf(longer, height) > room) {
            lines.push_back(word);
        } else {
            lines.back() = longer;
        }
        at = space + 1;
    }
    return lines;
}

std::string percentText(double use) {
    if (use >= 98.99) return "> 9900 %";
    char out[32];
    std::snprintf(out, sizeof out, "%.0f %%", std::fabs(std::ceil(use * 100.0 - 1e-6)));
    return out;
}

// The joint's views and what belongs to them, moved into a box of the page.
void putPicture(Pages& out, const core::Drawing& drawing, DrawingBuilder& builder) {
    if (drawing.sheets.empty()) return;
    const SheetPicture picture = builder.draw(drawing, 0);
    std::vector<core::ViewId> wanted;
    for (const core::DrawingView& view : drawing.sheets[0].views)
        if (view.projected() || core::orientationName(view.orientation) != "isometric") wanted.push_back(view.id);
    const auto isWanted = [&](core::ViewId id) { return std::find(wanted.begin(), wanted.end(), id) != wanted.end(); };
    std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
    const auto take = [&](const std::array<double, 4>& b) {
        box = {std::min(box[0], b[0]), std::min(box[1], b[1]), std::max(box[2], b[2]), std::max(box[3], b[3])};
    };
    for (const auto& [id, b] : picture.views)
        if (isWanted(id)) take(b);
    std::vector<core::AnnotationId> notes;
    for (const core::Annotation& each : drawing.sheets[0].annotations) {
        const auto b = picture.annotations.find(each.id);
        if (!isWanted(each.view) || b == picture.annotations.end()) continue;
        take(b->second);
        notes.push_back(each.id);
    }
    if (box[0] > box[2]) return;
    const double roomX = Pages::kRight - Pages::kLeft, roomY = 95.0;
    const double k = std::min({roomX / (box[2] - box[0]), roomY / (box[3] - box[1]), 1.0});
    const double wide = (box[2] - box[0]) * k, high = (box[3] - box[1]) * k;
    out.need(high + 4.0);
    const double x0 = Pages::kLeft + (roomX - wide) / 2.0, y0 = out.y - high;
    for (DrawingItem item : picture.items) {
        const bool mine = item.annotation != 0 ? std::find(notes.begin(), notes.end(), item.annotation) != notes.end() : isWanted(item.view);
        if (!mine) continue;
        const auto move = [&](std::array<double, 2>& p) { p = {x0 + (p[0] - box[0]) * k, y0 + (p[1] - box[1]) * k}; };
        for (auto& p : item.points) move(p);
        move(item.centre);
        item.radius *= k;
        item.height *= k;
        if (item.width <= 0.0) item.width = item.pen == DrawingItem::Pen::Visible ? 0.3 : 0.12;
        item.view = 0;
        item.annotation = 0;
        out.pages.back().items.push_back(std::move(item));
    }
    out.y = y0 - 8.0;
}

}  // namespace

double figureItems(const core::ReportFigure& figure, double x, double y, double wide, double high, std::vector<DrawingItem>& items) {
    constexpr double kText = 2.2;
    std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
    const auto take = [&](const core::Point2& p) { box = {std::min(box[0], p.x), std::min(box[1], p.y), std::max(box[2], p.x), std::max(box[3], p.y)}; };
    for (const auto& line : figure.lines)
        for (const auto& p : line.points) take(p);
    for (const auto& label : figure.labels) take(label.at);
    if (box[0] > box[2]) return 0.0;
    // Room for the labels past the lines.
    const double across = std::max(box[2] - box[0], 1e-9), up = std::max(box[3] - box[1], 1e-9), margin = 8.0;
    const double k = std::min((wide - 2.0 * margin) / across, (high - 8.0) / up);
    const double x0 = x + (wide - across * k) / 2.0, y0 = y + 4.0;
    const auto at = [&](const core::Point2& p) { return std::array<double, 2>{x0 + (p.x - box[0]) * k, y0 + (p.y - box[1]) * k}; };
    using Pen = core::ReportFigure::Pen;
    const auto colour = [](Pen pen) { return pen == Pen::Good ? 0x1f5fa8 : pen == Pen::Bad ? 0xb0402a : pen == Pen::Fill ? 0xe9eef5 : pen == Pen::Light ? 0x666666 : -1; };
    for (const auto& line : figure.lines) {
        DrawingItem item;
        item.kind = DrawingItem::Kind::Polyline;
        item.pen = line.dashed ? DrawingItem::Pen::Hidden : DrawingItem::Pen::Thin;
        for (const auto& p : line.points) item.points.push_back(at(p));
        item.filled = line.pen == Pen::Fill;
        item.colour = colour(line.pen);
        item.width = line.pen == Pen::Heavy ? 0.5 : line.pen == Pen::Fill ? 0.05 : line.pen == Pen::Light ? 0.13 : 0.25;
        if (item.filled && !item.points.empty()) item.points.push_back(item.points.front());
        items.push_back(std::move(item));
    }
    for (const auto& label : figure.labels) {
        DrawingItem item;
        item.kind = DrawingItem::Kind::Text;
        item.pen = DrawingItem::Pen::Text;
        item.points = {at(label.at)};
        item.text = label.text;
        item.height = kText;
        item.align = label.align;
        item.valign = 1;
        item.colour = colour(label.pen == Pen::Heavy ? Pen::Light : label.pen);
        items.push_back(std::move(item));
    }
    return up * k + 8.0;
}

std::vector<SheetPicture> jointReportPages(const core::JointReport& report, const ReportHeader& header,
                                           const core::Drawing* drawing, DrawingBuilder* builder) {
    constexpr double kText = 2.3, kPitch = 4.6;
    constexpr int kGrey = 0x555555, kGood = 0x1b7a2e, kBad = 0xb00020;
    const double symbolAt = 98.0, valueAt = 150.0, unitAt = 151.5, clauseAt = 169.0;
    Pages out([&](Pages& page) {
        page.y = 284.0;
        page.text(Pages::kLeft, report.title + " - " + report.subtitle, 2.2, 0, kGrey);
        page.text(Pages::kRight, header.project, 2.2, 2, kGrey);
        page.line(Pages::kLeft, Pages::kRight, 281.5);
        page.y = 275.0;
    });
    out.y = 272.0;
    const double wide = textWidthOf(report.subtitle, 5.0);
    out.text(Pages::kLeft, report.subtitle, std::max(3.0, std::min(5.0, 5.0 * 0.96 * (Pages::kRight - Pages::kLeft) / std::max(wide, 1.0))));
    out.y -= 6.0;
    std::string who;
    for (const std::string& each : {header.company, header.author, header.date})
        if (!each.empty()) who += (who.empty() ? "" : "  |  ") + each;
    out.text(Pages::kLeft, report.title + " - " + report.standard + (who.empty() ? "" : "  |  " + who), 2.4, 0, kGrey);
    out.y -= 7.0;
    // The answer first.
    const bool good = report.worst <= 1.0;
    out.box(Pages::kLeft, out.y - 2.6, Pages::kRight, out.y + 5.0, good ? 0xe4f2e7 : 0xf9e3e6);
    out.text(Pages::kLeft + 3.0, report.verdict, 3.0, 0, good ? kGood : kBad);
    out.text(Pages::kRight - 3.0, report.useHeading + " " + percentText(report.worst), 3.0, 2, good ? kGood : kBad);
    out.y -= 8.0;
    if (drawing != nullptr && builder != nullptr) putPicture(out, *drawing, *builder);
    for (const core::ReportFigure& figure : report.figures) {
        std::vector<DrawingItem> items;
        const double high = figureItems(figure, Pages::kLeft, 0.0, Pages::kRight - Pages::kLeft, 72.0, items);
        if (high <= 0.0) continue;
        out.need(high + 12.0);
        out.text(Pages::kLeft, figure.caption, 2.3, 0, kGrey);
        out.y -= 2.0;
        for (DrawingItem& item : items) {
            for (auto& p : item.points) p[1] += out.y - high;
            out.pages.back().items.push_back(std::move(item));
        }
        out.y -= high + 7.0;
    }

    const auto heading = [&](const std::string& text) {
        out.need(kPitch * 3.0 + 4.0);
        out.y -= 3.0;
        out.text(Pages::kLeft, text, 3.0);
        out.line(Pages::kLeft, Pages::kRight, out.y - 1.6, 0.25);
        out.y -= 6.2;
    };
    for (const core::ReportSection& section : report.sections) {
        heading(section.heading);
        for (const core::ReportLine& line : section.lines) {
            // A value too wide for its column begins further left; a text wraps before the symbol.
            const double valueLeft = valueAt - textWidthOf(line.value, kText);
            const double symbolLeft = std::min(symbolAt, valueLeft - textWidthOf(line.symbol, kText) - 3.0);
            const auto words = wrapped(line.text, kText, (line.symbol.empty() ? std::max(valueLeft - 3.0, 60.0) : symbolLeft - 2.0) - Pages::kLeft);
            out.need(kPitch * static_cast<double>(words.size()));
            out.text(symbolLeft, line.symbol, kText);
            out.text(valueAt, line.value, kText, 2);
            out.text(unitAt, line.unit, kText);
            out.text(clauseAt, line.clause, std::min(kText, kText * (Pages::kRight - clauseAt) / std::max(textWidthOf(line.clause, kText), 1.0)), 0, kGrey);
            for (const std::string& word : words) {
                out.text(Pages::kLeft, word, kText);
                out.y -= kPitch;
            }
        }
    }

    const double actingAt = 106.0, resistanceAt = 128.0, checkUnitAt = 130.0, useAt = 156.0;
    const auto checksHead = [&] {
        heading(report.checksHeading);
        out.text(actingAt, report.actingHeading, 2.0, 2, kGrey);
        out.text(resistanceAt, report.resistanceHeading, 2.0, 2, kGrey);
        out.text(useAt, report.useHeading, 2.0, 2, kGrey);
        out.text(clauseAt - 9.0, report.clauseHeading, 2.0, 0, kGrey);
        out.y -= kPitch;
    };
    checksHead();
    for (const core::ReportCheck& check : report.checks) {
        const auto words = wrapped(check.text, kText, actingAt - 16.0 - Pages::kLeft);
        out.need(kPitch * static_cast<double>(words.size()));
        const int colour = check.use <= 1.0 ? kGood : kBad;
        out.text(actingAt, check.acting, kText, 2);
        out.text(resistanceAt, check.resistance, kText, 2);
        out.text(checkUnitAt, check.unit, kText);
        out.text(useAt, percentText(check.use), kText, 2, colour);
        const double room = Pages::kRight - clauseAt + 9.0;
        out.text(clauseAt - 9.0, check.clause, std::min(kText, kText * room / std::max(textWidthOf(check.clause, kText), 1.0)), 0, kGrey);
        for (const std::string& word : words) {
            out.text(Pages::kLeft, word, kText);
            out.y -= kPitch;
        }
    }
    if (!report.notes.empty()) {
        heading(report.notesHeading);
        for (const std::string& note : report.notes) {
            const auto words = wrapped(note, kText, Pages::kRight - Pages::kLeft - 4.0);
            out.need(kPitch * static_cast<double>(words.size()));
            out.text(Pages::kLeft, "-", kText);
            for (const std::string& word : words) {
                out.text(Pages::kLeft + 4.0, word, kText);
                out.y -= kPitch;
            }
        }
    }
    for (std::size_t i = 0; i < out.pages.size(); ++i) {
        DrawingItem foot;
        foot.kind = DrawingItem::Kind::Text;
        foot.pen = DrawingItem::Pen::Text;
        foot.points = {{Pages::kRight, 11.0}};
        foot.text = report.page + " " + std::to_string(i + 1) + " / " + std::to_string(out.pages.size());
        foot.height = 2.2;
        foot.align = 2;
        foot.colour = kGrey;
        out.pages[i].items.push_back(foot);
        foot.points = {{Pages::kLeft, 11.0}};
        foot.align = 0;
        foot.text = "ctrl3CAD";
        out.pages[i].items.push_back(std::move(foot));
    }
    return std::move(out.pages);
}

}  // namespace ctrl3d::geom
