// Dimensions, notes and centre marks on a sheet (ISO 129-1, ASME Y14.5 in how they are drawn).
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "ctrl3d/geom/DrawingModel.h"

namespace ctrl3d::geom {
namespace {

using Item = DrawingItem;
using Pen = DrawingItem::Pen;
using core::Annotation;
using core::AnnotationKind;
using core::Point2;
using Vec = std::array<double, 2>;
constexpr double kPi = 3.14159265358979323846;

Vec add(Vec a, Vec b) { return {a[0] + b[0], a[1] + b[1]}; }
Vec sub(Vec a, Vec b) { return {a[0] - b[0], a[1] - b[1]}; }
Vec mul(Vec a, double k) { return {a[0] * k, a[1] * k}; }
double dot(Vec a, Vec b) { return a[0] * b[0] + a[1] * b[1]; }
double length(Vec a) { return std::hypot(a[0], a[1]); }
Vec unit(Vec a) {
    const double l = length(a);
    return l > 1e-12 ? Vec{a[0] / l, a[1] / l} : Vec{1.0, 0.0};
}
Vec normal(Vec a) { return {-a[1], a[0]}; }

// The width of a text on the paper, near enough for placing it: by the font's widths.
double textWidth(const std::string& text, double height) {
    // Helvetica's widths (thousandths of its size; the size is the height / 0.718, as written out),
    // from the space to the tilde; others as a wide letter.
    static constexpr short kWidths[95] = {
        278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556,
        556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778,
        722, 278, 500, 667, 556, 833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278,
        278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556,
        556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584};
    double width = 0.0;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if ((c & 0xC0) == 0x80) {
            continue;  // inside a character of more bytes
        }
        width += (c >= 32 && c < 127 ? kWidths[c - 32] : 778) / 1000.0;
    }
    return width / 0.718 * height;
}

// Text turned with a line so that it reads from below or from the right: degrees in (-90, 90].
double readable(Vec direction) {
    double angle = std::atan2(direction[1], direction[0]) * 180.0 / kPi;
    if (angle > 90.0 + 1e-6) {
        angle -= 180.0;
    } else if (angle <= -90.0 + 1e-6) {
        angle += 180.0;
    }
    return angle;
}

class Painter {
public:
    Painter(SheetPicture& picture, const Annotation& annotation, const core::DrawingStyle& style,
            core::DrawingStandard standard)
        : m_picture(picture), m_annotation(annotation), m_style(style), m_standard(standard) {}

    void line(Vec a, Vec b) {
        Item item;
        item.kind = Item::Kind::Line;
        item.pen = Pen::Thin;
        item.points = {a, b};
        push(std::move(item));
    }

    // The end of a dimension line at 'tip', the line coming in along 'direction': an arrowhead
    // (filled or open), an oblique stroke or a dot, as the sheet has it.
    void arrow(Vec tip, Vec direction) {
        const Vec d = unit(direction), n = normal(d);
        const Vec back = sub(tip, mul(d, m_style.arrowLength));
        if (m_style.arrow == core::DrawingStyle::Arrow::Open) {
            line(tip, add(back, mul(n, m_style.arrowHalfWidth * 1.2)));
            line(tip, sub(back, mul(n, m_style.arrowHalfWidth * 1.2)));
            return;
        }
        if (m_style.arrow == core::DrawingStyle::Arrow::Stroke) {
            // 45 degrees across the line, as long as an arrowhead.
            const Vec slant = unit(add(d, n));
            const double half = m_style.arrowLength / 2.0;
            Item item;
            item.kind = Item::Kind::Line;
            item.pen = Pen::Visible;
            item.points = {sub(tip, mul(slant, half)), add(tip, mul(slant, half))};
            push(std::move(item));
            return;
        }
        if (m_style.arrow == core::DrawingStyle::Arrow::Dot) {
            dot(tip, m_style.arrowLength / 4.0);
            return;
        }
        Item item;
        item.kind = Item::Kind::Polyline;
        item.pen = Pen::Thin;
        item.filled = true;
        item.points = {tip, add(back, mul(n, m_style.arrowHalfWidth)), sub(back, mul(n, m_style.arrowHalfWidth)), tip};
        push(std::move(item));
    }

    // A thin chain line (a centre line).
    void centreLine(Vec a, Vec b) {
        Item item;
        item.kind = Item::Kind::Line;
        item.pen = Pen::Centre;
        item.points = {a, b};
        push(std::move(item));
    }

    // A dashed thin line (a welding symbol's identification line).
    void dashed(Vec a, Vec b) {
        Item item;
        item.kind = Item::Kind::Line;
        item.pen = Pen::Hidden;
        item.points = {a, b};
        push(std::move(item));
    }

    // A closed outline, filled or not.
    void polygon(std::vector<Vec> points, bool filled) {
        if (points.empty()) {
            return;
        }
        Item item;
        item.kind = Item::Kind::Polyline;
        item.pen = Pen::Thin;
        item.filled = filled;
        points.push_back(points.front());
        item.points = std::move(points);
        push(std::move(item));
    }

    // An open line through the points.
    void polyline(std::vector<Vec> points) {
        if (points.size() < 2) {
            return;
        }
        Item item;
        item.kind = Item::Kind::Polyline;
        item.pen = Pen::Thin;
        item.points = std::move(points);
        push(std::move(item));
    }

    // A small filled disc: the end of a leader on a part.
    void dot(Vec centre, double radius) {
        Item item;
        item.kind = Item::Kind::Polyline;
        item.pen = Pen::Thin;
        item.filled = true;
        for (int i = 0; i <= 12; ++i) {
            const double a = 2.0 * kPi * i / 12;
            item.points.push_back(add(centre, Vec{radius * std::cos(a), radius * std::sin(a)}));
        }
        push(std::move(item));
    }

    void arc(Vec centre, double radius, double from, double to) {
        Item item;
        item.kind = to - from >= 2.0 * kPi - 1e-9 ? Item::Kind::Circle : Item::Kind::Arc;
        item.pen = Pen::Thin;
        item.centre = centre;
        item.radius = radius;
        item.from = from;
        item.to = to;
        const int parts = 24;
        for (int i = 0; i <= parts; ++i) {
            const double a = from + (to - from) * i / parts;
            grow(add(centre, Vec{radius * std::cos(a), radius * std::sin(a)}));
        }
        push(std::move(item), false);
    }

    void text(Vec at, const std::string& words, double height, int align, int valign, double angle) {
        Item item;
        item.kind = Item::Kind::Text;
        item.pen = Pen::Text;
        item.points = {at};
        item.text = words;
        item.height = height;
        item.align = align;
        item.valign = valign;
        item.angle = angle;
        // Its box, for picking.
        const double w = textWidth(words, height);
        const double a = angle * kPi / 180.0;
        const Vec along{std::cos(a), std::sin(a)}, up = normal(along);
        const double x0 = align == 1 ? -w / 2.0 : align == 2 ? -w : 0.0;
        const double y0 = valign == 1 ? -height / 2.0 : valign == 2 ? -height : 0.0;
        for (const double x : {x0, x0 + w}) {
            for (const double y : {y0 - 0.5, y0 + height + 0.5}) {
                grow(add(at, add(mul(along, x), mul(up, y))));
            }
        }
        push(std::move(item), false);
    }

    // The value of the dimension, its tolerance and the box of a basic dimension, written from
    // 'at' (the middle of its foot) along 'angle'.
    void value(Vec at, double angle, int valign) {
        const double h = m_style.textHeight;
        const std::string main = core::dimensionText(m_annotation, m_standard);
        const auto stack = core::dimensionStack(m_annotation, m_standard);
        const bool deviation = stack.has_value();
        const bool limits = deviation && m_annotation.tolerance == core::ToleranceKind::Fit &&
                            m_annotation.fitDisplay == core::FitDisplay::Limits;
        const std::string upper = deviation ? (*stack)[0] : std::string();
        const std::string lower = deviation ? (*stack)[1] : std::string();
        const double small = h * (limits ? 0.8 : 0.7);
        const double wMain = main.empty() ? 0.0 : textWidth(main, h);
        const double gap = main.empty() ? 0.0 : 0.8;
        const double wTol = deviation ? std::max(textWidth(upper, small), textWidth(lower, small)) + gap : 0.0;
        const double total = wMain + wTol;
        const double a = angle * kPi / 180.0;
        const Vec along{std::cos(a), std::sin(a)}, up = normal(along);
        // valign 0: the foot on 'at'; 1: the middle on it.
        const double lift = valign == 1 ? -h / 2.0 : 0.0;
        const Vec start = add(at, add(mul(along, -total / 2.0), mul(up, lift)));
        if (!main.empty()) {
            text(start, main, h, 0, 0, angle);
        }
        if (deviation) {
            const Vec tol = add(start, mul(along, wMain + gap));
            // The lower deviation a little under the value's foot, the upper over it (ISO 129-1);
            // limits of size one over the other (ISO 14405-1).
            text(add(tol, mul(up, limits ? h * 0.55 : h * 0.6)), upper, small, 0, 0, angle);
            text(add(tol, mul(up, limits ? -h * 0.45 : -h * 0.35)), lower, small, 0, 0, angle);
        }
        if (m_annotation.tolerance == core::ToleranceKind::Basic) {
            const Vec p0 = add(start, add(mul(along, -1.0), mul(up, -1.0)));
            const Vec p1 = add(p0, mul(along, wMain + 2.0));
            const Vec p2 = add(p1, mul(up, h + 2.0));
            const Vec p3 = add(p0, mul(up, h + 2.0));
            Item item;
            item.kind = Item::Kind::Polyline;
            item.pen = Pen::Thin;
            item.points = {p0, p1, p2, p3, p0};
            push(std::move(item));
        }
    }

    // How wide and high the value is written.
    std::array<double, 2> valueSize() const {
        const double h = m_style.textHeight;
        const std::string main = core::dimensionText(m_annotation, m_standard);
        double w = main.empty() ? 0.0 : textWidth(main, h);
        if (const auto stack = core::dimensionStack(m_annotation, m_standard)) {
            const double small = h * (m_annotation.tolerance == core::ToleranceKind::Fit && m_annotation.fitDisplay == core::FitDisplay::Limits ? 0.8 : 0.7);
            w += std::max(textWidth((*stack)[0], small), textWidth((*stack)[1], small)) + (main.empty() ? 0.0 : 0.8);
        }
        return {w + (m_annotation.tolerance == core::ToleranceKind::Basic ? 2.0 : 0.0), h};
    }

    void finish() {
        if (m_seen) {
            m_picture.annotations[m_annotation.id] = {m_box[0] - 1.0, m_box[1] - 1.0, m_box[2] + 1.0, m_box[3] + 1.0};
        }
    }

private:
    void grow(Vec p) {
        if (!m_seen) {
            m_box = {p[0], p[1], p[0], p[1]};
            m_seen = true;
        } else {
            m_box = {std::min(m_box[0], p[0]), std::min(m_box[1], p[1]), std::max(m_box[2], p[0]),
                     std::max(m_box[3], p[1])};
        }
    }
    void push(Item item, bool measure = true) {
        if (measure) {
            for (const Vec& p : item.points) {
                grow(p);
            }
        }
        if (m_pen && item.pen != Pen::Text && !item.filled) {
            item.pen = *m_pen;
        }
        item.layer = !m_annotation.layer.empty()                           ? m_annotation.layer
                     : !m_ownLayer.empty()                                 ? m_ownLayer
                     : m_annotation.kind == core::AnnotationKind::CentreLine ? "CENTER"
                     : m_annotation.kind == core::AnnotationKind::WeldBead ? "WELDS"
                     : m_annotation.kind == core::AnnotationKind::Sketch   ? "SKETCH"
                                                                           : "DIMENSIONS";
        item.colour = m_annotation.colour >= 0 ? m_annotation.colour : m_ownColour;
        if (m_annotation.lineWidth > 0.0 && item.pen != Pen::Text) {
            item.width = m_annotation.lineWidth;
        } else if (m_ownWidth > 0.0 && item.pen != Pen::Text) {
            item.width = m_ownWidth;
        }
        item.view = m_annotation.view;
        item.annotation = m_annotation.id;
        m_picture.items.push_back(std::move(item));
    }

public:
    // Lines drawn from here on in this pen instead of their own.
    void usePen(Pen pen) { m_pen = pen; }
    // What is drawn from here on goes on this layer, in this colour and width (an underlay's own,
    // unless the annotation has its own).
    void useOwn(const std::string& layer, int colour, double width) {
        m_ownLayer = layer;
        m_ownColour = colour;
        m_ownWidth = width;
    }

private:
    std::string m_ownLayer;
    int m_ownColour = -1;
    double m_ownWidth = 0.0;
    std::optional<Pen> m_pen;
    SheetPicture& m_picture;
    const Annotation& m_annotation;
    const core::DrawingStyle& m_style;
    core::DrawingStandard m_standard;
    std::array<double, 4> m_box{};
    bool m_seen = false;
};

// A dimension line between d1 and d2 with its arrows and value. 'shown' is where the value goes
// along it (past an end: the line runs out to it).
void dimensionLine(Painter& paint, const core::DrawingStyle& style, Vec d1, Vec d2, Vec placed) {
    const double len = length(sub(d2, d1));
    const Vec e = unit(sub(d2, d1));
    const Vec n = normal(e);
    const auto [w, h] = paint.valueSize();
    double t = dot(sub(placed, d1), e);
    const bool inside = t >= 0.0 && t <= len;
    if (inside) {
        t = len / 2.0;
    }
    // Arrows inside when there is room for both and the value, else outside pointing in.
    const bool roomy = len >= 2.0 * style.arrowLength + 1.0 &&
                       (!style.textAlongLine ? len >= 2.0 * style.arrowLength + w + 2.0 : true);
    double lo = 0.0, hi = len;
    if (roomy) {
        paint.arrow(d1, mul(e, -1.0));
        paint.arrow(d2, e);
    } else {
        paint.arrow(d1, e);
        paint.arrow(d2, mul(e, -1.0));
        lo = -style.arrowLength - 2.0;
        hi = len + style.arrowLength + 2.0;
        if (inside && !style.textAlongLine) {
            // ASME, no room between the arrows: the value beside them.
            t = hi + w / 2.0 + 1.0;
        }
    }
    const double textHalf = style.textAlongLine ? w / 2.0 : w / 2.0 + 1.0;
    if (!inside || !roomy) {
        lo = std::min(lo, t - (style.textAlongLine ? textHalf : 0.0));
        hi = std::max(hi, t + (style.textAlongLine ? textHalf : 0.0));
    }
    const Vec at = add(d1, mul(e, t));
    if (style.textAlongLine) {
        paint.line(add(d1, mul(e, lo)), add(d1, mul(e, hi)));
        const double angle = readable(e);
        const double a = angle * kPi / 180.0;
        const Vec up = normal(Vec{std::cos(a), std::sin(a)});
        paint.value(add(at, mul(up, style.textGap)), angle, 0);
    } else {
        // Level text in a break of the line: how far along the line its box reaches.
        const double reach =
            std::min(std::abs(e[0]) > 1e-9 ? (w / 2.0 + 1.0) / std::abs(e[0]) : 1e9,
                     std::abs(e[1]) > 1e-9 ? (h / 2.0 + 1.0) / std::abs(e[1]) : 1e9);
        if (t - reach > lo) {
            paint.line(add(d1, mul(e, lo)), add(d1, mul(e, std::min(hi, t - reach))));
        }
        if (t + reach < hi) {
            paint.line(add(d1, mul(e, std::max(lo, t + reach))), add(d1, mul(e, hi)));
        }
        paint.value(at, 0.0, 1);
    }
    (void)n;
}

void extensionLine(Painter& paint, const core::DrawingStyle& style, Vec from, Vec to) {
    const Vec d = sub(to, from);
    const double l = length(d);
    if (l <= style.extensionGap + 1e-6) {
        return;
    }
    const Vec u = mul(d, 1.0 / l);
    paint.line(add(from, mul(u, style.extensionGap)), add(to, mul(u, style.extensionOver)));
}

// A leader's end: a level shoulder from 'at' away from 'from' with the value (or text) on it.
void shoulder(Painter& paint, const core::DrawingStyle& style, Vec at, Vec from, const std::array<double, 2>& size) {
    const double side = at[0] >= from[0] ? 1.0 : -1.0;
    const double run = size[0] + 2.0;
    const Vec end = add(at, Vec{side * run, 0.0});
    paint.line(at, end);
    const Vec middle = add(at, Vec{side * run / 2.0, 0.0});
    if (style.textAlongLine) {
        paint.value(add(middle, Vec{0.0, style.textGap}), 0.0, 0);
    } else {
        paint.value(add(middle, Vec{0.0, style.textGap}), 0.0, 0);
    }
}

void drawLinear(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec p1 = frame.toPaper(a.points[0]), p2 = frame.toPaper(a.points[1]);
    const Vec q = frame.toPaper(a.place);
    const Vec u = a.kind == AnnotationKind::Horizontal ? Vec{1.0, 0.0}
                  : a.kind == AnnotationKind::Vertical ? Vec{0.0, 1.0}
                                                       : unit(sub(p2, p1));
    const Vec n = normal(u);
    const Vec d1 = add(p1, mul(n, dot(sub(q, p1), n)));
    const Vec d2 = add(p2, mul(n, dot(sub(q, p2), n)));
    extensionLine(paint, style, p1, d1);
    extensionLine(paint, style, p2, d2);
    if (length(sub(d2, d1)) < 1e-6) {
        return;
    }
    dimensionLine(paint, style, d1, d2, q);
}

void drawCircular(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec c = frame.toPaper(a.centre);
    const double r = a.radius * frame.scale;
    const Vec q = frame.toPaper(a.place);
    Vec d = sub(q, c);
    if (length(d) < 1e-9) {
        d = {1.0, 1.0};
    }
    d = unit(d);
    const Vec on = add(c, mul(d, r));
    const bool outside = length(sub(q, c)) > r + 1e-6;
    const auto size = paint.valueSize();
    if (a.kind == AnnotationKind::Radius) {
        if (outside) {
            // From the centre (short radii) or from near the arc out to the place.
            paint.line(r < 30.0 ? c : add(c, mul(d, r * 0.6)), q);
            paint.arrow(on, d);
            shoulder(paint, style, q, c, size);
        } else {
            paint.line(c, on);
            paint.arrow(on, d);
            const double angle = style.textAlongLine ? readable(d) : 0.0;
            const double ar = angle * kPi / 180.0;
            paint.value(add(q, mul(normal(Vec{std::cos(ar), std::sin(ar)}), style.textGap)), angle, style.textAlongLine ? 0 : 1);
        }
        return;
    }
    const Vec other = sub(c, mul(d, r));
    if (outside) {
        paint.line(other, q);
        paint.arrow(on, d);
        paint.arrow(other, mul(d, -1.0));
        // Arrows pointing out from inside need room: small holes get them from outside.
        shoulder(paint, style, q, c, size);
    } else {
        dimensionLine(paint, style, other, on, q);
    }
}

void drawAngle(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    Point2 vertex;
    const auto rays = core::angleRays(a, &vertex);
    if (!rays) {
        return;
    }
    const Vec v = frame.toPaper(vertex), q = frame.toPaper(a.place);
    const Vec r1{(*rays)[0].x, (*rays)[0].y}, r2{(*rays)[1].x, (*rays)[1].y};
    const double radius = std::max(length(sub(q, v)), 2.0 * style.arrowLength);
    double a1 = std::atan2(r1[1], r1[0]), a2 = std::atan2(r2[1], r2[0]);
    // Counter-clockwise from the first ray to the second, the short way.
    const bool turned = r1[0] * r2[1] - r1[1] * r2[0] < 0.0;
    if (turned) {
        std::swap(a1, a2);
    }
    while (a2 < a1) {
        a2 += 2.0 * kPi;
    }
    // Extension lines along each ray from past the edge out to the arc.
    for (int i = 0; i < 2; ++i) {
        const Vec ray = i == 0 ? r1 : r2;
        double reach = 0.0;
        for (int k = 0; k < 2; ++k) {
            const Vec p = frame.toPaper(a.points[static_cast<std::size_t>(2 * i + k)]);
            reach = std::max(reach, dot(sub(p, v), ray));
        }
        if (radius > reach + style.extensionGap) {
            paint.line(add(v, mul(ray, reach + style.extensionGap)), add(v, mul(ray, radius + style.extensionOver)));
        }
    }
    paint.arc(v, radius, a1, a2);
    const Vec s{std::cos(a1), std::sin(a1)}, e{std::cos(a2), std::sin(a2)};
    paint.arrow(add(v, mul(s, radius)), Vec{s[1], -s[0]});
    paint.arrow(add(v, mul(e, radius)), Vec{-e[1], e[0]});
    const double mid = (a1 + a2) / 2.0;
    const Vec m{std::cos(mid), std::sin(mid)};
    if (style.textAlongLine) {
        const double angle = readable(Vec{-m[1], m[0]});
        const double ar = angle * kPi / 180.0;
        const Vec up = normal(Vec{std::cos(ar), std::sin(ar)});
        // Over the arc, on the side away from the vertex.
        const double away = dot(up, m) >= 0.0 ? style.textGap : -style.textGap - style.textHeight;
        paint.value(add(add(v, mul(m, radius)), mul(up, away)), angle, 0);
    } else {
        const auto size = paint.valueSize();
        paint.value(add(v, mul(m, radius + size[1] / 2.0 + 1.5 + std::abs(m[0]) * size[0] / 2.0)), 0.0, 1);
    }
}

// Widths of Helvetica (thousandths of the font size) for ASCII 32..126, to set text and drawn
// signs side by side.
const int kHelveticaWidths[95] = {278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278,
                                  556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556,
                                  1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778,
                                  667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556,
                                  333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556,
                                  556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584};

// How wide text of capital height 'h' is set (the font size about h / 0.7).
double setWidth(const std::string& text, double h) {
    double sum = 0.0;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if ((c & 0xC0) == 0x80) {
            continue;
        }
        sum += c >= 32 && c < 127 ? kHelveticaWidths[c - 32] : 667;
    }
    return sum / 1000.0 * h / 0.7;
}

// The signs of hole callouts no font of the exports has, drawn: depth (↧), counterbore (⌴),
// countersink (⌵). A line of text with them: its pieces and the signs one after another.
bool drawnSign(const std::string& text, std::size_t at, int& sign) {
    static const char* const signs[] = {"\xE2\x86\xA7", "\xE2\x8C\xB4", "\xE2\x8C\xB5"};
    for (int i = 0; i < 3; ++i) {
        if (text.compare(at, 3, signs[i]) == 0) {
            sign = i;
            return true;
        }
    }
    return false;
}

void signedLine(Painter& paint, Vec at, const std::string& line, double h, int align) {
    struct Piece {
        std::string text;
        int sign = -1;
    };
    std::vector<Piece> pieces(1);
    for (std::size_t i = 0; i < line.size();) {
        int sign = -1;
        if (drawnSign(line, i, sign)) {
            pieces.push_back({std::string(), sign});
            pieces.push_back({});
            i += 3;
        } else {
            pieces.back().text += line[i];
            ++i;
        }
    }
    const double signWidth = 0.95 * h;
    double total = 0.0;
    for (const Piece& piece : pieces) {
        total += piece.sign >= 0 ? signWidth : setWidth(piece.text, h);
    }
    double x = align == 2 ? at[0] - total : align == 1 ? at[0] - total / 2.0 : at[0];
    const double y = at[1];
    for (const Piece& piece : pieces) {
        if (piece.sign < 0) {
            if (!piece.text.empty()) {
                paint.text({x, y}, piece.text, h, 0, 0, 0.0);
            }
            x += setWidth(piece.text, h);
            continue;
        }
        const auto p = [&](double u, double v) { return Vec{x + u * h, y + v * h}; };
        if (piece.sign == 0) {  // depth: a bar and an arrow down from it
            paint.line(p(0.15, 1.0), p(0.75, 1.0));
            paint.line(p(0.45, 1.0), p(0.45, 0.0));
            paint.line(p(0.45, 0.0), p(0.2, 0.35));
            paint.line(p(0.45, 0.0), p(0.7, 0.35));
        } else if (piece.sign == 1) {  // counterbore: a cup
            paint.line(p(0.1, 0.85), p(0.1, 0.1));
            paint.line(p(0.1, 0.1), p(0.8, 0.1));
            paint.line(p(0.8, 0.1), p(0.8, 0.85));
        } else {  // countersink: a V
            paint.line(p(0.05, 0.9), p(0.45, 0.05));
            paint.line(p(0.45, 0.05), p(0.85, 0.9));
        }
        x += signWidth;
    }
}

bool hasDrawnSign(const std::string& line) {
    int sign = -1;
    for (std::size_t i = 0; i + 2 < line.size(); ++i) {
        if (drawnSign(line, i, sign)) {
            return true;
        }
    }
    return false;
}

void drawNote(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec q = frame.toPaper(a.place);
    std::vector<std::string> lines;
    std::string rest = a.text.empty() ? std::string("?") : a.text;
    for (std::size_t cut = rest.find('\n'); cut != std::string::npos; cut = rest.find('\n')) {
        lines.push_back(rest.substr(0, cut));
        rest = rest.substr(cut + 1);
    }
    lines.push_back(rest);
    const double h = style.textHeight, pitch = h * 1.6;
    double width = 0.0;
    for (const std::string& line : lines) {
        width = std::max(width, textWidth(line, h));
    }
    int align = 0;
    Vec at = q;
    if (!a.points.empty()) {
        const Vec tip = frame.toPaper(a.points[0]);
        const double side = q[0] >= tip[0] ? 1.0 : -1.0;
        paint.line(tip, q);
        paint.arrow(tip, sub(tip, q));
        const Vec end = add(q, Vec{side * 3.0, 0.0});
        paint.line(q, end);
        at = add(end, Vec{side * 1.0, 0.0});
        align = side > 0.0 ? 0 : 2;
    }
    // The first line level with the shoulder, the others below it.
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const Vec where = add(at, Vec{0.0, -h / 2.0 - pitch * static_cast<double>(i)});
        if (hasDrawnSign(lines[i])) {
            signedLine(paint, where, lines[i], h, align);
        } else {
            paint.text(where, lines[i], h, align, 0, 0.0);
        }
    }
    (void)width;
}

// The surface texture symbol (ISO 1302 / ISO 21920-1): a 60-degree V with its tip on the surface,
// a short leg and a long one, closed by a bar when material is to be removed, with a circle in it
// when it must not be; the requirement under a line drawn on from the long leg.
void drawSurface(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec tip = frame.toPaper(a.place);
    const double h = style.textHeight, h1 = 1.4 * h, h2 = 3.0 * h;
    const double run = 1.0 / std::tan(60.0 * kPi / 180.0);  // across per unit up
    const Vec shortEnd = add(tip, Vec{-h1 * run, h1});
    const Vec longEnd = add(tip, Vec{h2 * run, h2});
    paint.line(tip, shortEnd);
    paint.line(tip, longEnd);
    if (a.process == core::SurfaceProcess::RemoveMaterial) {
        paint.line(shortEnd, add(tip, Vec{h1 * run, h1}));
    } else if (a.process == core::SurfaceProcess::KeepMaterial) {
        // A circle touching both legs: its centre c above the tip is c/2 from each.
        const double r = h1 * 0.4;
        paint.arc(add(tip, Vec{0.0, 2.0 * r}), r, 0.0, 2.0 * kPi);
    }
    if (!a.text.empty()) {
        const double w = textWidth(a.text, h);
        const double foot = h2 - h - 1.0;
        const double start = tip[0] + (foot + h) * run + 1.0;  // clear of the leg at the text's top
        paint.line(longEnd, Vec{std::max(longEnd[0], start + w + 1.0), longEnd[1]});
        paint.text(Vec{start, tip[1] + foot}, a.text, h, 0, 0, 0.0);
    }
    if (!a.points.empty()) {
        const Vec from = frame.toPaper(a.points[0]);
        if (length(sub(from, tip)) > 0.5) {
            paint.line(from, tip);
            paint.arrow(from, sub(from, tip));
        }
    }
}

// An item number in a circle with a leader ending in a dot on the part (ISO 6433).
void drawBalloon(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec c = frame.toPaper(a.place);
    const double h = style.textHeight;
    double r = std::max(2.0 * h, textWidth(a.text, h) / 2.0 + 1.5);
    for (const std::string& more : a.stack) {
        r = std::max(r, textWidth(more, h) / 2.0 + 1.5);  // all alike
    }
    paint.arc(c, r, 0.0, 2.0 * kPi);
    paint.text(c, a.text.empty() ? std::string("?") : a.text, h, 1, 1, 0.0);
    // Stacked: the others touching it in a row, the leader from the first (ISO 6433).
    const Vec way = a.stackSide == 1 ? Vec{0.0, -1.0} : a.stackSide == 2 ? Vec{-1.0, 0.0} : a.stackSide == 3 ? Vec{0.0, 1.0} : Vec{1.0, 0.0};
    for (std::size_t i = 0; i < a.stack.size(); ++i) {
        const Vec at = add(c, mul(way, 2.0 * r * static_cast<double>(i + 1)));
        paint.arc(at, r, 0.0, 2.0 * kPi);
        paint.text(at, a.stack[i].empty() ? std::string("?") : a.stack[i], h, 1, 1, 0.0);
    }
    if (!a.points.empty()) {
        const Vec tip = frame.toPaper(a.points[0]);
        const Vec d = sub(tip, c);
        if (length(d) > r + 0.5) {
            paint.line(add(c, mul(unit(d), r)), tip);
            paint.dot(tip, 0.6);
        }
    }
}

// The holes of a view tagged by size (A1, A2 ... for the smallest, B1 ... for the next) and a table
// of where each lies from the origin and how big it is, for drilling or a CNC.
void drawHoleTable(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame,
                   const ProjectedView& view, core::DrawingStandard numbers, const std::array<std::string, 4>& captions) {
    // The whole circles seen, the smallest round each middle (the hole, not its counterbore).
    struct Hole {
        core::Point2 centre;
        double radius;
    };
    std::vector<Hole> holes;
    for (const ProjectedEdge& edge : view.edges) {
        if (!edge.round || edge.to - edge.from < 2.0 * kPi - 1e-6 || edge.kind != ProjectedEdge::Kind::Visible) {
            continue;
        }
        const core::Point2 c{edge.centre[0], edge.centre[1]};
        auto known = std::find_if(holes.begin(), holes.end(),
                                  [&](const Hole& h) { return std::hypot(h.centre.x - c.x, h.centre.y - c.y) < 1e-6; });
        if (known == holes.end()) {
            holes.push_back({c, edge.radius});
        } else {
            known->radius = std::min(known->radius, edge.radius);
        }
    }
    // Not the outline of a round part: the one circle round everything else.
    if (holes.size() > 1) {
        const auto biggest = std::max_element(holes.begin(), holes.end(), [](const Hole& x, const Hole& y) { return x.radius < y.radius; });
        bool round = true;
        for (const Hole& h : holes) {
            round = round && (&h == &*biggest || std::hypot(h.centre.x - biggest->centre.x, h.centre.y - biggest->centre.y) + h.radius <
                                                       biggest->radius);
        }
        if (round) {
            holes.erase(biggest);
        }
    }
    std::sort(holes.begin(), holes.end(), [](const Hole& x, const Hole& y) {
        if (std::abs(x.radius - y.radius) > 1e-6) return x.radius < y.radius;
        if (std::abs(x.centre.x - y.centre.x) > 1e-6) return x.centre.x < y.centre.x;
        return x.centre.y < y.centre.y;
    });
    const core::Point2 origin = a.points.empty() ? core::Point2{view.box[0], view.box[1]} : a.points.front();
    // The origin: a small circle.
    paint.arc(frame.toPaper(origin), 1.5, 0.0, 2.0 * kPi);
    const double h = style.textHeight;
    std::vector<std::array<std::string, 4>> rows{{captions[0], captions[1], captions[2], captions[3]}};
    char letter = 'A';
    int number = 0;
    for (std::size_t i = 0; i < holes.size(); ++i) {
        if (i > 0 && std::abs(holes[i].radius - holes[i - 1].radius) > 1e-6) {
            ++letter;
            number = 0;
        }
        const std::string tag = std::string(1, letter) + std::to_string(++number);
        const auto c = frame.toPaper(holes[i].centre);
        const double r = holes[i].radius * frame.scale;
        paint.text({c[0] + r * 0.72 + 0.8, c[1] + r * 0.72 + 0.8}, tag, h * 0.8, 0, 0, 0.0);
        rows.push_back({tag, core::formatValue(holes[i].centre.x - origin.x, a.decimals, numbers),
                        core::formatValue(holes[i].centre.y - origin.y, a.decimals, numbers),
                        "\xE2\x8C\x80" + core::formatValue(2.0 * holes[i].radius, a.decimals, numbers)});
    }
    // The table, its top left corner at the place.
    const Vec top = frame.toPaper(a.place);
    const std::array<double, 5> columns{0.0, 14.0, 38.0, 62.0, 86.0};
    const double row = 6.0;
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const double y1 = top[1] - r * row, y0 = y1 - row;
        for (const auto& edge : std::vector<std::array<Vec, 2>>{{Vec{top[0], y0}, Vec{top[0] + columns[4], y0}},
                                                                {Vec{top[0], y1}, Vec{top[0] + columns[4], y1}}}) {
            paint.line(edge[0], edge[1]);
        }
        for (int c = 0; c < 5; ++c) {
            paint.line({top[0] + columns[c], y0}, {top[0] + columns[c], y1});
        }
        for (int c = 0; c < 4; ++c) {
            paint.text({top[0] + (columns[c] + columns[c + 1]) / 2.0, (y0 + y1) / 2.0}, rows[r][c],
                       r == 0 ? style.captionHeight * 1.3 : std::min(h, 3.0), 1, 1, 0.0);
        }
    }
}

}  // namespace

double textWidthOf(const std::string& text, double height) { return textWidth(text, height); }

// Ordinate dimensions: a line from each point out to the place's level with its distance from the
// first point written along it; values too close together are moved apart on a jogged line.
void drawOrdinate(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame,
                  core::DrawingStandard numbers) {
    const bool vertical = a.kind == AnnotationKind::OrdinateVertical;
    const int along = vertical ? 1 : 0, across = vertical ? 0 : 1;
    const Vec q = frame.toPaper(a.place);
    struct Mark {
        Vec at;
        double value;
        double shown;  // where the value goes along the row
    };
    std::vector<Mark> marks;
    double middle = 0.0;
    for (const auto& point : a.points) {
        const Vec p = frame.toPaper(point);
        const double v = vertical ? point.y - a.points[0].y : point.x - a.points[0].x;
        marks.push_back({p, std::abs(v) < 1e-9 ? 0.0 : v, p[along]});
        middle += p[across];
    }
    if (marks.empty()) {
        return;
    }
    middle /= static_cast<double>(marks.size());
    const double level = q[across];
    const double d = level >= middle ? 1.0 : -1.0;
    std::vector<std::size_t> order(marks.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
    }
    std::sort(order.begin(), order.end(), [&](std::size_t i, std::size_t j) { return marks[i].shown < marks[j].shown; });
    const double gap = style.textHeight + 1.5;
    for (std::size_t k = 1; k < order.size(); ++k) {
        Mark& m = marks[order[k]];
        m.shown = std::max(m.shown, marks[order[k - 1]].shown + gap);
    }
    const auto at = [&](double a1, double a2) { return vertical ? Vec{a2, a1} : Vec{a1, a2}; };
    for (const Mark& m : marks) {
        const Vec end = at(m.shown, level);
        if (std::abs(m.shown - m.at[along]) < 1e-6) {
            extensionLine(paint, style, m.at, at(m.at[along], level - d * style.extensionOver));
        } else {
            const Vec knee = at(m.at[along], level - d * 5.0);
            extensionLine(paint, style, m.at, at(m.at[along], level - d * (5.0 + style.extensionOver)));
            paint.line(knee, at(m.shown, level - d * 2.5));
            paint.line(at(m.shown, level - d * 2.5), end);
        }
        const std::string words = core::formatValue(m.value, a.decimals, numbers);
        // The origin's value past its small circle.
        const Vec foot = at(m.shown, level + d * (&m == &marks.front() ? 3.0 : 1.0));
        if (vertical) {
            paint.text(foot, words, style.textHeight, d > 0.0 ? 0 : 2, 1, 0.0);
        } else {
            paint.text(foot, words, style.textHeight, d > 0.0 ? 0 : 2, 1, 90.0);
        }
    }
    // The origin: a small circle where its line meets the row.
    paint.arc(at(marks.front().shown, level), 1.0, 0.0, 2.0 * kPi);
}

// The sign of a geometric characteristic drawn in lines round 'c', 'u' about half its height.
void drawCharacteristic(Painter& paint, core::GeometricCharacteristic characteristic, Vec c, double u) {
    using core::GeometricCharacteristic;
    const auto at = [&](double x, double y) { return Vec{c[0] + x * u, c[1] + y * u}; };
    const auto seg = [&](double x0, double y0, double x1, double y1) { paint.line(at(x0, y0), at(x1, y1)); };
    // A small open arrowhead at the end of a line from (x0, y0) to (x1, y1).
    const auto headed = [&](double x0, double y0, double x1, double y1) {
        seg(x0, y0, x1, y1);
        const Vec d = unit(Vec{x1 - x0, y1 - y0}), n = normal(d);
        const Vec tip = at(x1, y1);
        const Vec back = sub(tip, mul(d, 0.55 * u));
        paint.polygon({tip, add(back, mul(n, 0.25 * u)), sub(back, mul(n, 0.25 * u))}, true);
    };
    switch (characteristic) {
        case GeometricCharacteristic::Straightness: seg(-1.0, 0.0, 1.0, 0.0); break;
        case GeometricCharacteristic::Flatness:
            paint.polygon({at(-1.0, -0.5), at(0.5, -0.5), at(1.0, 0.5), at(-0.5, 0.5)}, false);
            break;
        case GeometricCharacteristic::Circularity: paint.arc(c, 0.8 * u, 0.0, 2.0 * kPi); break;
        case GeometricCharacteristic::Cylindricity: {
            paint.arc(c, 0.55 * u, 0.0, 2.0 * kPi);
            const double dx = std::cos(kPi / 3.0), dy = std::sin(kPi / 3.0);
            for (const double side : {-1.0, 1.0}) {
                const double ox = -dy * 0.55 * side, oy = dx * 0.55 * side;
                seg(ox - dx * 1.0, oy - dy * 1.0, ox + dx * 1.0, oy + dy * 1.0);
            }
            break;
        }
        case GeometricCharacteristic::LineProfile: paint.arc(at(0.0, -0.4), 0.85 * u, 0.0, kPi); break;
        case GeometricCharacteristic::SurfaceProfile:
            paint.arc(at(0.0, -0.4), 0.85 * u, 0.0, kPi);
            seg(-0.85, -0.4, 0.85, -0.4);
            break;
        case GeometricCharacteristic::Parallelism:
            seg(-0.75, -0.9, 0.05, 0.9);
            seg(-0.05, -0.9, 0.75, 0.9);
            break;
        case GeometricCharacteristic::Perpendicularity:
            seg(-0.9, -0.8, 0.9, -0.8);
            seg(0.0, -0.8, 0.0, 0.9);
            break;
        case GeometricCharacteristic::Angularity:
            seg(-0.9, -0.8, 0.9, -0.8);
            seg(-0.9, -0.8, -0.9 + 1.8 * std::cos(kPi / 6.0), -0.8 + 1.8 * std::sin(kPi / 6.0));
            break;
        case GeometricCharacteristic::Position:
            paint.arc(c, 0.55 * u, 0.0, 2.0 * kPi);
            seg(-0.95, 0.0, 0.95, 0.0);
            seg(0.0, -0.95, 0.0, 0.95);
            break;
        case GeometricCharacteristic::Concentricity:
            paint.arc(c, 0.35 * u, 0.0, 2.0 * kPi);
            paint.arc(c, 0.85 * u, 0.0, 2.0 * kPi);
            break;
        case GeometricCharacteristic::Symmetry:
            seg(-0.5, 0.45, 0.5, 0.45);
            seg(-0.95, 0.0, 0.95, 0.0);
            seg(-0.5, -0.45, 0.5, -0.45);
            break;
        case GeometricCharacteristic::CircularRunout: headed(-0.6, -0.85, 0.6, 0.85); break;
        case GeometricCharacteristic::TotalRunout:
            headed(-0.9, -0.85, 0.0, 0.85);
            headed(0.0, -0.85, 0.9, 0.85);
            seg(-0.9, -0.85, 0.0, -0.85);
            break;
    }
}

// A geometric tolerance (ISO 1101): its frame of compartments in a row - the sign, the tolerance
// with ⌀ and a circled M or L, the datums - with a leader ending in an arrow on the feature.
void drawGeometric(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame,
                   core::DrawingStandard numbers) {
    const Vec q = frame.toPaper(a.place);
    const double h = style.textHeight, H = 2.0 * h, pad = 0.6 * h;
    const std::string value = core::formatValue(a.upper, a.decimals, numbers);
    const double zone = a.zoneDiameter ? 1.1 * h : 0.0;
    const double circled = a.modifier.empty() ? 0.0 : 1.8 * h;
    std::vector<double> widths{H, pad + zone + textWidth(value, h) + circled + pad};
    for (const std::string& datum : a.datums) {
        widths.push_back(std::max(H, textWidth(datum, h) + 2.0 * pad));
    }
    double total = 0.0;
    for (const double w : widths) {
        total += w;
    }
    const double left = q[0], bottom = q[1] - H / 2.0, top = q[1] + H / 2.0;
    paint.polygon({{left, bottom}, {left + total, bottom}, {left + total, top}, {left, top}}, false);
    double x = left;
    for (std::size_t i = 0; i < widths.size(); ++i) {
        if (i > 0) {
            paint.line({x, bottom}, {x, top});
        }
        const double w = widths[i];
        if (i == 0) {
            drawCharacteristic(paint, a.characteristic, {x + w / 2.0, q[1]}, 0.6 * h);
        } else if (i == 1) {
            double cursor = x + pad;
            if (a.zoneDiameter) {
                // ⌀: a circle struck through.
                const Vec c{cursor + 0.45 * h, q[1]};
                paint.arc(c, 0.38 * h, 0.0, 2.0 * kPi);
                paint.line(add(c, Vec{-0.5 * h, -0.5 * h}), add(c, Vec{0.5 * h, 0.5 * h}));
                cursor += zone;
            }
            paint.text({cursor, q[1]}, value, h, 0, 1, 0.0);
            cursor += textWidth(value, h);
            if (!a.modifier.empty()) {
                const Vec c{cursor + 1.0 * h, q[1]};
                paint.arc(c, 0.6 * h, 0.0, 2.0 * kPi);
                paint.text(c, a.modifier, 0.75 * h, 1, 1, 0.0);
            }
        } else {
            paint.text({x + w / 2.0, q[1]}, a.datums[i - 2], h, 1, 1, 0.0);
        }
        x += w;
    }
    if (!a.points.empty()) {
        const Vec tip = frame.toPaper(a.points[0]);
        Vec from{left, q[1]};
        if (tip[0] > left + total) {
            from = {left + total, q[1]};
        } else if (tip[0] >= left) {
            from = {std::clamp(tip[0], left + H / 2.0, left + total - H / 2.0), tip[1] < q[1] ? bottom : top};
        }
        // Out of the frame square, then bent to the feature.
        const Vec knee = from[1] == q[1] ? Vec{from[0] + (from[0] == left ? -1.0 : 1.0) * 3.0, q[1]} : from;
        if (knee[0] != from[0]) {
            paint.line(from, knee);
        }
        if (length(sub(tip, knee)) > 0.5) {
            paint.line(knee, tip);
            paint.arrow(tip, sub(tip, knee));
        }
    }
}

// A datum feature (ISO 5459): its letter in a square joined to a filled triangle on the feature.
// A welding symbol (ISO 2553 system A; AWS A2.4 when the sheet is ASME): the arrow on the joint,
// the reference line with the size, the weld's symbol and its length for each side, the contour
// over the symbol, a circle for all round, a flag for a site weld and the tail with the process.
// ISO: the arrow side on the solid line, the other side under a dashed line (none when both sides
// are welded); ASME: the arrow side under the line, the other side over it.
void drawWeld(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame,
              core::DrawingStandard standard) {
    using core::WeldKind;
    const double h = style.textHeight, u = 1.2 * h;
    const Vec q = frame.toPaper(a.place);
    const bool asme = standard == core::DrawingStandard::ASME;
    const Vec tip = a.points.empty() ? sub(q, Vec{5.0, 5.0}) : frame.toPaper(a.points[0]);
    const double dir = q[0] >= tip[0] ? 1.0 : -1.0;
    const core::WeldSide& arrowSide = a.weldArrow;
    const core::WeldSide& otherSide = a.weldOther;
    const bool both = arrowSide.kind != WeldKind::None && otherSide.kind != WeldKind::None;
    const double sizeW = std::max(textWidth(arrowSide.size, h), textWidth(otherSide.size, h));
    const double lengthW = std::max(textWidth(arrowSide.length, h), textWidth(otherSide.length, h));
    const double gap = 0.6 * u, half = 0.6 * u;
    const double contents = sizeW + gap + 2.0 * half + gap + lengthW;
    const double run = std::max(contents + 6.0, 6.0 * u);
    const double x0 = dir > 0.0 ? q[0] : q[0] - run, x1 = x0 + run;
    const double xs = x0 + (run - contents) / 2.0 + sizeW + gap + half;
    // The leader with its arrow, and the reference line.
    if (length(sub(tip, q)) > 0.5) {
        paint.line(tip, q);
        paint.arrow(tip, sub(tip, q));
    }
    paint.line({x0, q[1]}, {x1, q[1]});
    const double dashGap = 0.45 * u;
    const bool identification = !asme && !both;
    if (identification) {
        // Dashed just under the line, where the other side's symbol hangs.
        const double inset = dir > 0.0 ? 1.5 : 0.0, outset = dir > 0.0 ? 0.0 : 1.5;
        paint.dashed({x0 + inset, q[1] - dashGap}, {x1 - outset, q[1] - dashGap});
    }
    // The symbol of one side from the line at 'base', 's' +1 drawn upwards, -1 downwards.
    const auto symbol = [&](const core::WeldSide& side, double base, double s) {
        const auto at = [&](double x, double y) { return Vec{xs + x * u, base + s * y * u}; };
        const auto seg = [&](double ax, double ay, double bx, double by) { paint.line(at(ax, ay), at(bx, by)); };
        const auto curve = [&](double cx, double cy, double r, double from, double to) {
            const int parts = 12;
            for (int i = 0; i < parts; ++i) {
                const double t0 = from + (to - from) * i / parts, t1 = from + (to - from) * (i + 1) / parts;
                seg(cx + r * std::cos(t0), cy + r * std::sin(t0), cx + r * std::cos(t1), cy + r * std::sin(t1));
            }
        };
        double top = 1.0;
        switch (side.kind) {
            case WeldKind::None: return;
            case WeldKind::Fillet:
                seg(-0.45, 0.0, -0.45, 0.9);
                seg(-0.45, 0.9, 0.45, 0.0);
                top = 0.9;
                break;
            case WeldKind::SquareButt:
                seg(-0.2, 0.0, -0.2, 0.9);
                seg(0.2, 0.0, 0.2, 0.9);
                top = 0.9;
                break;
            case WeldKind::V:
                seg(-0.5, 1.0, 0.0, 0.0);
                seg(0.0, 0.0, 0.5, 1.0);
                break;
            case WeldKind::Bevel:
                seg(-0.3, 0.0, -0.3, 1.0);
                seg(-0.3, 0.0, 0.3, 1.0);
                break;
            case WeldKind::Y:
                seg(0.0, 0.0, 0.0, 0.4);
                seg(-0.5, 1.0, 0.0, 0.4);
                seg(0.0, 0.4, 0.5, 1.0);
                break;
            case WeldKind::BevelY:
                seg(-0.3, 0.0, -0.3, 1.0);
                seg(-0.3, 0.4, 0.3, 1.0);
                break;
            case WeldKind::U:
                seg(0.0, 0.0, 0.0, 0.35);
                curve(0.0, 0.8, 0.45, kPi, 2.0 * kPi);
                break;
            case WeldKind::J:
                seg(-0.3, 0.0, -0.3, 1.0);
                seg(-0.3, 0.0, -0.3, 0.35);
                curve(-0.3, 0.8, 0.45, 1.5 * kPi, 2.0 * kPi);
                break;
            case WeldKind::Plug:
                seg(-0.5, 0.0, -0.5, 0.6);
                seg(-0.5, 0.6, 0.5, 0.6);
                seg(0.5, 0.6, 0.5, 0.0);
                top = 0.6;
                break;
            case WeldKind::Spot:
                curve(0.0, 0.45, 0.4, 0.0, 2.0 * kPi);
                top = 0.85;
                break;
            case WeldKind::Seam:
                curve(0.0, 0.45, 0.4, 0.0, 2.0 * kPi);
                seg(-0.65, 0.3, 0.65, 0.3);
                seg(-0.65, 0.6, 0.65, 0.6);
                top = 0.85;
                break;
        }
        // The face's contour over the symbol.
        const double c = top + 0.5;
        switch (side.contour) {
            case core::WeldContour::None: break;
            case core::WeldContour::Flat: seg(-0.55, c, 0.55, c); break;
            case core::WeldContour::Convex: curve(0.0, c - 0.45, 0.6, kPi / 2.0 - 1.0, kPi / 2.0 + 1.0); break;
            case core::WeldContour::Concave: curve(0.0, c + 0.55, 0.6, 1.5 * kPi - 1.0, 1.5 * kPi + 1.0); break;
        }
        // The size before the symbol, the length after it.
        const double lift = 0.15 * u;
        if (!side.size.empty()) {
            paint.text({xs - half - gap, base + s * lift}, side.size, h, 2, s > 0.0 ? 0 : 2, 0.0);
        }
        if (!side.length.empty()) {
            paint.text({xs + half + gap, base + s * lift}, side.length, h, 0, s > 0.0 ? 0 : 2, 0.0);
        }
    };
    const double arrowSign = asme ? -1.0 : 1.0;
    symbol(arrowSide, q[1], arrowSign);
    symbol(otherSide, identification ? q[1] - dashGap : q[1], -arrowSign);
    // All round: a circle where the leader meets the line; on site: a flag over it.
    if (a.allAround) {
        paint.arc(q, 0.5 * u, 0.0, 2.0 * kPi);
    }
    if (a.fieldWeld) {
        const Vec foot{q[0], q[1] + (a.allAround ? 0.5 * u : 0.0)};
        const Vec top = add(foot, Vec{0.0, 1.9 * u});
        paint.line(foot, top);
        paint.polygon({top, add(top, Vec{0.0, -0.75 * u}), add(top, Vec{dir * 1.0 * u, -0.375 * u})}, true);
    }
    // The tail at the far end, the process past it.
    if (!a.text.empty()) {
        const double e = dir > 0.0 ? x1 : x0;
        paint.line({e, q[1]}, {e + dir * 0.8 * u, q[1] + 0.8 * u});
        paint.line({e, q[1]}, {e + dir * 0.8 * u, q[1] - 0.8 * u});
        paint.text({e + dir * 1.2 * u, q[1]}, a.text, h, dir > 0.0 ? 0 : 2, 1, 0.0);
    }
}

// A revision mark: the revision's letter in an upright triangle, a thin leader from its side to
// where the drawing was changed.
void drawRevisionMark(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const double h = style.textHeight, side = 2.6 * h;
    const Vec q = frame.toPaper(a.place);
    const double r = side / std::sqrt(3.0);  // from the middle to a corner
    const Vec c{q[0], q[1] + 0.15 * h};
    const Vec top = add(c, Vec{0.0, r}), left = add(c, Vec{-side / 2.0, -r / 2.0}), right = add(c, Vec{side / 2.0, -r / 2.0});
    paint.polygon({left, right, top}, false);
    paint.text({q[0], q[1] - 0.05 * h}, a.text, h * (a.text.size() > 1 ? 0.75 : 1.0), 1, 1, 0.0);
    if (!a.points.empty()) {
        const Vec tip = frame.toPaper(a.points[0]);
        const Vec way = sub(tip, c);
        if (length(way) > r) {
            // Out of the triangle at the inscribed circle, near enough to its sides.
            paint.line(add(c, mul(unit(way), r / 2.0 + 0.2)), tip);
            paint.arrow(tip, way);
        }
    }
}

// Whether an automatic centre mark or line of a view is one it does not draw.
bool hiddenCentre(const core::DrawingView& view, const core::Point2& middle) {
    for (const core::Point2& p : view.hiddenCentres) {
        if (std::hypot(p.x - middle.x, p.y - middle.y) < 1e-3) {
            return true;
        }
    }
    return false;
}

// A centre line by hand: between two points, or along the middle of two edges, past them.
// A sketch drawn by hand on the sheet or a view: in its own line; text in the sheet's lettering.
void drawSketch(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    switch (a.line) {
        case core::PaperLine::Visible: paint.usePen(Pen::Visible); break;
        case core::PaperLine::Thin: paint.usePen(Pen::Thin); break;
        case core::PaperLine::Hidden: paint.usePen(Pen::Hidden); break;
        case core::PaperLine::Centre: paint.usePen(Pen::Centre); break;
        case core::PaperLine::Phantom: paint.usePen(Pen::Phantom); break;
    }
    std::vector<Vec> points;
    for (const Point2& p : a.points) {
        points.push_back(frame.toPaper(p));
    }
    switch (a.shape) {
        case core::SketchShape::Line:
        case core::SketchShape::Polyline:
            if (points.size() >= 3 && a.closed) {
                paint.polygon(points, false);
            } else {
                for (std::size_t i = 0; i + 1 < points.size(); ++i) {
                    paint.line(points[i], points[i + 1]);
                }
            }
            break;
        case core::SketchShape::Rectangle:
            if (points.size() >= 2) {
                const Vec p = points[0], q = points[1];
                paint.polygon({p, Vec{q[0], p[1]}, q, Vec{p[0], q[1]}}, false);
            }
            break;
        case core::SketchShape::Circle:
            if (a.radius > 0.0) {
                paint.arc(frame.toPaper(a.centre), a.radius * frame.scale, 0.0, 2.0 * kPi);
            }
            break;
        case core::SketchShape::Arc:
            if (a.radius > 0.0) {
                double from = a.upper * kPi / 180.0, to = a.lower * kPi / 180.0;
                while (to <= from) {
                    to += 2.0 * kPi;
                }
                paint.arc(frame.toPaper(a.centre), a.radius * frame.scale, from, to);
            }
            break;
        case core::SketchShape::Text: {
            const double height = a.radius > 0.0 ? a.radius : style.textHeight;
            const Vec at = frame.toPaper(a.place);
            // Lines of text one under the other.
            std::vector<std::string> lines;
            std::size_t start = 0;
            while (true) {
                const std::size_t end = a.text.find('\n', start);
                lines.push_back(a.text.substr(start, end == std::string::npos ? std::string::npos : end - start));
                if (end == std::string::npos) {
                    break;
                }
                start = end + 1;
            }
            double wide = 0.0;
            for (std::size_t i = 0; i < lines.size(); ++i) {
                paint.text(Vec{at[0], at[1] - height * 1.6 * static_cast<double>(i)}, lines[i], height, 0, 0, 0.0);
                wide = std::max(wide, textWidthOf(lines[i], height));
            }
            if (a.framed) {
                paint.usePen(Pen::Thin);
                const double low = at[1] - height * 1.6 * static_cast<double>(lines.size() - 1) - height * 0.6;
                paint.polygon({Vec{at[0] - 1.5, low}, Vec{at[0] + wide + 1.5, low}, Vec{at[0] + wide + 1.5, at[1] + height * 1.6},
                               Vec{at[0] - 1.5, at[1] + height * 1.6}},
                              false);
            }
            break;
        }
    }
}

// An underlay: its paths and texts moved to its place, scaled and turned, each on its own layer
// in its colour, line and width.
void drawUnderlay(Painter& paint, const Annotation& a, const ViewFrame& frame) {
    if (!a.underlay) {
        return;
    }
    const double scale = a.radius > 0.0 ? a.radius : 1.0, turn = a.upper * kPi / 180.0;
    const double c = std::cos(turn) * scale, s = std::sin(turn) * scale;
    const auto at = [&](const Point2& p) {
        return frame.toPaper(Point2{a.place.x + c * p.x - s * p.y, a.place.y + s * p.x + c * p.y});
    };
    for (const core::Underlay::Path& path : a.underlay->paths) {
        paint.usePen(path.line == 2 ? Pen::Hidden : path.line == 3 ? Pen::Centre : path.line == 4 ? Pen::Phantom : Pen::Thin);
        paint.useOwn(path.layer.empty() ? std::string("UNDERLAY") : path.layer, path.colour, path.width * scale * frame.scale);
        std::vector<Vec> points;
        points.reserve(path.points.size());
        for (const Point2& p : path.points) {
            points.push_back(at(p));
        }
        if (path.closed && points.size() >= 3) {
            paint.polygon(std::move(points), path.filled);
        } else {
            paint.polyline(std::move(points));
        }
    }
    for (const core::Underlay::Text& text : a.underlay->texts) {
        paint.useOwn(text.layer.empty() ? std::string("UNDERLAY") : text.layer, text.colour, 0.0);
        paint.text(at(text.at), text.text, text.height * scale * frame.scale, text.align, text.valign, text.angle + a.upper);
    }
}

// A weld bead: seen cut, its outline filled; seen from the side, the toe line along the far
// edge and half rings across the bead, one after another along its path like the ripples a
// weld leaves.
void drawWeldBead(Painter& paint, const Annotation& a, const ViewFrame& frame) {
    std::vector<Vec> path;
    for (const Point2& p : a.points) {
        const Vec at = frame.toPaper(p);
        if (path.empty() || length(sub(at, path.back())) > 1e-9) {
            path.push_back(at);
        }
    }
    if (a.weldSection) {
        if (path.size() >= 3) {
            paint.polygon(path, true);
        }
        return;
    }
    if (path.size() < 2) {
        return;
    }
    const double width = std::max(1.0, (a.upper > 0.0 ? a.upper : 4.0) * frame.scale);
    const double half = width / 2.0, step = std::max(0.6, width * 0.45);
    double carried = 0.0;  // how far along the path the next ripple lies past a corner
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const Vec from = path[i], to = path[i + 1];
        const double run = length(sub(to, from));
        const Vec d = unit(sub(to, from));
        Vec n = normal(d);
        if (a.flip) {
            n = mul(n, -1.0);
        }
        // The toe on the far side.
        paint.line(add(from, mul(n, width)), add(to, mul(n, width)));
        double t = carried;
        const double start = std::atan2(-n[1], -n[0]);
        // From the path round the way it runs to the toe: a half circle facing forwards.
        const bool counter = (d[0] * n[1] - d[1] * n[0]) > 0.0;
        for (; t <= run + 1e-9; t += step) {
            const Vec centre = add(add(from, mul(d, t)), mul(n, half));
            if (counter) {
                paint.arc(centre, half, start, start + kPi);
            } else {
                paint.arc(centre, half, start - kPi, start);
            }
        }
        carried = t - run;
    }
}

void drawCentreLine(Painter& paint, const Annotation& a, const ViewFrame& frame) {
    Vec from, to;
    if (a.points.size() >= 4) {
        Vec a0 = frame.toPaper(a.points[0]), a1 = frame.toPaper(a.points[1]);
        Vec b0 = frame.toPaper(a.points[2]), b1 = frame.toPaper(a.points[3]);
        if (length(sub(a1, a0)) < 1e-9 || length(sub(b1, b0)) < 1e-9) {
            return;
        }
        // The second edge the same way round as the first.
        if ((a1[0] - a0[0]) * (b1[0] - b0[0]) + (a1[1] - a0[1]) * (b1[1] - b0[1]) < 0.0) {
            std::swap(b0, b1);
        }
        const Vec m0 = mul(add(a0, b0), 0.5), m1 = mul(add(a1, b1), 0.5);
        const Vec way = unit(sub(m1, m0));
        double t0 = 1e300, t1 = -1e300;
        for (const Vec& p : {a0, a1, b0, b1}) {
            const double t = (p[0] - m0[0]) * way[0] + (p[1] - m0[1]) * way[1];
            t0 = std::min(t0, t);
            t1 = std::max(t1, t);
        }
        from = add(m0, mul(way, t0));
        to = add(m0, mul(way, t1));
    } else if (a.points.size() >= 2) {
        from = frame.toPaper(a.points[0]);
        to = frame.toPaper(a.points[1]);
    } else {
        return;
    }
    const double run = length(sub(to, from));
    if (run < 1e-9) {
        return;
    }
    const Vec way = mul(sub(to, from), 1.0 / run);
    const double past = a.upper > 0.0 ? a.upper : 2.5;
    paint.centreLine(sub(from, mul(way, past)), add(to, mul(way, past)));
}

void drawDatum(Painter& paint, const core::DrawingStyle& style, const Annotation& a, const ViewFrame& frame) {
    const Vec q = frame.toPaper(a.place);
    const double h = style.textHeight, H = 2.0 * h;
    const double half = std::max(H, textWidth(a.text, h) + 1.2 * h) / 2.0;
    paint.polygon({{q[0] - half, q[1] - H / 2.0}, {q[0] + half, q[1] - H / 2.0}, {q[0] + half, q[1] + H / 2.0},
                   {q[0] - half, q[1] + H / 2.0}}, false);
    paint.text(q, a.text.empty() ? std::string("?") : a.text, h, 1, 1, 0.0);
    if (a.points.empty()) {
        return;
    }
    const Vec tip = frame.toPaper(a.points[0]);
    const Vec d = sub(q, tip);
    if (length(d) < 1e-6) {
        return;
    }
    // The leader leaves the square from the side facing the feature.
    const Vec along = unit(d);
    Vec from;
    if (std::abs(along[0]) * H / 2.0 > std::abs(along[1]) * half) {
        from = {q[0] - (along[0] > 0.0 ? half : -half), q[1]};
    } else {
        from = {q[0], q[1] - (along[1] > 0.0 ? H / 2.0 : -H / 2.0)};
    }
    const Vec way = unit(sub(from, tip)), n = normal(way);
    const double side = 0.7 * h, tall = 1.2 * h;
    paint.polygon({add(tip, mul(n, side)), sub(tip, mul(n, side)), add(tip, mul(way, tall))}, true);
    if (length(sub(from, tip)) > tall) {
        paint.line(add(tip, mul(way, tall)), from);
    }
}

void drawAnnotations(SheetPicture& picture, const core::Sheet& sheet,
                     const std::map<core::ViewId, const ProjectedView*>& seen) {
    const core::DrawingStyle& style = picture.style;
    // Centre marks: a cross of centre lines on every whole circle seen, the largest of those
    // round one centre; small circles get a short thin cross.
    for (const core::DrawingView& view : sheet.views) {
        const auto frame = picture.frames.find(view.id);
        const auto projection = seen.find(view.id);
        if (!view.centreMarks || frame == picture.frames.end() || projection == seen.end() || projection->second == nullptr) {
            continue;
        }
        std::vector<std::pair<Vec, double>> circles;
        for (const ProjectedEdge& edge : projection->second->edges) {
            if (!edge.round || edge.to - edge.from < 2.0 * kPi - 1e-6 ||
                edge.kind == ProjectedEdge::Kind::HiddenSmooth || edge.kind == ProjectedEdge::Kind::Smooth ||
                (edge.kind == ProjectedEdge::Kind::Hidden && !view.hiddenLines)) {
                continue;
            }
            const Vec c = frame->second.toPaper({edge.centre[0], edge.centre[1]});
            const double r = edge.radius * frame->second.scale;
            bool known = false;
            for (auto& [centre, radius] : circles) {
                if (length(sub(centre, c)) < 1e-3) {
                    radius = std::max(radius, r);
                    known = true;
                }
            }
            if (!known) {
                circles.push_back({c, r});
            }
        }
        for (const auto& [c, r] : circles) {
            const core::Point2 middle = frame->second.fromPaper(c[0], c[1]);
            if (hiddenCentre(view, middle)) {
                continue;
            }
            const bool small = r < 3.0;
            const double reach = r + (view.centreOvershoot > 0.0 ? view.centreOvershoot : small ? 1.0 : 2.5);
            for (const Vec& d : {Vec{1.0, 0.0}, Vec{0.0, 1.0}}) {
                Item item;
                item.kind = Item::Kind::Line;
                item.pen = small ? Pen::Thin : Pen::Centre;
                item.points = {sub(c, mul(d, reach)), add(c, mul(d, reach))};
                item.layer = "CENTER";
                item.view = view.id;
                picture.items.push_back(std::move(item));
            }
            picture.centres.push_back({view.id, middle, {c[0] - reach, c[1] - reach, c[0] + reach, c[1] + reach}});
        }
    }

    // Centre lines (ISO 128-2): the axis of every hole, shaft and boss seen from its side, a
    // little past its outline; only where its outline is drawn.
    for (const core::DrawingView& view : sheet.views) {
        const auto frame = picture.frames.find(view.id);
        const auto projection = seen.find(view.id);
        if (!view.centreLines || view.kind == core::ViewKind::Detail || view.kind == core::ViewKind::Flat ||
            frame == picture.frames.end() || projection == seen.end() || projection->second == nullptr) {
            continue;
        }
        const ProjectedView& look = *projection->second;
        for (const ProjectedView::Axis& axis : look.axes) {
            const Vec a{axis.a[0], axis.a[1]}, b{axis.b[0], axis.b[1]};
            const double run = length(sub(b, a));
            if (run < 1e-6 || axis.radius < 1e-6) {
                continue;
            }
            const Vec way = mul(sub(b, a), 1.0 / run);
            // Its outline: a straight edge along it, off it by no more than its radius.
            // Found once for a projection: a large assembly has thousands of axes and edges.
            signed char& kept = axis.outlined[view.hiddenLines ? 1 : 0];
            bool outlined = kept > 0;
            for (const ProjectedEdge& edge : look.edges) {
                if (kept >= 0) {
                    break;
                }
                if (edge.round || edge.points.size() != 2 || edge.kind == ProjectedEdge::Kind::Smooth ||
                    edge.kind == ProjectedEdge::Kind::HiddenSmooth ||
                    (edge.kind == ProjectedEdge::Kind::Hidden && !view.hiddenLines)) {
                    continue;
                }
                const Vec p{edge.points[0][0], edge.points[0][1]}, q{edge.points[1][0], edge.points[1][1]};
                const Vec d = sub(q, p);
                const double l = length(d);
                if (l < 1e-6 || std::abs(d[0] * way[1] - d[1] * way[0]) > 1e-4 * l) {
                    continue;
                }
                const Vec off = sub(p, a);
                const double apart = std::abs(off[0] * way[1] - off[1] * way[0]);
                if (apart < 1e-4 || apart > axis.radius + 1e-4) {
                    continue;
                }
                const double s0 = off[0] * way[0] + off[1] * way[1], s1 = s0 + (d[0] * way[0] + d[1] * way[1]);
                if (std::max(s0, s1) > 1e-6 && std::min(s0, s1) < run - 1e-6) {
                    outlined = true;
                    break;
                }
            }
            kept = outlined ? 1 : 0;
            if (!outlined) {
                continue;
            }
            const auto pa = frame->second.toPaper({a[0], a[1]}), pb = frame->second.toPaper({b[0], b[1]});
            const Vec from{pa[0], pa[1]}, to{pb[0], pb[1]};
            const double paperRun = length(sub(to, from));
            if (paperRun < 1e-6) {
                continue;
            }
            const Vec along = mul(sub(to, from), 1.0 / paperRun);
            const core::Point2 middle{(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0};
            if (hiddenCentre(view, middle)) {
                continue;
            }
            const bool small = axis.radius * frame->second.scale < 3.0;
            const double past = view.centreOvershoot > 0.0 ? view.centreOvershoot : small ? 1.5 : 2.5;
            Item item;
            item.kind = Item::Kind::Line;
            item.pen = small && paperRun < 15.0 ? Pen::Thin : Pen::Centre;
            item.points = {sub(from, mul(along, past)), add(to, mul(along, past))};
            item.layer = "CENTER";
            item.view = view.id;
            picture.centreLines[view.id].push_back({item.points[0][0], item.points[0][1], item.points[1][0], item.points[1][1]});
            picture.centres.push_back({view.id, middle,
                                       {std::min(item.points[0][0], item.points[1][0]) - 1.0, std::min(item.points[0][1], item.points[1][1]) - 1.0,
                                        std::max(item.points[0][0], item.points[1][0]) + 1.0, std::max(item.points[0][1], item.points[1][1]) + 1.0}});
            picture.items.push_back(std::move(item));
        }
    }

    // What lies on the sheet itself (view 0) is in paper mm.
    picture.frames.emplace(0, ViewFrame{});
    for (const Annotation& stored : sheet.annotations) {
        const auto frame = picture.frames.find(stored.view);
        if (frame == picture.frames.end()) {
            continue;
        }
        Annotation annotation = stored;
        // A radius or a diameter follows the circle it is on when that changes size.
        if ((annotation.kind == AnnotationKind::Radius || annotation.kind == AnnotationKind::Diameter)) {
            const auto projection = seen.find(annotation.view);
            bool found = false;
            if (projection != seen.end() && projection->second != nullptr) {
                double best = 1e18;
                for (const ProjectedEdge& edge : projection->second->edges) {
                    if (!edge.round) {
                        continue;
                    }
                    const double away = std::hypot(edge.centre[0] - annotation.centre.x, edge.centre[1] - annotation.centre.y);
                    const double change = std::abs(edge.radius - annotation.radius);
                    if (away < 1e-4 * std::max(1.0, annotation.radius) && change < best) {
                        best = change;
                        annotation.radius = edge.radius;
                        found = true;
                    }
                }
            }
            (void)found;  // one whose circle is gone is listed as lost (lostAnnotations)
        }
        const bool linear = annotation.kind == AnnotationKind::Horizontal || annotation.kind == AnnotationKind::Vertical ||
                            annotation.kind == AnnotationKind::Aligned;
        if ((linear && annotation.points.size() < 2) ||
            ((annotation.kind == AnnotationKind::Angle || annotation.kind == AnnotationKind::Chamfer) && annotation.points.size() < 4)) {
            continue;
        }
        Painter paint(picture, annotation, style, sheet.numbers());
        switch (annotation.kind) {
            case AnnotationKind::Horizontal:
            case AnnotationKind::Vertical:
            case AnnotationKind::Aligned:
                drawLinear(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Radius:
            case AnnotationKind::Diameter:
                drawCircular(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Angle:
                drawAngle(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Note:
                drawNote(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Surface:
                drawSurface(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Balloon:
                drawBalloon(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Geometric:
                drawGeometric(paint, style, annotation, frame->second, sheet.numbers());
                break;
            case AnnotationKind::Datum:
                drawDatum(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Weld:
                drawWeld(paint, style, annotation, frame->second, sheet.standard);
                break;
            case AnnotationKind::RevisionMark:
                drawRevisionMark(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::CentreLine:
                drawCentreLine(paint, annotation, frame->second);
                break;
            case AnnotationKind::WeldBead:
                drawWeldBead(paint, annotation, frame->second);
                break;
            case AnnotationKind::Underlay:
                drawUnderlay(paint, annotation, frame->second);
                break;
            case AnnotationKind::Sketch:
                drawSketch(paint, style, annotation, frame->second);
                break;
            case AnnotationKind::Chamfer: {
                // A leader from the chamfer's middle to its value.
                Annotation note = annotation;
                note.kind = AnnotationKind::Note;
                note.text = core::dimensionText(annotation, sheet.numbers());
                note.points = {{(annotation.points[0].x + annotation.points[1].x) / 2.0,
                                (annotation.points[0].y + annotation.points[1].y) / 2.0}};
                drawNote(paint, style, note, frame->second);
                break;
            }
            case AnnotationKind::OrdinateHorizontal:
            case AnnotationKind::OrdinateVertical:
                if (annotation.points.size() >= 2) {
                    drawOrdinate(paint, style, annotation, frame->second, sheet.numbers());
                }
                break;
            case AnnotationKind::HoleTable: {
                const auto projection = seen.find(annotation.view);
                if (projection != seen.end() && projection->second != nullptr) {
                    const auto caption = [&](const std::string& key) {
                        const auto own = sheet.titleBlock.captions.find(key);
                        return own != sheet.titleBlock.captions.end() && !own->second.empty() ? own->second
                                                                                              : titleBlockCaptions().at(key);
                    };
                    drawHoleTable(paint, style, annotation, frame->second, *projection->second, sheet.numbers(),
                                  {caption("holeTag"), caption("holeX"), caption("holeY"), caption("holeSize")});
                }
                break;
            }
        }
        paint.finish();
    }
}

}  // namespace ctrl3d::geom
