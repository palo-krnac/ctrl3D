#include "ctrl3d/io/Dxf.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ctrl3d::io {
namespace {

constexpr double kPi = 3.14159265358979323846;

class Writer {
public:
    Writer() { m_out << std::fixed << std::setprecision(6); }

    void group(int code, const std::string& value) { m_out << code << '\n' << value << '\n'; }
    void group(int code, double value) { m_out << code << '\n' << value << '\n'; }
    void group(int code, int value) { m_out << code << '\n' << value << '\n'; }

    void line(const char* layer, const core::Point2& a, const core::Point2& b) {
        group(0, "LINE");
        group(8, layer);
        group(10, a.x);
        group(20, a.y);
        group(30, 0.0);
        group(11, b.x);
        group(21, b.y);
        group(31, 0.0);
    }

    // DXF arcs always run counter-clockwise from the first angle to the second.
    void arc(const char* layer, const core::Point2& centre, const core::Point2& from,
             const core::Point2& to, bool counterClockwise) {
        const core::Point2& first = counterClockwise ? from : to;
        const core::Point2& second = counterClockwise ? to : from;
        const auto degrees = [&](const core::Point2& p) {
            double angle = std::atan2(p.y - centre.y, p.x - centre.x) * 180.0 / kPi;
            return angle < 0.0 ? angle + 360.0 : angle;
        };
        group(0, "ARC");
        group(8, layer);
        group(10, centre.x);
        group(20, centre.y);
        group(30, 0.0);
        group(40, std::hypot(from.x - centre.x, from.y - centre.y));
        group(50, degrees(first));
        group(51, degrees(second));
    }

    void circle(const char* layer, const core::Point2& centre, double radius) {
        group(0, "CIRCLE");
        group(8, layer);
        group(10, centre.x);
        group(20, centre.y);
        group(30, 0.0);
        group(40, radius);
    }

    std::string text() const { return m_out.str(); }

private:
    std::ostringstream m_out;
};

}  // namespace

std::string dxfText(const core::FlatDrawing& drawing) {
    Writer out;
    out.group(0, "SECTION");
    out.group(2, "HEADER");
    out.group(9, "$ACADVER");
    out.group(1, "AC1009");
    out.group(9, "$INSUNITS");  // millimetres
    out.group(70, 4);
    out.group(0, "ENDSEC");
    out.group(0, "SECTION");
    out.group(2, "ENTITIES");
    for (const core::Loop& loop : drawing.outlines) {
        if (loop.isCircle) {
            out.circle("CUT", loop.center, loop.radius);
            continue;
        }
        const std::size_t count = loop.points.size();
        for (std::size_t i = 0; i < count; ++i) {
            const core::Point2& a = loop.points[i];
            const core::Point2& b = loop.points[(i + 1) % count];
            if (i < loop.edges.size() && loop.edges[i].isArc) {
                out.arc("CUT", loop.edges[i].center, a, b, loop.edges[i].counterClockwise);
            } else {
                out.line("CUT", a, b);
            }
        }
    }
    for (const auto& rip : drawing.rips) {
        out.line("CUT", rip[0], rip[1]);
    }
    for (const auto& cut : drawing.formCuts) {
        out.line("CUT", cut[0], cut[1]);
    }
    // What is pressed into the sheet: not cut, only shown where it goes.
    for (const core::Loop& loop : drawing.forms) {
        if (loop.isCircle) {
            out.circle("FORM", loop.center, loop.radius);
            continue;
        }
        const std::size_t count = loop.points.size();
        for (std::size_t i = 0; i < count; ++i) {
            const core::Point2& a = loop.points[i];
            const core::Point2& b = loop.points[(i + 1) % count];
            if (i < loop.edges.size() && loop.edges[i].isArc) {
                out.arc("FORM", loop.edges[i].center, a, b, loop.edges[i].counterClockwise);
            } else {
                out.line("FORM", a, b);
            }
        }
    }
    for (std::size_t i = 0; i < drawing.bendLines.size(); ++i) {
        const auto& bend = drawing.bendLines[i];
        out.line("BEND", bend[0], bend[1]);
        if (i < drawing.bends.size() && !drawing.bends[i].part) {
            // Beside the middle of the line: which way, how far, how tight.
            const core::FlatDrawing::Bend& note = drawing.bends[i];
            char text[64];
            std::snprintf(text, sizeof text, "%s %.4g R%.4g", note.up ? "UP" : "DOWN", note.angle, note.radius);
            double angle = std::atan2(bend[1].y - bend[0].y, bend[1].x - bend[0].x) * 180.0 / std::acos(-1.0);
            // Never upside down on the sheet.
            if (angle > 90.0 + 1e-9) {
                angle -= 180.0;
            } else if (angle <= -90.0 + 1e-9) {
                angle += 180.0;
            }
            out.group(0, "TEXT");
            out.group(8, "BEND_TEXT");
            out.group(10, (bend[0].x + bend[1].x) / 2.0);
            out.group(20, (bend[0].y + bend[1].y) / 2.0);
            out.group(40, 2.5);
            out.group(1, std::string(text));
            out.group(50, angle);
        }
    }
    out.group(0, "ENDSEC");
    out.group(0, "EOF");
    return out.text();
}

bool writeDxf(const core::FlatDrawing& drawing, const std::string& path) {
    if (drawing.outlines.empty()) {
        return false;
    }
    std::ofstream file(std::filesystem::path(std::u8string(path.begin(), path.end())),
                       std::ios::binary);
    if (!file) {
        return false;
    }
    file << dxfText(drawing);
    return static_cast<bool>(file);
}

}  // namespace ctrl3d::io
