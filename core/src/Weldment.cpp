#include "ctrl3d/core/Weldment.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <tuple>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

Loop rectangle(double width, double height, bool clockwise) {
    Loop loop;
    loop.points = {{-width / 2, -height / 2}, {width / 2, -height / 2},
                   {width / 2, height / 2}, {-width / 2, height / 2}};
    if (clockwise) {
        std::reverse(loop.points.begin(), loop.points.end());
    }
    return loop;
}

Loop circle(double radius) {
    Loop loop;
    loop.isCircle = true;
    loop.radius = radius;
    return loop;
}

// A closed outline through the corners, each rounded by its radius (0: sharp), the arcs tangent to
// both sides; clockwise or counter-clockwise as the corners run.
Loop roundedLoop(const std::vector<Point2>& corners, const std::vector<double>& radii) {
    Loop loop;
    const std::size_t n = corners.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Point2 a = corners[(i + n - 1) % n], p = corners[i], b = corners[(i + 1) % n];
        const double r = radii[i];
        LoopEdge line;
        if (r <= 1e-9) {
            loop.points.push_back(p);
            loop.edges.push_back(line);
            continue;
        }
        const double ux = a.x - p.x, uy = a.y - p.y, vx = b.x - p.x, vy = b.y - p.y;
        const double lu = std::hypot(ux, uy), lv = std::hypot(vx, vy);
        const double half = std::acos(std::clamp((ux * vx + uy * vy) / (lu * lv), -1.0, 1.0)) / 2.0;
        const double along = r / std::tan(half), out = r / std::sin(half);
        const double mx = ux / lu + vx / lv, my = uy / lu + vy / lv, ml = std::hypot(mx, my);
        LoopEdge arc;
        arc.isArc = true;
        arc.center = {p.x + mx / ml * out, p.y + my / ml * out};
        arc.counterClockwise = (p.x - a.x) * (b.y - p.y) - (p.y - a.y) * (b.x - p.x) > 0.0;  // a left turn
        loop.points.push_back({p.x + ux / lu * along, p.y + uy / lu * along});
        loop.edges.push_back(arc);
        loop.points.push_back({p.x + vx / lv * along, p.y + vy / lv * along});
        loop.edges.push_back(line);
    }
    return loop;
}

Loop roundedRectangle(double width, double height, double radius, bool clockwise) {
    std::vector<Point2> corners = {{-width / 2, -height / 2}, {width / 2, -height / 2},
                                   {width / 2, height / 2}, {-width / 2, height / 2}};
    if (clockwise) std::reverse(corners.begin(), corners.end());
    return roundedLoop(corners, std::vector<double>(4, radius));
}

bool refuse(std::string* error, const char* reason) {
    if (error != nullptr) {
        *error = reason;
    }
    return false;
}

bool round(MemberKind kind) { return kind == MemberKind::RoundTube || kind == MemberKind::RoundBar; }

}  // namespace

const char* memberKindName(MemberKind kind) {
    switch (kind) {
        case MemberKind::RectTube: return "Rectangular tube";
        case MemberKind::RoundTube: return "Round tube";
        case MemberKind::Angle: return "Angle (L)";
        case MemberKind::FlatBar: return "Flat bar";
        case MemberKind::RoundBar: return "Round bar";
        case MemberKind::IBeam: return "I beam";
        case MemberKind::Channel: return "Channel (U)";
    }
    return "";
}

std::optional<MemberProfile> standardMember(ToolboxKind kind, const std::string& size) {
    const bool beam = kind == ToolboxKind::IBeam || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB || kind == ToolboxKind::WideBeamM;
    if (!beam && kind != ToolboxKind::Channel) return std::nullopt;
    // "IPE 200" and "200" are one.
    const auto d = rolledDimensions(kind, size.substr(std::min(size.find_first_of("0123456789"), size.size())));
    if (!d) return std::nullopt;
    MemberProfile out;
    out.kind = beam ? MemberKind::IBeam : MemberKind::Channel;
    out.width = d->b, out.height = d->h, out.wall = d->tw, out.flange = d->tf, out.root = d->r;
    return out;
}

std::string sizeText(const MemberProfile& profile) {
    switch (profile.kind) {
        case MemberKind::RectTube:
        case MemberKind::Angle:
            return number(profile.width) + " x " + number(profile.height) + " x " + number(profile.wall);
        case MemberKind::RoundTube:
            return number(profile.width) + " x " + number(profile.wall);
        case MemberKind::FlatBar:
            return number(profile.width) + " x " + number(profile.height);
        case MemberKind::RoundBar:
            return number(profile.width);
        case MemberKind::IBeam:
        case MemberKind::Channel:
            return number(profile.height) + " x " + number(profile.width) + " x " + number(profile.wall) + " / " + number(profile.flange);
    }
    return {};
}

std::optional<Profile> memberSection(const MemberProfile& profile, std::string* error) {
    const double w = profile.width, h = profile.height, t = profile.wall;
    if (w <= 0.0 || (!round(profile.kind) && h <= 0.0)) {
        refuse(error, "the sizes of the profile must be positive");
        return std::nullopt;
    }
    Profile section;
    switch (profile.kind) {
        case MemberKind::RectTube:
            if (t <= 0.0 || 2.0 * t >= std::min(w, h)) {
                refuse(error, "the wall must be thinner than half the tube");
                return std::nullopt;
            }
        {
            // Cold formed (EN 10219-2): the outside corners twice the wall (2.4 times over 10 mm),
            // the inside ones a wall less.
            const double outer = std::min((t > 10.0 ? 2.4 : 2.0) * t, std::min(w, h) / 2.0 - 1e-3);
            section.outer = roundedRectangle(w, h, outer, false);
            section.holes.push_back(roundedRectangle(w - 2.0 * t, h - 2.0 * t, std::max(0.0, outer - t), true));
            break;
        }
        case MemberKind::RoundTube:
            if (t <= 0.0 || 2.0 * t >= w) {
                refuse(error, "the wall must be thinner than half the tube");
                return std::nullopt;
            }
            section.outer = circle(w / 2.0);
            section.holes.push_back(circle(w / 2.0 - t));
            break;
        case MemberKind::Angle:
            if (t <= 0.0 || t >= std::min(w, h)) {
                refuse(error, "the wall must be thinner than the legs of the angle");
                return std::nullopt;
            }
        {
            // Rolled (EN 10056-1): the root rounded about 1.3 times the thickness, the toes half that.
            const double root = std::min(1.3 * t, std::min(w, h) - t - 1e-3), toe = std::min(root / 2.0, t / 2.0);
            section.outer = roundedLoop({{-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, -h / 2 + t},
                                         {-w / 2 + t, -h / 2 + t}, {-w / 2 + t, h / 2}, {-w / 2, h / 2}},
                                        {0.0, 0.0, toe, root, toe, 0.0});
            break;
        }
        case MemberKind::FlatBar:
            section.outer = rectangle(w, h, false);
            break;
        case MemberKind::RoundBar:
            section.outer = circle(w / 2.0);
            break;
        case MemberKind::IBeam:
        case MemberKind::Channel: {
            const double f = profile.flange, r = std::max(profile.root, 0.0), x = w / 2.0, y = h / 2.0, s = y - f;
            const bool both = profile.kind == MemberKind::IBeam;
            const double web = both ? t / 2.0 : -x + t;   // the face of the web the flanges stand from
            if (t <= 0.0 || f <= 0.0 || t >= w || 2.0 * f >= h || r >= s || r >= x - web) {
                refuse(error, "the web, the flanges and the radius between them do not fit into the profile");
                return std::nullopt;
            }
            std::vector<Point2> corners = {{-x, -y}, {x, -y}, {x, -s}, {web, -s}, {web, s}, {x, s}, {x, y}, {-x, y}};
            std::vector<double> radii = {0, 0, 0, r, r, 0, 0, 0};
            if (both) {
                corners.insert(corners.end(), {{-x, s}, {-web, s}, {-web, -s}, {-x, -s}});
                radii.insert(radii.end(), {0, r, r, 0});
            }
            section.outer = roundedLoop(corners, radii);
            break;
        }
    }
    if (profile.turn != 0.0) {
        const double c = std::cos(profile.turn * kPi / 180.0), s = std::sin(profile.turn * kPi / 180.0);
        const auto turned = [&](Loop& loop) {
            for (Point2& p : loop.points) p = {p.x * c - p.y * s, p.x * s + p.y * c};
            for (LoopEdge& e : loop.edges) e.center = {e.center.x * c - e.center.y * s, e.center.x * s + e.center.y * c};
        };
        turned(section.outer);
        for (Loop& hole : section.holes) turned(hole);
    }
    return section;
}

double widthInPlane(const MemberProfile& profile) {
    if (profile.turn == 0.0 || round(profile.kind)) {
        return profile.width;
    }
    const auto section = memberSection(profile);
    double most = 0.0;
    if (section) {
        for (const Point2& p : outline(section->outer)) most = std::max(most, std::abs(p.x));
    }
    return 2.0 * most;
}

std::vector<Member> membersOf(const Sketch& sketch, const MemberProfile& profile, bool miter,
                              std::string* error) {
    std::vector<Member> members;
    for (const SketchLine& line : sketch.lines) {
        if (line.construction) {
            continue;
        }
        Member member;
        member.a = line.a;
        member.b = line.b;
        member.length = std::hypot(line.b.x - line.a.x, line.b.y - line.a.y);
        if (member.length > 1e-9) {
            members.push_back(member);
        }
    }
    if (members.empty()) {
        refuse(error, "the sketch has no line for a member to run along");
        return members;
    }
    if (!miter) {
        return members;
    }

    const double width = widthInPlane(profile);
    const double tolerance = 1e-6;
    const auto same = [&](const Point2& p, const Point2& q) {
        return std::hypot(p.x - q.x, p.y - q.y) <= tolerance;
    };
    // The cut at one end of a member: 'at' is the end, 'from' the other end.
    const auto cut = [&](std::size_t index, const Point2& at, const Point2& from) {
        MemberEnd end;
        // The direction the one other member leaves this point in.
        int meeting = 0;
        Point2 other;
        for (std::size_t k = 0; k < members.size(); ++k) {
            if (k == index) {
                continue;
            }
            if (same(members[k].a, at)) {
                ++meeting;
                other = members[k].b;
            } else if (same(members[k].b, at)) {
                ++meeting;
                other = members[k].a;
            }
        }
        const double mine = std::hypot(at.x - from.x, at.y - from.y);
        const Point2 out = {(at.x - from.x) / mine, (at.y - from.y) / mine};
        if (meeting == 0) {
            // Ending on the line of another member, between its ends: stop
            // at its side.
            for (std::size_t k = 0; k < members.size(); ++k) {
                if (k == index) {
                    continue;
                }
                const Point2& p = members[k].a;
                const Point2& q = members[k].b;
                const double span = std::hypot(q.x - p.x, q.y - p.y);
                const Point2 along = {(q.x - p.x) / span, (q.y - p.y) / span};
                const double place = (at.x - p.x) * along.x + (at.y - p.y) * along.y;
                const double off = (at.x - p.x) * -along.y + (at.y - p.y) * along.x;
                if (std::abs(off) > tolerance || place <= tolerance || place >= span - tolerance) {
                    continue;
                }
                // The side of the other member that faces this one.
                Point2 normal = {-along.y, along.x};
                double sine = normal.x * out.x + normal.y * out.y;
                if (sine < 0.0) {
                    normal = {-normal.x, -normal.y};
                    sine = -sine;
                }
                if (sine < std::sin(20.0 * kPi / 180.0)) {
                    break;  // too flat to trim
                }
                const double lean = std::asin(std::min(sine, 1.0));
                end.mitred = true;
                end.normal = normal;
                end.back = width / 2.0;
                end.angle = lean * 180.0 / kPi;
                end.extension = -width / 2.0 * std::tan(lean / 2.0);
                break;
            }
            return end;
        }
        if (meeting != 1) {
            return end;
        }
        const double theirs = std::hypot(other.x - at.x, other.y - at.y);
        const Point2 on = {(other.x - at.x) / theirs, (other.y - at.y) / theirs};
        // How far the corner turns: nothing when the members run straight on.
        const double turn = std::acos(std::clamp(out.x * on.x + out.y * on.y, -1.0, 1.0));
        if (turn < 1e-6 || turn > 170.0 * kPi / 180.0) {
            return end;
        }
        const double sum = std::hypot(out.x + on.x, out.y + on.y);
        end.mitred = true;
        end.normal = {(out.x + on.x) / sum, (out.y + on.y) / sum};
        end.angle = 90.0 - turn * 90.0 / kPi;
        end.extension = width / 2.0 * std::tan(turn / 2.0);
        return end;
    };
    for (std::size_t i = 0; i < members.size(); ++i) {
        Member& member = members[i];
        member.start = cut(i, member.a, member.b);
        member.end = cut(i, member.b, member.a);
        member.length += member.start.extension + member.end.extension;
    }
    return members;
}

void addToCutList(std::vector<CutRow>& rows, const std::vector<Member>& members,
                  const MemberProfile& profile) {
    const auto close = [](double a, double b) { return std::abs(a - b) <= 1e-6 * std::max(1.0, std::abs(a)); };
    for (const Member& member : members) {
        // Which end is which does not matter to the saw.
        const double first = std::min(member.start.angle, member.end.angle);
        const double second = std::max(member.start.angle, member.end.angle);
        bool found = false;
        for (CutRow& row : rows) {
            if (row.profile.kind == profile.kind && close(row.profile.width, profile.width) &&
                close(row.profile.height, profile.height) && close(row.profile.wall, profile.wall) &&
                close(row.profile.flange, profile.flange) &&
                close(row.length, member.length) && close(row.startAngle, first) &&
                close(row.endAngle, second)) {
                ++row.count;
                found = true;
                break;
            }
        }
        if (!found) {
            CutRow row;
            row.profile = profile;
            row.length = member.length;
            row.startAngle = first;
            row.endAngle = second;
            row.count = 1;
            rows.push_back(row);
        }
    }
    std::stable_sort(rows.begin(), rows.end(), [](const CutRow& p, const CutRow& q) {
        const auto key = [](const CutRow& row) {
            return std::make_tuple(static_cast<int>(row.profile.kind), -row.profile.width,
                                   -row.profile.height, -row.profile.wall, -row.length);
        };
        return key(p) < key(q);
    });
}

}  // namespace ctrl3d::core
