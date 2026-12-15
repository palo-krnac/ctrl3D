// Pipe racks: portal frames of steel sections (HEA, HEB or IPE) at a bay's spacing along a line,
// with one to three levels of cross beams, longitudinal beams between the frames, X bracing of
// angles in the end bays and base plates; made of a few parts used many times, as a route is.
// And the rack that carries routes: under their level straights, as wide as they lie and as long.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>
#include <tuple>

#include "ctrl3d/core/Piping.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 cross(const Vec3& a, const Vec3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
Vec3 unit(const Vec3& a) {
    const double l = norm(a);
    return l > 1e-12 ? Vec3{a[0] / l, a[1] / l, a[2] / l} : Vec3{0, 0, 0};
}

std::string number(double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.6g", std::round(value * 1000.0) / 1000.0);
    return buffer;
}
std::string whole(double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.0f", std::round(value) + 0.0);
    return buffer;
}

// The placement that takes a part's X and Y axes to 'x' and 'y' and its origin to 'origin'.
Transform placed(const Vec3& origin, const Vec3& x, const Vec3& y) {
    const Vec3 z = cross(x, y);
    Transform t;
    t.m = {x[0], y[0], z[0], origin[0], x[1], y[1], z[1], origin[1], x[2], y[2], z[2], origin[2]};
    return t;
}

PipingField choiceField(std::string id, std::string label, std::vector<std::string> options) {
    PipingField field;
    field.id = std::move(id);
    field.label = std::move(label);
    field.options = std::move(options);
    return field;
}
PipingField numberField(std::string id, std::string label, double low, double high, std::string unit) {
    PipingField field = choiceField(std::move(id), std::move(label), {});
    field.number = true;
    field.low = low;
    field.high = high;
    field.unit = std::move(unit);
    return field;
}
void pick(PipingField& field, const PipingChoice& chosen, const std::string& fallback) {
    const auto given = chosen.find(field.id);
    const bool offered = given != chosen.end() &&
                         (field.number || std::find(field.options.begin(), field.options.end(), given->second) != field.options.end());
    if (offered) {
        field.value = field.number ? number(std::clamp(std::atof(given->second.c_str()), field.low, field.high)) : given->second;
    } else if (!fallback.empty() && (field.number || std::find(field.options.begin(), field.options.end(), fallback) != field.options.end())) {
        field.value = fallback;
    } else {
        field.value = field.options.empty() ? fallback : field.options.front();
    }
}
std::string valueIn(const std::vector<PipingField>& fields, const std::string& id) {
    for (const PipingField& f : fields) {
        if (f.id == id) return f.value;
    }
    return {};
}

ToolboxKind sectionKind(const std::string& profile) {
    if (profile == "heb") return ToolboxKind::WideBeamB;
    if (profile == "ipe") return ToolboxKind::IBeam;
    if (profile == "angle") return ToolboxKind::EqualAngle;
    return ToolboxKind::WideBeamA;
}
std::string sectionName(const std::string& profile, const std::string& size) {
    if (profile == "angle") return "L " + size;
    return (profile == "heb" ? "HEB " : profile == "ipe" ? "IPE " : "HEA ") + size;
}

// A section's sketch (from the toolbox) and its size: b across (sketch x), h deep (sketch y).
struct Section {
    Sketch sketch;
    double b = 0.0, h = 0.0;
};
std::optional<Section> sectionOf(const std::string& profile, const std::string& size) {
    const auto part = toolboxPart(Standard::Iso, sectionKind(profile), size, 0.0);
    if (!part) return std::nullopt;
    for (const Feature& feature : part->features()) {
        if (feature.type != FeatureType::Sketch || !feature.sketch) continue;
        Section s;
        s.sketch = *feature.sketch;
        double minX = 1e300, maxX = -1e300, minY = 1e300, maxY = -1e300;
        const auto take = [&](const Point2& p) {
            minX = std::min(minX, p.x);
            maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y);
            maxY = std::max(maxY, p.y);
        };
        for (const auto& l : s.sketch.lines) {
            take(l.a);
            take(l.b);
        }
        if (maxX <= minX) continue;
        s.b = maxX - minX;
        s.h = maxY - minY;
        return s;
    }
    return std::nullopt;
}

void extrude(Document& part, const SketchFrame& frame, Sketch sketch, double depth) {
    sketch.frame = frame;
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.sketch = std::move(sketch);
    const FeatureId id = part.addFeature(std::move(drawn));
    Feature feature;
    feature.type = FeatureType::Extrude;
    feature.sketches = {id};
    feature.params = {{"depth", depth}};
    part.addFeature(std::move(feature));
}
// The plane square to +Y through the origin: sketch x along the part's X, y along its Z.
SketchFrame across() {
    SketchFrame frame;
    frame.origin = {0, 0, 0};
    frame.normal = {0, 1, 0};
    frame.x = {0, 0, 1};
    frame.y = {1, 0, 0};
    frame.normal = cross(frame.x, frame.y);  // (0, 1, 0)
    return frame;
}

}  // namespace

// --- the member part -------------------------------------------------------------------------

std::vector<PipingField> rackMemberFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField profile = choiceField("profile", "Profile", {"hea", "heb", "ipe", "angle", "plate"});
    pick(profile, chosen, "hea");
    fields.push_back(profile);
    if (profile.value == "plate") {
        for (const auto& [id, label, fallback] : {std::tuple{"width", "Width", "300"}, std::tuple{"depth", "Depth", "300"}}) {
            PipingField f = numberField(id, label, 50.0, 2000.0, "mm");
            pick(f, chosen, fallback);
            fields.push_back(f);
        }
        PipingField t = numberField("thickness", "Thickness", 5.0, 100.0, "mm");
        pick(t, chosen, "20");
        fields.push_back(t);
        return fields;
    }
    PipingField size = choiceField("size", "Size", toolboxSizes(sectionKind(profile.value)));
    pick(size, chosen, profile.value == "angle" ? "60 x 6" : profile.value == "ipe" ? "200" : "160");
    fields.push_back(size);
    PipingField length = numberField("length", "Length", 50.0, 30000.0, "mm");
    pick(length, chosen, "1000");
    fields.push_back(length);
    return fields;
}

std::string rackMemberName(const PipingChoice& chosen) {
    const auto f = rackMemberFields(chosen);
    const std::string profile = valueIn(f, "profile");
    if (profile == "plate") {
        return "Base plate " + whole(std::atof(valueIn(f, "width").c_str())) + " x " + whole(std::atof(valueIn(f, "depth").c_str())) + " x " +
               whole(std::atof(valueIn(f, "thickness").c_str()));
    }
    return sectionName(profile, valueIn(f, "size")) + " - " + number(std::round(std::atof(valueIn(f, "length").c_str()) * 10.0) / 10.0);
}

// Along the part's Y from 0 to its length, its section's b along X and depth along Z; a base
// plate lies on y = 0 to its thickness, centred, width along X, depth along Z.
std::optional<Document> makeRackMember(const PipingChoice& chosen, std::string* error) {
    const auto f = rackMemberFields(chosen);
    const std::string profile = valueIn(f, "profile");
    Document part(DocumentType::Part, rackMemberName(chosen));
    if (profile == "plate") {
        const double w = std::atof(valueIn(f, "width").c_str()) / 2.0, d = std::atof(valueIn(f, "depth").c_str()) / 2.0;
        Sketch s;
        const std::vector<Point2> corners = {{-d, -w}, {d, -w}, {d, w}, {-d, w}};
        for (std::size_t i = 0; i < 4; ++i) s.lines.push_back({corners[i], corners[(i + 1) % 4]});
        extrude(part, across(), std::move(s), std::atof(valueIn(f, "thickness").c_str()));
    } else {
        const auto section = sectionOf(profile, valueIn(f, "size"));
        if (!section) {
            if (error) *error = "no section " + sectionName(profile, valueIn(f, "size"));
            return std::nullopt;
        }
        // The toolbox draws b along sketch x and h along y; here sketch x is the part's Z: turn it.
        Sketch s;
        for (const auto& l : section->sketch.lines) s.lines.push_back({{l.a.y, l.a.x}, {l.b.y, l.b.x}});
        // Mirrored, an arc runs the other way round: its ends swap.
        for (const auto& a : section->sketch.arcs) s.arcs.push_back({{a.center.y, a.center.x}, {a.b.y, a.b.x}, {a.a.y, a.a.x}});
        extrude(part, across(), std::move(s), std::atof(valueIn(f, "length").c_str()));
    }
    Appearance look;
    look.material = "steel";
    part.setAppearance(look);
    part.setProperties({{"Description", part.name()}, {"Kind", "Pipe rack"}});
    return part;
}

// --- the rack ----------------------------------------------------------------------------------

std::vector<PipingField> rackFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField profile = choiceField("profile", "Profile", {"hea", "heb", "ipe"});
    pick(profile, chosen, "hea");
    fields.push_back(profile);
    const auto sizes = toolboxSizes(sectionKind(profile.value));
    PipingField column = choiceField("column", "Column", sizes);
    pick(column, chosen, profile.value == "ipe" ? "220" : "200");
    fields.push_back(column);
    PipingField beam = choiceField("beam", "Cross beam", sizes);
    pick(beam, chosen, profile.value == "ipe" ? "200" : "160");
    fields.push_back(beam);
    PipingField longitudinal = choiceField("longitudinal", "Longitudinal beams", {"top", "all", "none"});
    pick(longitudinal, chosen, "top");
    fields.push_back(longitudinal);
    PipingField width = numberField("width", "Width", 500.0, 12000.0, "mm");
    pick(width, chosen, "3000");
    fields.push_back(width);
    PipingField height = numberField("height", "Height", 1000.0, 20000.0, "mm");
    pick(height, chosen, "5000");
    fields.push_back(height);
    PipingField levels = choiceField("levels", "Levels", {"1", "2", "3"});
    pick(levels, chosen, "1");
    fields.push_back(levels);
    PipingField spacing = numberField("levelSpacing", "Level spacing", 500.0, 5000.0, "mm");
    pick(spacing, chosen, "1500");
    fields.push_back(spacing);
    PipingField bay = numberField("bay", "Bay (most)", 1000.0, 12000.0, "mm");
    pick(bay, chosen, "6000");
    fields.push_back(bay);
    PipingField bracing = choiceField("bracing", "Bracing", {"ends", "none"});
    pick(bracing, chosen, "ends");
    fields.push_back(bracing);
    PipingField plates = choiceField("basePlates", "Base plates", {"yes", "no"});
    pick(plates, chosen, "yes");
    fields.push_back(plates);
    return fields;
}

RoutePlan planRack(const PipeRack& rack) {
    RoutePlan plan;
    const auto fields = rackFields(rack.spec);
    const std::string profile = valueIn(fields, "profile");
    const auto column = sectionOf(profile, valueIn(fields, "column"));
    const auto beam = sectionOf(profile, valueIn(fields, "beam"));
    if (!column || !beam) {
        plan.problems.push_back("no section " + sectionName(profile, valueIn(fields, "column")));
        return plan;
    }
    const double width = std::atof(valueIn(fields, "width").c_str());
    const double height = std::atof(valueIn(fields, "height").c_str());
    const int levels = std::atoi(valueIn(fields, "levels").c_str());
    const double spacing = std::atof(valueIn(fields, "levelSpacing").c_str());
    const double most = std::atof(valueIn(fields, "bay").c_str());
    const bool plates = valueIn(fields, "basePlates") == "yes";
    const double plate = plates ? 20.0 : 0.0;
    // Along the rack (level), up, across.
    Vec3 along = sub(rack.end, rack.start);
    along[1] = 0.0;
    const double length = norm(along);
    if (length < 100.0) {
        plan.problems.push_back("the rack is shorter than 100 mm");
        return plan;
    }
    along = unit(along);
    const Vec3 up{0, 1, 0};
    const Vec3 side = cross(along, up);  // across, to the right looking along
    if (height - spacing * (levels - 1) < beam->h + 200.0) {
        plan.problems.push_back("the levels do not fit under the height");
        return plan;
    }
    const int bays = std::max(1, static_cast<int>(std::ceil(length / most - 1e-9)));
    const double bay = length / bays;
    const auto piece = [&](const PipingChoice& choice, const Transform& at) {
        RoutePiece p;
        p.kind = PipingKind::RackMember;
        p.choice = completeChoice(PipingKind::RackMember, choice);
        p.name = rackMemberName(p.choice);
        p.placement = at;
        plan.pieces.push_back(std::move(p));
    };
    const auto member = [&](const std::string& prof, const std::string& size, double l) {
        return PipingChoice{{"profile", prof}, {"size", size}, {"length", number(std::round(l * 10.0) / 10.0)}};
    };
    const std::string beamSize = valueIn(fields, "beam"), columnSize = valueIn(fields, "column");
    // The tops of the levels, the highest first.
    std::vector<double> tops;
    for (int i = 0; i < levels; ++i) tops.push_back(height - spacing * i);
    for (int frame = 0; frame <= bays; ++frame) {
        const Vec3 base = add(rack.start, along, bay * frame);
        for (const double s : {-0.5, 0.5}) {
            const Vec3 foot = add(base, side, s * width);
            if (plates) {
                piece({{"profile", "plate"}, {"width", whole(column->b + 100.0)}, {"depth", whole(column->h + 100.0)}, {"thickness", "20"}},
                      placed(foot, along, up));
            }
            // The column: its flanges face along the rack, its web across, so the cross beam meets a flange.
            piece(member(profile, columnSize, height - plate), placed(add(foot, up, plate), along, up));
        }
        // The cross beams between the columns' flanges, their tops at the levels.
        for (const double top : tops) {
            const Vec3 start = add(add(base, side, -0.5 * width + column->h / 2.0), up, top - beam->h / 2.0);
            // Its Y along 'side', its section's depth (the part's Z) up: its X is up x side.
            piece(member(profile, beamSize, width - column->h), placed(start, cross(side, up), side));
        }
    }
    // The longitudinal beams along the columns' lines between the frames.
    const std::string longitudinal = valueIn(fields, "longitudinal");
    if (longitudinal != "none") {
        for (int b = 0; b < bays; ++b) {
            for (std::size_t level = 0; level < (longitudinal == "all" ? tops.size() : std::size_t{1}); ++level) {
                for (const double s : {-0.5, 0.5}) {
                    const Vec3 start = add(add(add(rack.start, along, bay * b + column->b / 2.0), side, s * width), up, tops[level] - beam->h / 2.0);
                    piece(member(profile, beamSize, bay - column->b), placed(start, cross(along, up), along));
                }
            }
        }
    }
    // X bracing of angles in the end bays, in the planes of the columns, the two diagonals beside
    // each other: a cross in every storey, from the ground to the lowest level and between levels.
    if (valueIn(fields, "bracing") == "ends") {
        std::vector<int> braced = {0};
        if (bays > 1) braced.push_back(bays - 1);
        std::vector<std::pair<double, double>> storeys = {{plate + 300.0, tops.back() - beam->h - 100.0}};
        for (std::size_t k = tops.size(); k-- > 1;) storeys.push_back({tops[k] + 100.0, tops[k - 1] - beam->h - 100.0});
        for (const auto& [low, high] : storeys) {
            if (high - low < 300.0) continue;
            for (const int b : braced) {
                for (const double s : {-0.5, 0.5}) {
                    for (const int diagonal : {0, 1}) {
                        const double from = b * bay + column->b / 2.0, to = (b + 1) * bay - column->b / 2.0;
                        const Vec3 offset = add({0, 0, 0}, side, s * width + (diagonal ? 35.0 : -35.0));
                        const Vec3 a = add(add(add(rack.start, along, diagonal ? from : to), up, low), offset);
                        const Vec3 c = add(add(add(rack.start, along, diagonal ? to : from), up, high), offset);
                        const Vec3 d = unit(sub(c, a));
                        piece(member("angle", "60 x 6", norm(sub(c, a))), placed(a, side, d));
                    }
                }
            }
        }
    }
    return plan;
}

std::vector<RouteBearer> rackBearers(const PipeRack& rack) {
    std::vector<RouteBearer> out;
    const RoutePlan plan = planRack(rack);
    const auto fields = rackFields(rack.spec);
    const auto beam = sectionOf(valueIn(fields, "profile"), valueIn(fields, "beam"));
    if (!beam) return out;
    const std::string cross = rackMemberName({{"profile", valueIn(fields, "profile")}, {"size", valueIn(fields, "beam")}, {"length", "1"}});
    const std::string prefix = cross.substr(0, cross.rfind(" - ") + 3);
    Vec3 along = sub(rack.end, rack.start);
    along[1] = 0.0;
    along = unit(along);
    for (const RoutePiece& p : plan.pieces) {
        if (p.name.rfind(prefix, 0) != 0) continue;
        // A cross beam runs along 'side' (its part's Y); a longitudinal one along the rack: not a bearer.
        const auto a = p.placement.apply({0, 0, beam->h / 2.0});
        const auto b = p.placement.apply({0, p.length > 0.0 ? p.length : std::atof(p.choice.at("length").c_str()), beam->h / 2.0});
        if (std::fabs(dot(unit(sub(b, a)), along)) > 0.5) continue;
        out.push_back({a, b});
    }
    return out;
}

std::string rackText(const PipeRack& rack) {
    std::ostringstream out;
    out << "rack " << rack.name << "\n";
    for (const auto& [key, value] : rack.spec) out << "spec " << key << "=" << value << "\n";
    out << "start " << number(rack.start[0]) << " " << number(rack.start[1]) << " " << number(rack.start[2]) << "\n";
    out << "end " << number(rack.end[0]) << " " << number(rack.end[1]) << " " << number(rack.end[2]) << "\n";
    return out.str();
}

std::optional<PipeRack> rackFromText(const std::string& text) {
    PipeRack rack;
    std::istringstream in(text);
    bool named = false, started = false, ended = false;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("rack ", 0) == 0) {
            rack.name = line.substr(5);
            named = true;
        } else if (line.rfind("spec ", 0) == 0) {
            const std::size_t eq = line.find('=');
            if (eq == std::string::npos) return std::nullopt;
            rack.spec[line.substr(5, eq - 5)] = line.substr(eq + 1);
        } else if (line.rfind("start ", 0) == 0 || line.rfind("end ", 0) == 0) {
            std::istringstream values(line.substr(line.find(' ') + 1));
            Vec3 p{};
            if (!(values >> p[0] >> p[1] >> p[2])) return std::nullopt;
            if (line[0] == 's') {
                rack.start = p;
                started = true;
            } else {
                rack.end = p;
                ended = true;
            }
        }
    }
    if (!named || !started || !ended) return std::nullopt;
    return rack;
}

std::optional<PipeRack> rackUnder(const std::vector<PipeRoute>& routes, const PipingChoice& spec, double ground, std::string* why) {
    // The level straights of the routes, each with its pipe's outside.
    struct Straight {
        Vec3 a, b;
        double outside;
    };
    std::vector<Straight> straights;
    double shortest = 1e300;  // the shortest span of the pipes on it
    for (const PipeRoute& route : routes) {
        std::map<std::string, std::string> fields;
        for (const PipingField& f : routeFields(route.spec)) fields[f.id] = f.value;
        for (const PipeRun& run : route.runs) {
            const std::string size = run.size.empty() ? fields["size"] : run.size;
            double outside = 100.0;
            for (const PipeStandard& standard : pipeStandards()) {
                if (const auto p = findPipeSize(standard.id, size)) {
                    outside = p->outside;
                    break;
                }
            }
            const double span = fields["supportSpan"].empty() || fields["supportSpan"] == "auto" ? supportSpan(outside)
                                                                                                : std::atof(fields["supportSpan"].c_str());
            for (std::size_t i = 0; i + 1 < run.points.size(); ++i) {
                const Vec3 d = sub(run.points[i + 1], run.points[i]);
                if (norm(d) > 300.0 && std::fabs(d[1]) < 0.05 * norm(d)) {
                    straights.push_back({run.points[i], run.points[i + 1], outside});
                    shortest = std::min(shortest, span);
                }
            }
        }
    }
    if (straights.empty()) {
        if (why) *why = "the routes have no level straights";
        return std::nullopt;
    }
    // The level most of their length lies at (within 300 mm): the straights the rack carries.
    {
        double bestLength = -1.0, bestLevel = 0.0;
        for (const Straight& s : straights) {
            double length = 0.0;
            for (const Straight& o : straights) {
                if (std::fabs(o.a[1] - s.a[1]) <= 300.0) length += norm(sub(o.b, o.a));
            }
            if (length > bestLength) {
                bestLength = length;
                bestLevel = s.a[1];
            }
        }
        straights.erase(std::remove_if(straights.begin(), straights.end(), [&](const Straight& s) { return std::fabs(s.a[1] - bestLevel) > 300.0; }),
                        straights.end());
    }
    // The way most of them run: along X or along Z.
    double alongX = 0.0, alongZ = 0.0;
    for (const Straight& s : straights) {
        const Vec3 d = sub(s.b, s.a);
        (std::fabs(d[0]) >= std::fabs(d[2]) ? alongX : alongZ) += norm(d);
    }
    const int ax = alongX >= alongZ ? 0 : 2, cx = 2 - ax;
    double from = 1e300, to = -1e300, left = 1e300, right = -1e300, bottom = 1e300;
    for (const Straight& s : straights) {
        const Vec3 d = sub(s.b, s.a);
        if (std::fabs(d[ax]) < 0.9 * norm(d)) continue;  // across the rack
        from = std::min({from, s.a[ax], s.b[ax]});
        to = std::max({to, s.a[ax], s.b[ax]});
        left = std::min(left, s.a[cx] - s.outside / 2.0);
        right = std::max(right, s.a[cx] + s.outside / 2.0);
        bottom = std::min(bottom, s.a[1] - s.outside / 2.0);
    }
    if (from > to) {
        if (why) *why = "the routes have no level straights";
        return std::nullopt;
    }
    PipeRack rack;
    rack.spec = spec;
    // A shoe's height under the pipes (100 mm), the rack's top under it.
    const double shoe = spec.count("shoe") ? std::atof(spec.at("shoe").c_str()) : 100.0;
    rack.spec.erase("shoe");
    const double top = bottom - shoe;
    if (top - ground < 1000.0) {
        if (why) *why = "the pipes lie less than 1 m over the ground";
        return std::nullopt;
    }
    const auto fields = rackFields(rack.spec);
    const auto column = sectionOf(valueIn(fields, "profile"), valueIn(fields, "column"));
    // As wide as the pipes lie with 300 mm to spare each side, to the next 100 mm, and the columns
    // clear of them; the ends 500 mm past the straights.
    const double clear = 300.0 + (column ? column->h / 2.0 : 100.0);
    const double width = std::ceil((right - left + 2.0 * clear) / 100.0) * 100.0;
    const double middle = (left + right) / 2.0;
    rack.spec["width"] = number(width);
    rack.spec["height"] = number(std::round(top - ground));
    if (!rack.spec.count("levels")) rack.spec["levels"] = "1";
    // Bays no longer than the pipes on it may span (3 to 6 m), unless set.
    if (!rack.spec.count("bay") && shortest < 1e299) rack.spec["bay"] = number(std::clamp(std::floor(shortest / 100.0) * 100.0, 3000.0, 6000.0));
    rack.start = {0, ground, 0};
    rack.end = {0, ground, 0};
    rack.start[ax] = from - 500.0;
    rack.end[ax] = to + 500.0;
    rack.start[cx] = rack.end[cx] = middle;
    return rack;
}

}  // namespace ctrl3d::core::piping
