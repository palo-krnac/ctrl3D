// A pipe route as a Piping Component File (PCF, the text Isogen and most isometric and bending
// tools read) and the line list of an assembly's routes.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unit(const Vec3& a) {
    const double l = norm(a);
    return l > 1e-12 ? Vec3{a[0] / l, a[1] / l, a[2] / l} : Vec3{0, 0, 0};
}

// The model's Y is up: PCF's east is X, north is -Z, up is Y.
std::string point(const Vec3& p) {
    char buffer[96];
    // (+ 0.0: no "-0.0")
    std::snprintf(buffer, sizeof buffer, "%.1f %.1f %.1f", p[0] + 0.0, -p[2] + 0.0, p[1] + 0.0);
    return buffer;
}
std::string fixed1(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.1f", v);
    return buffer;
}

// A size's bore as PCF gives it (mm): its DN, or its outside for a size with none.
double boreOf(const std::string& size, double outside) {
    if (size.rfind("DN", 0) == 0) return std::atof(size.c_str() + 2);
    if (size.rfind("NPS ", 0) == 0) {
        if (const auto pipe = findPipeSize("asme-b36.10", size)) return pipe->dn;
    }
    return std::round(outside);
}

// Where the lines out of two ends meet (an elbow's centre): the middle of their nearest points.
Vec3 meeting(const Vec3& p0, const Vec3& d0, const Vec3& p1, const Vec3& d1) {
    const Vec3 w = sub(p0, p1);
    const double a = dot(d0, d0), b = dot(d0, d1), c = dot(d1, d1), d = dot(d0, w), e = dot(d1, w);
    const double den = a * c - b * b;
    if (std::fabs(den) < 1e-12) return p0;
    const double s = (b * e - c * d) / den, t = (a * e - b * d) / den;
    return add(add(p0, d0, s), sub(add(p1, d1, t), add(p0, d0, s)), 0.5);
}

}  // namespace

std::string routePcf(const PipeRoute& route) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    const RoutePlan plan = planRoute(route);
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    std::ostringstream out;
    out << "ISOGEN-FILES ISOGEN.FLS\nUNITS-BORE MM\nUNITS-CO-ORDS MM\nUNITS-WEIGHT KGS\nUNITS-BOLT-DIA MM\nUNITS-BOLT-LENGTH MM\n";
    out << "PIPELINE-REFERENCE " << route.name << "\n";
    std::string pipingSpec = spec["system"] == "butt-weld" || spec["system"].empty() ? spec["standard"] + " " + spec["flangeRating"] : spec["system"];
    out << "    PIPING-SPEC " << pipingSpec << "\n";
    if (!spec["insulation"].empty() && spec["insulation"] != "none") out << "    INSULATION-SPEC " << spec["insulation"] << "\n";
    if (!spec["temperature"].empty() && spec["temperature"] != "none") out << "    ATTRIBUTE1 TEMPERATURE " << spec["temperature"] << " C\n";
    const auto ends = [&](const RoutePiece& piece) {
        std::vector<std::pair<Vec3, PipingPort>> e;
        for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) e.push_back({piece.placement.apply(port.point), port});
        return e;
    };
    const auto directionOf = [&](const RoutePiece& piece, const PipingPort& port) {
        return sub(piece.placement.apply(add(port.point, port.direction)), piece.placement.apply(port.point));
    };
    const auto component = [&](const std::string& type, const std::string& skey, const RoutePiece& piece) {
        out << type << "\n";
        for (const auto& [p, port] : ends(piece)) out << "    END-POINT " << point(p) << " " << fixed1(boreOf(port.size, port.outside)) << "\n";
        return skey;
    };
    const auto finish = [&](const std::string& skey, const RoutePiece& piece) {
        if (!skey.empty()) out << "    SKEY " << skey << "\n";
        out << "    ITEM-DESCRIPTION " << piece.name << "\n";
    };
    for (const RoutePiece& piece : plan.pieces) {
        switch (piece.kind) {
            case PipingKind::Pipe: {
                const auto ports = pipingPorts(piece.kind, piece.choice);
                const double bore = ports.empty() ? 0.0 : boreOf(ports.front().size, ports.front().outside);
                out << "PIPE\n    END-POINT " << point(piece.placement.apply({0, 0, 0})) << " " << fixed1(bore) << "\n    END-POINT "
                    << point(piece.placement.apply({0, piece.length, 0})) << " " << fixed1(bore) << "\n";
                out << "    FABRICATION-ITEM\n    ITEM-DESCRIPTION " << piece.name << "\n";
                break;
            }
            case PipingKind::BentPipe: {
                // Its straights as pipes and its arcs as bends, round its corners.
                const auto corners = bendPathFrom(piece.choice.at("path"));
                const double radius = std::atof(piece.choice.at("radius").c_str());
                const auto ports = pipingPorts(piece.kind, piece.choice);
                const double bore = ports.empty() ? 0.0 : boreOf(ports.front().size, ports.front().outside);
                std::vector<Vec3> c;
                for (const auto& p : corners) c.push_back(piece.placement.apply(p));
                std::vector<double> tangent(c.size(), 0.0);
                for (std::size_t i = 1; i + 1 < c.size(); ++i) {
                    const double angle = std::acos(std::clamp(dot(unit(sub(c[i], c[i - 1])), unit(sub(c[i + 1], c[i]))), -1.0, 1.0));
                    tangent[i] = radius * std::tan(angle / 2.0);
                }
                for (std::size_t i = 0; i + 1 < c.size(); ++i) {
                    const Vec3 d = unit(sub(c[i + 1], c[i]));
                    const Vec3 a = add(c[i], d, tangent[i]), b = add(c[i + 1], d, -tangent[i + 1]);
                    if (norm(sub(b, a)) > 0.5) {
                        out << "PIPE\n    END-POINT " << point(a) << " " << fixed1(bore) << "\n    END-POINT " << point(b) << " " << fixed1(bore)
                            << "\n    FABRICATION-ITEM\n";
                    }
                    if (i + 2 < c.size()) {
                        const Vec3 next = unit(sub(c[i + 2], c[i + 1]));
                        const double angle = std::acos(std::clamp(dot(d, next), -1.0, 1.0)) * 180.0 / kPi;
                        out << "BEND\n    END-POINT " << point(b) << " " << fixed1(bore) << "\n    END-POINT " << point(add(c[i + 1], next, tangent[i + 1]))
                            << " " << fixed1(bore) << "\n    CENTRE-POINT " << point(c[i + 1]) << "\n    ANGLE " << fixed1(angle * 100.0) << "\n    BEND-RADIUS "
                            << fixed1(radius) << "\n    SKEY BEBW\n    FABRICATION-ITEM\n";
                    }
                }
                break;
            }
            case PipingKind::Elbow: {
                const auto e = ends(piece);
                const auto ports = pipingPorts(piece.kind, piece.choice);
                const std::string skey = component("ELBOW", "ELBW", piece);
                if (e.size() == 2) {
                    const Vec3 centre = meeting(e[0].first, directionOf(piece, ports[0]), e[1].first, directionOf(piece, ports[1]));
                    out << "    CENTRE-POINT " << point(centre) << "\n";
                    const double angle = std::acos(std::clamp(dot(unit(directionOf(piece, ports[0])), unit(directionOf(piece, ports[1]))), -1.0, 1.0));
                    out << "    ANGLE " << fixed1((180.0 - angle * 180.0 / kPi) * 100.0) << "\n";
                }
                finish(skey, piece);
                break;
            }
            case PipingKind::Tee: {
                const auto e = ends(piece);
                out << "TEE\n";
                if (e.size() == 3) {
                    out << "    END-POINT " << point(e[0].first) << " " << fixed1(boreOf(e[0].second.size, e[0].second.outside)) << "\n";
                    out << "    END-POINT " << point(e[1].first) << " " << fixed1(boreOf(e[1].second.size, e[1].second.outside)) << "\n";
                    out << "    CENTRE-POINT " << point(piece.placement.apply({0, 0, 0})) << "\n";
                    out << "    BRANCH1-POINT " << point(e[2].first) << " " << fixed1(boreOf(e[2].second.size, e[2].second.outside)) << "\n";
                }
                finish("TEBW", piece);
                break;
            }
            case PipingKind::Reducer: finish(component("REDUCER-CONCENTRIC", "RCBW", piece), piece); break;
            case PipingKind::Cap: finish(component("CAP", "KABW", piece), piece); break;
            case PipingKind::Flange: {
                const auto type = piece.choice.count("type") ? piece.choice.at("type") : std::string();
                finish(component("FLANGE", type == "01" || type == "so" ? "FLSO" : type == "05" || type == "bl" ? "FLBL" : "FLWN", piece), piece);
                break;
            }
            case PipingKind::Gasket: {
                out << "GASKET\n    END-POINT " << point(piece.placement.apply({0, 0, 0})) << "\n    END-POINT "
                    << point(piece.placement.apply({0, 2.0, 0})) << "\n";
                finish("", piece);
                break;
            }
            case PipingKind::Studs: {
                // One stud each; their thread and length from the name ("Stud bolt M16 x 80 ...").
                int diameter = 0, length = 0, count = 0;
                if (std::sscanf(piece.name.c_str(), "Stud bolts %d x M%d x %d", &count, &diameter, &length) != 3) {
                    std::sscanf(piece.name.c_str(), "Stud bolt M%d x %d", &diameter, &length);
                }
                out << "BOLT\n    BOLT-DIA " << diameter << "\n    BOLT-LENGTH " << length << "\n    BOLT-QUANTITY " << piece.quantity
                    << "\n    BOLT-ITEM-DESCRIPTION " << piece.name << "\n";
                break;
            }
            case PipingKind::Valve: {
                const std::string type = piece.choice.count("type") ? piece.choice.at("type") : std::string();
                if (type == "flowmeter") {
                    finish(component("INSTRUMENT", "IIFL", piece), piece);
                    break;
                }
                const std::map<std::string, std::string> skeys = {{"gate", "VTFL"}, {"globe", "VGFL"}, {"ball", "VBFL"},
                                                                  {"butterfly", "VYFL"}, {"check", "CKFL"}, {"strainer", "FYFL"}};
                const auto skey = skeys.find(type);
                finish(component("VALVE", skey != skeys.end() ? skey->second : "VVFL", piece), piece);
                break;
            }
            case PipingKind::Olet: {
                const auto e = ends(piece);
                out << "OLET\n    CENTRE-POINT " << point(piece.placement.apply({0, 0, 0})) << "\n";
                if (!e.empty()) out << "    BRANCH1-POINT " << point(e[0].first) << " " << fixed1(boreOf(e[0].second.size, e[0].second.outside)) << "\n";
                {
                    // Isogen: weldolet WTBW, sockolet SKSW, thredolet THSC.
                    const std::string type = piece.choice.count("type") ? piece.choice.at("type") : std::string();
                    finish(type == "sockolet" ? "SKSW" : type == "thredolet" ? "THSC" : "WTBW", piece);
                }
                break;
            }
            case PipingKind::PlasticFitting:
            case PipingKind::ThreadedFitting:
            case PipingKind::PressFitting: {
                const std::string type = piece.choice.count("type") ? piece.choice.at("type") : std::string();
                const std::string end = piece.kind == PipingKind::ThreadedFitting ? "SC" : "SW";
                const auto e = ends(piece);
                if (type == "tee" && e.size() == 3) {
                    out << "TEE\n    END-POINT " << point(e[0].first) << " " << fixed1(boreOf(e[0].second.size, e[0].second.outside)) << "\n    END-POINT "
                        << point(e[1].first) << " " << fixed1(boreOf(e[1].second.size, e[1].second.outside)) << "\n    CENTRE-POINT "
                        << point(piece.placement.apply({0, 0, 0})) << "\n    BRANCH1-POINT " << point(e[2].first) << " "
                        << fixed1(boreOf(e[2].second.size, e[2].second.outside)) << "\n";
                    finish("TE" + end, piece);
                } else if (type.rfind("elbow", 0) == 0) {
                    component("ELBOW", "", piece);
                    out << "    CENTRE-POINT " << point(piece.placement.apply({0, 0, 0})) << "\n";
                    finish("EL" + end, piece);
                } else if (type == "reducer") {
                    finish(component("REDUCER-CONCENTRIC", "RC" + end, piece), piece);
                } else if (type == "cap" || type == "plug") {
                    finish(component("CAP", "KA" + end, piece), piece);
                } else if (type == "union") {
                    finish(component("UNION", "UN" + end, piece), piece);
                } else {
                    finish(component("COUPLING", "CO" + end, piece), piece);
                }
                break;
            }
            case PipingKind::ExpansionJoint: finish(component("MISC-COMPONENT", "EXBW", piece), piece); break;
            case PipingKind::Support: {
                out << "SUPPORT\n    CO-ORDS " << point(piece.placement.apply({0, 0, 0})) << " 0.0\n";
                // Isogen has one support SKEY (01HG); its kind goes in the description.
                finish("01HG", piece);
                break;
            }
            case PipingKind::Instrument: {
                out << "INSTRUMENT\n    CO-ORDS " << point(piece.placement.apply({0, 0, 0})) << " 15.0\n";
                finish("IDSC", piece);  // an instrument with a dial, screwed
                break;
            }
            default: break;  // insulation goes with the pipeline's spec
        }
    }
    return out.str();
}

std::vector<LineListRow> lineList(const std::vector<PipeRoute>& routes) {
    std::vector<LineListRow> rows;
    for (const PipeRoute& route : routes) {
        std::map<std::string, std::string> spec;
        for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
        const RoutePlan plan = planRoute(route);
        LineListRow row;
        row.line = route.name;
        std::vector<std::string> sizes;
        for (const PipeRun& run : route.runs) {
            const std::string s = run.size.empty() ? spec["size"] : run.size;
            if (std::find(sizes.begin(), sizes.end(), s) == sizes.end()) sizes.push_back(s);
        }
        for (std::size_t i = 0; i < sizes.size(); ++i) row.sizes += (i ? ", " : "") + sizes[i];
        const std::string system = spec["system"];
        row.pipeClass = system == "butt-weld" || system.empty() ? pipingOptionName("standard", spec["standard"]) + ", " + spec["flangeRating"]
                                                                : pipingOptionName("system", system);
        row.medium = pipingOptionName("medium", spec["medium"]);
        row.pressure = spec["designPressure"].empty() || spec["designPressure"] == "none" ? spec["flangeRating"] : spec["designPressure"] + " bar";
        row.temperature = spec["temperature"] == "none" || spec["temperature"].empty() ? std::string() : spec["temperature"] + " °C";
        row.insulation = spec["insulation"] == "none" || spec["insulation"].empty()
                             ? std::string()
                             : pipingOptionName("insulation", spec["insulation"]);
        row.pipeLength = plan.pipeLength;
        row.welds = static_cast<int>(plan.welds.size());
        row.problems = static_cast<int>(plan.problems.size());
        rows.push_back(row);
    }
    return rows;
}

}  // namespace ctrl3d::core::piping
