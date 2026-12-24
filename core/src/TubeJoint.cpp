#include "ctrl3d/core/TubeJoint.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ctrl3d::core {

namespace {
constexpr double kPi = 3.14159265358979323846, kE = 210000.0;
bool isRound(ToolboxKind kind) { return kind == ToolboxKind::RoundTube; }
bool isHollow(ToolboxKind kind) {
    return kind == ToolboxKind::SquareTube || kind == ToolboxKind::RectTube || kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube || isRound(kind);
}
}  // namespace

std::optional<TubeSize> tubeSize(ToolboxKind kind, const std::string& size) {
    if (!isHollow(kind) || !toolboxSection(kind, size)) return std::nullopt;
    TubeSize out;
    out.round = isRound(kind);
    if (out.round) {
        if (std::sscanf(size.c_str(), "%lf x %lf", &out.h, &out.t) != 2) return std::nullopt;
        out.b = out.h;
    } else {
        if (std::sscanf(size.c_str(), "%lf x %lf x %lf", &out.h, &out.b, &out.t) != 3) return std::nullopt;
    }
    return out;
}

std::optional<TubeCheck> checkTubeJoint(const TubeJoint& j) {
    const auto chord = tubeSize(j.chordKind, j.chordSize), one = tubeSize(j.braceKind, j.brace1);
    const bool pair = j.type == TubeJointKind::K;
    const auto two = pair ? tubeSize(j.braceKind, j.brace2) : one;
    const SteelGrade* grade = findSteelGrade(j.grade);
    if (!chord || !one || !two || grade == nullptr || j.angle1 < 15.0 || j.angle1 > 90.0 || (pair && (j.angle2 < 15.0 || j.angle2 > 90.0)) || j.weld <= 0.0) return std::nullopt;
    if (chord->round && !one->round) return std::nullopt;  // square braces on a round chord are not in Table 7.2
    if (one->b > chord->b || two->b > chord->b) return std::nullopt;
    TubeCheck c;
    const double fy = grade->fy40, t0 = chord->t, b0 = chord->b, h0 = chord->h, eps = std::sqrt(235.0 / fy);
    const double s1 = std::sin(j.angle1 * kPi / 180.0), s2 = std::sin(j.angle2 * kPi / 180.0);
    const auto section = toolboxSection(j.chordKind, j.chordSize);
    c.gamma = b0 / (2.0 * t0);
    c.beta = pair ? (one->round || chord->round ? (one->b + two->b) / (2.0 * b0) : (one->b + two->b + one->h + two->h) / (4.0 * b0)) : one->b / b0;
    // The braces' toes: how far apart, or how far one runs over the other (1.5, 7.1.2).
    const double foot1 = one->h / s1, foot2 = two->h / s2;
    const bool overlapped = pair && j.gap < 0.0;
    c.overlap = overlapped ? std::min(100.0, -j.gap / std::min(foot1, foot2) * 100.0) : 0.0;
    if (pair) c.eccentricity = ((one->h / (2.0 * s1) + two->h / (2.0 * s2) + j.gap) * s1 * s2 / std::sin((j.angle1 + j.angle2) * kPi / 180.0)) - h0 / 2.0;
    const auto beyond = [&](bool when, const std::string& what) { if (when) c.outside.push_back(what); };
    const double level = std::fabs(j.force1) * std::cos(j.angle1 * kPi / 180.0) + (pair ? std::fabs(j.force2) * std::cos(j.angle2 * kPi / 180.0) : 0.0);
    if (pair) {
        beyond(c.eccentricity > 0.25 * h0 || c.eccentricity < -0.55 * h0, "the eccentricity is out of -0.55 h0 to 0.25 h0 (7.1.5(5))");
        c.moment = level * c.eccentricity / 1000.0;
    }
    // The chord's stress beside the joint; the eccentricity's moment is shared by its two sides.
    const double M0 = std::fabs(j.chordMoment) + std::fabs(c.moment) / 2.0;
    c.n = (std::fabs(j.chordForce) * 1000.0 / section->area + M0 * 1e6 / section->Wely) / fy;
    const bool pressed = j.chordForce < 0.0 || M0 > 0.0;
    if (chord->round) c.k = pressed ? std::min(1.0, 1.0 - 0.3 * c.n * (1.0 + c.n)) : 1.0;
    else c.k = pressed ? std::min(1.0, 1.3 - 0.4 * c.n / std::max(c.beta, 0.01)) : 1.0;
    c.k = std::max(c.k, 0.0);
    c.chordUse = c.n;

    beyond(std::min(j.angle1, pair ? j.angle2 : 90.0) < 30.0, "a brace stands flatter than 30° (7.1.2(3))");
    if (pair && !overlapped) beyond(j.gap < one->t + two->t, "the gap is smaller than the two braces' walls together (7.1.2(6))");
    beyond(overlapped && c.overlap < 25.0, "the overlap is under 25 % (7.1.2(5))");
    beyond(t0 < 2.5 || one->t < 2.5 || two->t < 2.5, "a wall is thinner than 2.5 mm (7.1.1(5))");
    const auto mode = [&](const char* name, double r1, double r2, const char* clause) { c.modes.push_back({name, r1 / 1000.0, pair ? r2 / 1000.0 : 0.0, clause}); };
    const double f0t2 = fy * t0 * t0;
    if (chord->round) {
        // Tables 7.1 and 7.2.
        beyond(c.beta < 0.2, "a brace narrower than 0.2 of the chord");
        beyond(b0 / t0 < 10.0 || b0 / t0 > (j.type == TubeJointKind::X ? 40.0 : 50.0), "the chord's wall is out of the range of the tables");
        beyond(one->b / one->t > 50.0 || two->b / two->t > 50.0 || one->b / one->t < 10.0 || two->b / two->t < 10.0, "a brace's wall is out of the range of the tables");
        const double g = c.gamma;
        if (j.type == TubeJointKind::Y) {
            mode("the chord's face", std::pow(g, 0.2) * c.k * f0t2 / s1 * (2.8 + 14.2 * c.beta * c.beta), 0.0, "Tab. 7.2");
        } else if (j.type == TubeJointKind::X) {
            mode("the chord's face", c.k * f0t2 / s1 * 5.2 / (1.0 - 0.81 * c.beta), 0.0, "Tab. 7.2");
        } else {
            const double kg = std::pow(g, 0.2) * (1.0 + 0.024 * std::pow(g, 1.2) / (1.0 + std::exp(0.5 * j.gap / t0 - 1.33)));
            const double by1 = kg * c.k * f0t2 / s1 * (1.8 + 10.2 * one->b / b0);
            mode("the chord's face", by1, by1 * s1 / s2, "Tab. 7.2");
        }
        if (!overlapped) {
            const auto punch = [&](const TubeSize& s, double sine) { return s.b <= b0 - 2.0 * t0 ? fy / std::sqrt(3.0) * t0 * kPi * s.b * (1.0 + sine) / (2.0 * sine * sine) : 1e300; };
            const double p1 = punch(*one, s1), p2 = punch(*two, s2);
            if (p1 < 1e299 || p2 < 1e299) mode("punching through the chord", std::min(p1, 1e12), std::min(p2, 1e12), "Tab. 7.2");
        }
    } else {
        // Tables 7.8, 7.10, 7.11 and 7.12; a round brace: its diameter for b and h, π/4 of the resistance.
        const double low = pair ? std::max(0.35, 0.1 + 0.01 * b0 / t0) : 0.25;
        for (const auto* s : {&*one, &*two}) {
            beyond(s->round ? s->b / b0 < 0.4 || s->b / b0 > 0.8 : s->b / b0 < low, "a brace too narrow (or, round, too wide) for the chord (Tab. 7.8)");
            beyond(s->round ? s->b / s->t > 50.0 * eps * eps : std::max(s->b, s->h) / s->t > 35.0 || (std::max(s->b, s->h) - 3.0 * s->t) / s->t > 38.0 * eps, "a brace's wall is too slender (Tab. 7.8)");
            if (!pair) break;
        }
        beyond(std::max(b0, h0) / t0 > 35.0 || (std::max(b0, h0) - 3.0 * t0) / t0 > 38.0 * eps, "the chord's wall is too slender (Tab. 7.8)");
        beyond(h0 / b0 < 0.5 || h0 / b0 > 2.0, "the chord is too flat or too tall (Tab. 7.8)");
        if (pair && !overlapped) beyond(j.gap < 0.5 * b0 * (1.0 - c.beta) || j.gap > 1.5 * b0 * (1.0 - c.beta), "the gap is out of 0.5 to 1.5 of b0 (1 - β) (Tab. 7.8)");
        const double shape = one->round ? kPi / 4.0 : 1.0;
        const auto beff = [&](const TubeSize& s) { return std::min(s.b, 10.0 / (b0 / t0) * t0 / s.t * s.b); };
        const auto bep = [&](const TubeSize& s) { return std::min(s.b, 10.0 / (b0 / t0) * s.b); };
        if (!pair) {
            const double eta = one->h / b0, beta = c.beta;
            const auto face = [&](double b) { return c.k * f0t2 / ((1.0 - b) * s1) * (2.0 * eta / s1 + 4.0 * std::sqrt(1.0 - b)); };
            const auto side = [&] {
                double fb = fy;
                if (j.force1 < 0.0) {
                    const double lambda = 3.46 * (h0 / t0 - 2.0) * std::sqrt(1.0 / s1) / (93.9 * eps);
                    const bool hot = j.chordKind == ToolboxKind::HotSquareTube || j.chordKind == ToolboxKind::HotRectTube;
                    const double a = hot ? 0.21 : 0.49, phi = 0.5 * (1.0 + a * (lambda - 0.2) + lambda * lambda);
                    const double chi = lambda <= 0.2 ? 1.0 : std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
                    fb = (j.type == TubeJointKind::X ? 0.8 * s1 : 1.0) * chi * fy;
                } else if (j.type == TubeJointKind::X) {
                    fb = fy;
                }
                return c.k * fb * t0 / s1 * (2.0 * one->h / s1 + 10.0 * t0);
            };
            if (beta <= 0.85) mode("the chord's face", shape * face(beta), 0.0, "Tab. 7.11");
            else mode("the chord's side walls", shape * (beta >= 1.0 ? side() : face(0.85) + (side() - face(0.85)) * (beta - 0.85) / 0.15), 0.0, "Tab. 7.11");
            if (beta > 0.85) mode("the brace itself", shape * fy * one->t * (2.0 * one->h - 4.0 * one->t + 2.0 * beff(*one)), 0.0, "Tab. 7.11");
            if (beta >= 0.85 && beta <= 1.0 - 1.0 / c.gamma) mode("punching through the chord", shape * fy * t0 / (std::sqrt(3.0) * s1) * (2.0 * one->h / s1 + 2.0 * bep(*one)), 0.0, "Tab. 7.11");
            if (j.type == TubeJointKind::X && j.angle1 < 89.9) mode("the chord in shear", fy * 2.0 * h0 * t0 / (std::sqrt(3.0) * s1), 0.0, "Tab. 7.11");
        } else if (!overlapped) {
            const double by = 8.9 * std::sqrt(c.gamma) * c.k * f0t2 * c.beta;
            mode("the chord's face", shape * by / s1, shape * by / s2, "Tab. 7.12");
            const double alpha = one->round ? 0.0 : std::sqrt(1.0 / (1.0 + 4.0 * j.gap * j.gap / (3.0 * t0 * t0)));
            const double Av = (2.0 * h0 + alpha * b0) * t0;
            mode("the chord in shear", fy * Av / (std::sqrt(3.0) * s1), fy * Av / (std::sqrt(3.0) * s2), "Tab. 7.12");
            const auto itself = [&](const TubeSize& s) { return shape * fy * s.t * (2.0 * s.h - 4.0 * s.t + s.b + beff(s)); };
            mode("the brace itself", itself(*one), itself(*two), "Tab. 7.12");
            const auto punch = [&](const TubeSize& s, double sine) { return s.b / b0 <= 1.0 - 1.0 / c.gamma ? shape * fy * t0 / (std::sqrt(3.0) * sine) * (2.0 * s.h / sine + s.b + bep(s)) : 1e12; };
            mode("punching through the chord", punch(*one, s1), punch(*two, s2), "Tab. 7.12");
            // Between the two braces the chord carries its force with the shear beside it.
            const double V = std::max(std::fabs(j.force1) * s1, std::fabs(j.force2) * s2) * 1000.0, Vpl = fy * Av / std::sqrt(3.0);
            const double left = (section->area - Av) * fy + Av * fy * std::sqrt(std::max(0.0, 1.0 - std::pow(V / Vpl, 2.0)));
            c.chordUse = std::max(c.chordUse, std::fabs(j.chordForce) * 1000.0 / std::max(left, 1.0));
        } else {
            // The overlapping brace's walls; the other one by the ratio of their strengths.
            const TubeSize& over = foot1 <= foot2 ? *one : *two;
            const TubeSize& under = foot1 <= foot2 ? *two : *one;
            const double onChord = beff(over), onBrace = std::min(over.b, 10.0 / (under.b / under.t) * under.t / over.t * over.b);
            const double lap = c.overlap;
            const double walls = lap < 50.0 ? onChord + onBrace + 2.0 * over.h * lap / 50.0 - 4.0 * over.t : lap < 80.0 ? onChord + onBrace + 2.0 * over.h - 4.0 * over.t : over.b + onBrace + 2.0 * over.h - 4.0 * over.t;
            const double r = shape * fy * over.t * walls;
            const auto ai = toolboxSection(j.braceKind, foot1 <= foot2 ? j.brace1 : j.brace2), aj = toolboxSection(j.braceKind, foot1 <= foot2 ? j.brace2 : j.brace1);
            const double other = r * aj->area / ai->area;
            mode("the brace itself", foot1 <= foot2 ? r : other, foot1 <= foot2 ? other : r, "Tab. 7.10");
        }
    }
    c.resistance1 = c.resistance2 = 1e300;
    for (const TubeMode& m : c.modes) {
        if (m.resistance1 < c.resistance1) c.resistance1 = m.resistance1, c.governs1 = m.name;
        if (pair && m.resistance2 < c.resistance2) c.resistance2 = m.resistance2, c.governs2 = m.name;
    }
    if (!pair) c.resistance2 = 0.0;
    c.use1 = c.resistance1 > 0.0 ? std::fabs(j.force1) / c.resistance1 : 99.0;
    if (pair) c.use2 = c.resistance2 > 0.0 ? std::fabs(j.force2) / c.resistance2 : 99.0;
    // 7.3.1(4): the weld as strong as the brace's wall across it.
    const double beta = j.grade == "S235" ? 0.8 : j.grade == "S275" ? 0.85 : j.grade == "S355" ? 0.9 : 1.0, thick = std::max(one->t, pair ? two->t : 0.0);
    c.throat = thick * fy * std::sqrt(2.0) * beta * 1.25 / grade->fu;
    c.useWeld = c.throat / j.weld;
    const auto decides = [&](double use, const std::string& what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.use1, "brace 1: " + c.governs1);
    if (pair) decides(c.use2, "brace 2: " + c.governs2);
    decides(c.useWeld, "the weld");
    decides(c.chordUse, "the chord at the joint");
    if (!c.outside.empty()) {
        c.worst = std::max(c.worst, 1.01);
        for (const std::string& what : c.outside) c.notes.push_back(what);
        c.notes.push_back("out of the range the tables hold for: the resistances are not to be relied on");
    }
    if (fy > 355.0) c.notes.push_back("steel over S355: the resistances are to be taken times 0.9 (EN 1993-1-12)");
    if (fy > 355.0) c.worst = std::max(c.worst, std::max(c.use1, c.use2) / 0.9);
    c.notes.push_back("the weld goes all round each brace; at its toe a cut edge of 45° and more is a butt weld");
    if (overlapped) c.notes.push_back("the brace run over has its hidden toe welded first when the braces' upright forces differ by over 20 %");
    return c;
}

std::optional<TrussCheck> checkTruss(const TubeTruss& g) {
    const auto top = toolboxSection(g.topKind, g.top), bottom = toolboxSection(g.bottomKind, g.bottom), web = toolboxSection(g.webKind, g.web);
    const auto topSize = tubeSize(g.topKind, g.top), bottomSize = tubeSize(g.bottomKind, g.bottom), webSize = tubeSize(g.webKind, g.web);
    if (!top || !bottom || !web || !topSize || !bottomSize || !webSize || findSteelGrade(g.grade) == nullptr || g.span < 2000.0 || g.height < 200.0 || g.rise < 0.0 || g.panels < 2 ||
        g.panels % 2 != 0 || g.panels > 40 || g.limit <= 0.0) return std::nullopt;
    TrussCheck c;
    const double pitch = g.span / g.panels;
    const auto topAt = [&](double x) { return g.height + g.rise * (1.0 - std::fabs(x - g.span / 2.0) / (g.span / 2.0)); };
    PlaneFrame f;
    // The top nodes at every panel, the bottom ones between them: diagonals like W, posts from the
    // bottom nodes up where asked for (then the top chord has nodes over them too).
    std::vector<int> topNodes, bottomNodes;
    const int steps = g.posts ? 2 * g.panels : g.panels;
    std::vector<int> order;
    for (int i = 0; i <= 2 * g.panels; ++i) {
        const double x = pitch * i / 2.0;
        if (i % 2 == 0 || g.posts) {
            topNodes.push_back(static_cast<int>(f.nodes.size()));
            f.nodes.push_back({x, topAt(x)});
        }
        if (i % 2 == 1) {
            bottomNodes.push_back(static_cast<int>(f.nodes.size()));
            f.nodes.push_back({x, 0.0});
        }
    }
    f.nodes[static_cast<std::size_t>(topNodes.front())].holdX = f.nodes[static_cast<std::size_t>(topNodes.front())].holdY = true;
    f.nodes[static_cast<std::size_t>(topNodes.back())].holdY = true;
    const auto bar = [&](int a, int b, const char* role, const SectionValues& v, bool hinged) {
        f.bars.push_back({a, b, kE * v.area, kE * v.Iy, hinged, hinged});
        const FrameNode &p = f.nodes[static_cast<std::size_t>(a)], &q = f.nodes[static_cast<std::size_t>(b)];
        const double L = std::hypot(p.x - q.x, p.y - q.y);
        c.bars.push_back({a, b, role, L, 0.0, 0.0, 0.0, 0.0});
        c.mass += v.mass * L / 1000.0;
    };
    for (int i = 0; i < steps; ++i) bar(topNodes[static_cast<std::size_t>(i)], topNodes[static_cast<std::size_t>(i) + 1], "top", *top, false);
    for (int i = 0; i + 1 < g.panels; ++i) bar(bottomNodes[static_cast<std::size_t>(i)], bottomNodes[static_cast<std::size_t>(i) + 1], "bottom", *bottom, false);
    for (int i = 0; i < g.panels; ++i) {
        const int left = topNodes[static_cast<std::size_t>(g.posts ? 2 * i : i)], right = topNodes[static_cast<std::size_t>(g.posts ? 2 * i + 2 : i + 1)], low = bottomNodes[static_cast<std::size_t>(i)];
        bar(left, low, "diagonal", *web, true);
        bar(low, right, "diagonal", *web, true);
        if (g.posts) bar(low, topNodes[static_cast<std::size_t>(2 * i + 1)], "post", *web, true);
    }
    // Along the top chord, by the plan.
    const auto loaded = [&](double q) {
        FrameLoad load = f.noLoad();
        for (std::size_t i = 0; i < c.bars.size(); ++i) {
            if (c.bars[i].role != "top") continue;
            const FrameNode &a = f.nodes[static_cast<std::size_t>(c.bars[i].a)], &b = f.nodes[static_cast<std::size_t>(c.bars[i].b)];
            load.bars[i] = {0.0, -q * (b.x - a.x) / c.bars[i].length};
        }
        return f.solve(load);
    };
    const auto down = loaded(g.load), up = loaded(g.uplift), service = loaded(g.service);
    if (!down || !up || !service) return std::nullopt;
    c.nodes = f.nodes;
    for (const auto& m : service->moves) c.deflection = std::max(c.deflection, std::fabs(m[1]));
    c.useDeflection = c.deflection / (g.span / g.limit);
    c.reaction = down->reactions[static_cast<std::size_t>(topNodes.front())][1] / 1000.0;
    c.reactionUp = up->reactions[static_cast<std::size_t>(topNodes.front())][1] / 1000.0;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    for (std::size_t i = 0; i < c.bars.size(); ++i) {
        TrussBar& each = c.bars[i];
        each.force = -down->bars[i][0].N / 1000.0;
        each.forceUp = -up->bars[i][0].N / 1000.0;
        const bool isTop = each.role == "top", isBottom = each.role == "bottom";
        const double q = isTop ? 1.0 : 0.0;
        for (const auto& [state, load] : std::vector<std::pair<const FrameResult*, double>>{{&*down, g.load}, {&*up, g.uplift}}) {
            const double Ma = state->bars[i][0].M / 1e6, Mb = state->bars[i][1].M / 1e6;
            const double mid = (Ma + Mb) / 2.0 + q * load * std::pow(each.length / 1000.0, 2.0) / 8.0;
            const double M = std::max({std::fabs(Ma), std::fabs(Mb), std::fabs(mid)}), N = state->bars[i][0].N / 1000.0;
            // BB.1.3: 0.9 of the length in the plane for the chords, 0.75 for the braces welded all round
            // where they are at most 0.6 of the chord's width, out of the plane the holds' distance.
            const bool narrow = webSize->b / std::min(topSize->b, bottomSize->b) <= 0.6 + 1e-9;
            MemberLoads loads;
            loads.N = N;
            loads.My = M;
            loads.LcrY = (isTop || isBottom ? 0.9 : narrow ? 0.75 : 0.9) * each.length;
            loads.LcrZ = isTop ? std::max(g.purlins, g.purlins > 0.0 ? 0.0 : each.length) : isBottom ? g.bottomHolds : (narrow ? 0.75 : 1.0) * each.length;
            const auto check = checkMember(isTop ? g.topKind : isBottom ? g.bottomKind : g.webKind, isTop ? g.top : isBottom ? g.bottom : g.web, g.grade, loads);
            if (!check) return std::nullopt;
            each.use = std::max(each.use, check->worst);
            each.moment = std::max(each.moment, M);
        }
        double& whole = isTop ? c.topUse : isBottom ? c.bottomUse : c.webUse;
        whole = std::max(whole, each.use);
        decides(each.use, isTop ? "the top chord" : isBottom ? "the bottom chord" : "a diagonal or a post");
    }
    // The joints: at each node the two diagonals on the chord, under the load and under the lift.
    for (std::size_t n = 0; n < f.nodes.size(); ++n) {
        std::vector<std::size_t> braces, chords;
        for (std::size_t i = 0; i < c.bars.size(); ++i) {
            if (c.bars[i].a != static_cast<int>(n) && c.bars[i].b != static_cast<int>(n)) continue;
            (c.bars[i].role == "diagonal" ? braces : c.bars[i].role == "post" ? braces : chords).push_back(i);
        }
        braces.erase(std::remove_if(braces.begin(), braces.end(), [&](std::size_t i) { return c.bars[i].role == "post" && braces.size() > 1; }), braces.end());
        if (braces.empty() || chords.empty()) continue;
        const bool onTop = c.bars[chords[0]].role == "top";
        TrussNodeCheck at;
        at.node = static_cast<int>(n);
        double worst = -1.0;
        const auto angleOf = [&](std::size_t i) {
            const FrameNode &a = f.nodes[static_cast<std::size_t>(c.bars[i].a)], &b = f.nodes[static_cast<std::size_t>(c.bars[i].b)];
            const FrameNode &p = f.nodes[static_cast<std::size_t>(c.bars[chords[0]].a)], &q = f.nodes[static_cast<std::size_t>(c.bars[chords[0]].b)];
            const double cos = ((b.x - a.x) * (q.x - p.x) + (b.y - a.y) * (q.y - p.y)) / (std::hypot(b.x - a.x, b.y - a.y) * std::hypot(q.x - p.x, q.y - p.y));
            return std::acos(std::min(1.0, std::fabs(cos))) * 180.0 / kPi;
        };
        for (const bool lifted : {false, true}) {
            const auto force = [&](std::size_t i) { return lifted ? c.bars[i].forceUp : c.bars[i].force; };
            TubeJoint j;
            j.type = braces.size() == 2 ? TubeJointKind::K : TubeJointKind::Y;
            j.chordKind = onTop ? g.topKind : g.bottomKind;
            j.chordSize = onTop ? g.top : g.bottom;
            j.braceKind = g.webKind;
            j.brace1 = j.brace2 = g.web;
            j.grade = g.grade;
            j.angle1 = angleOf(braces[0]);
            j.force1 = force(braces[0]);
            if (braces.size() == 2) j.angle2 = angleOf(braces[1]), j.force2 = force(braces[1]);
            j.gap = g.gap;
            for (const std::size_t i : chords)
                if (std::fabs(force(i)) >= std::fabs(j.chordForce) || i == chords[0]) j.chordForce = force(i);
            j.chordMoment = 0.0;
            const auto& state = lifted ? *up : *down;
            for (const std::size_t i : chords) {
                const std::size_t end = c.bars[i].a == static_cast<int>(n) ? 0 : 1;
                j.chordMoment = std::max(j.chordMoment, std::fabs(state.bars[i][end].M) / 1e6);
            }
            j.weld = 100.0;  // found below: as strong as the brace
            auto check = checkTubeJoint(j);
            if (!check) return std::nullopt;
            j.weld = std::ceil(check->throat * 2.0) / 2.0;
            check = checkTubeJoint(j);
            // The weld is made to fit; it is the tubes that are asked about.
            const double use = std::max({check->use1, check->use2, check->chordUse, check->outside.empty() ? 0.0 : 1.01});
            if (use > worst) worst = use, at.joint = j, at.check = *check;
        }
        if (worst > c.jointUse) c.jointUse = worst, c.worstJoint = static_cast<int>(c.joints.size());
        c.joints.push_back(std::move(at));
    }
    decides(c.jointUse, "a joint");
    decides(c.useDeflection, "the deflection");
    c.notes.push_back("the loads between the top chord's nodes bend it; the eccentricity of the joints is in them, not in the chords' moments");
    c.notes.push_back("the bottom chord has to be held sideways at the distance given: it is pressed when the wind lifts the roof");
    if (g.rise > 0.0) c.notes.push_back("the top chord is broken at the ridge: a splice or a mitre there is not in this check");
    if (g.posts) c.notes.push_back("where a post meets two diagonals only the two diagonals are in the joint's check");
    return c;
}

std::optional<TubeTruss> designTruss(const TubeTruss& given) {
    TubeTruss g = given;
    struct Size {
        double mass, b;
        std::string name;
    };
    const auto ordered = [](ToolboxKind kind, double thin) {
        std::vector<Size> out;
        for (const std::string& size : toolboxSizes(kind)) {
            const auto s = tubeSize(kind, size);
            if (s && s->t >= thin && s->b >= 40.0) out.push_back({toolboxSection(kind, size)->mass, s->b, size});
        }
        std::sort(out.begin(), out.end(), [](const Size& a, const Size& b) { return a.mass < b.mass; });
        return out;
    };
    const auto tops = ordered(g.topKind, 4.0), bottoms = ordered(g.bottomKind, 4.0), webs = ordered(g.webKind, 3.0);
    // For each chord the lightest that carries on its own; then the joints ask for thicker walls.
    std::optional<TubeTruss> best;
    double least = 1e300;
    for (const Size& web : webs) {
        g.web = web.name;
        TubeTruss t = g;
        std::size_t i = 0, j = 0;
        while (i < tops.size() && j < bottoms.size()) {
            t.top = tops[i].name, t.bottom = bottoms[j].name;
            if (tops[i].b < web.b / 0.85) { ++i; continue; }
            if (bottoms[j].b < web.b / 0.85) { ++j; continue; }
            // A gap the tables allow for the narrower chord.
            const double b0 = std::max(tops[i].b, bottoms[j].b), beta = web.b / b0;
            t.gap = std::max(std::ceil(0.5 * b0 * (1.0 - beta) / 5.0) * 5.0 + 5.0, 2.0 * tubeSize(g.webKind, web.name)->t + 2.0);
            const auto c = checkTruss(t);
            if (!c) return std::nullopt;
            if (c->mass >= least) break;  // heavier than what is known already
            if (c->webUse > 1.0) break;
            if (c->worst <= 1.0) {
                best = t;
                least = c->mass;
                break;
            }
            bool top = c->topUse > 1.0, bottom = c->bottomUse > 1.0;
            for (const TrussNodeCheck& n : c->joints)
                if (std::max({n.check.use1, n.check.use2, n.check.chordUse, n.check.outside.empty() ? 0.0 : 1.01}) > 1.0) (n.joint.chordSize == t.top && n.joint.chordKind == t.topKind && c->nodes[static_cast<std::size_t>(n.node)].y > 1.0 ? top : bottom) = true;
            if (!top && !bottom) top = bottom = true;  // the deflection
            if (top) ++i;
            if (bottom) ++j;
        }
    }
    return best;
}

}  // namespace ctrl3d::core
