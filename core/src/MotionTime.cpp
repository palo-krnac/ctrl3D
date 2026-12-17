// Motion over time: a move profile (trapezoid or S-curve) of one element, the drive stepped through
// it - the motor's speed, torque and power, every element's loads with the inertias reflected through
// the ratios and efficiencies, a winder's growing diameter and tapered tension - checked against the
// ratings.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>

#include "ctrl3d/core/Motion.h"

namespace ctrl3d::core::motion {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string num(double v, int digits = 4) {
    char buffer[40];
    std::snprintf(buffer, sizeof buffer, "%.*g", digits, v);
    return buffer;
}

// A stretch of constant jerk: its length, the acceleration it starts with, its jerk.
struct Piece {
    double T = 0.0, a0 = 0.0, j = 0.0;
};

std::vector<Piece> accelPieces(double v, double a, double j) {
    if (v <= 0.0 || a <= 0.0) return {};
    if (j <= 0.0) return {{v / a, a, 0.0}};
    if (v * j >= a * a) {
        const double tj = a / j, tc = v / a - tj;
        return {{tj, 0.0, j}, {tc, a, 0.0}, {tj, a, -j}};
    }
    const double ap = std::sqrt(v * j), tj = ap / j;
    return {{tj, 0.0, j}, {tj, ap, -j}};
}
double distanceOf(const std::vector<Piece>& pieces) {
    double s = 0.0, v = 0.0;
    for (const Piece& p : pieces) {
        s += v * p.T + p.a0 * p.T * p.T / 2.0 + p.j * p.T * p.T * p.T / 6.0;
        v += p.a0 * p.T + p.j * p.T * p.T / 2.0;
    }
    return s;
}

// One move of 'distance' (its sign its way) at most 'v', in base units (m or rev).
std::vector<Piece> movePieces(double distance, double v, double a, double j, double run) {
    std::vector<Piece> out;
    const double sign = distance < 0.0 ? -1.0 : 1.0, d = std::fabs(distance);
    double speed = v, cruise = run;
    if (run <= 0.0) {
        const double sa = distanceOf(accelPieces(v, a, j));
        if (2.0 * sa <= d) {
            cruise = (d - 2.0 * sa) / v;
        } else {
            double lo = 0.0, hi = v;
            for (int k = 0; k < 60; ++k) {
                const double mid = (lo + hi) / 2.0;
                (2.0 * distanceOf(accelPieces(mid, a, j)) > d ? hi : lo) = mid;
            }
            speed = lo;
            cruise = 0.0;
        }
    }
    const auto up = accelPieces(speed, a, j);
    for (const Piece& p : up) out.push_back({p.T, sign * p.a0, sign * p.j});
    if (cruise > 0.0) out.push_back({cruise, 0.0, 0.0});
    for (const Piece& p : up) out.push_back({p.T, -sign * p.a0, -sign * p.j});
    return out;
}

// The whole profile in base units: m (or rev), m/s (rev/s), m/s2 (rev/s2).
std::vector<Piece> profilePieces(const MoveProfile& p, bool linear) {
    const double d = linear ? p.distance / 1000.0 : p.distance;
    const double v = linear ? p.speed : p.speed / 60.0;
    double a = linear ? p.accel : p.accel / (2.0 * kPi);
    if (a <= 0.0) a = p.ramp > 0.0 ? v / p.ramp : v * 10.0;
    const double j = linear ? p.jerk : p.jerk / (2.0 * kPi);
    std::vector<Piece> out;
    for (int c = 0; c < std::max(1, p.cycles); ++c) {
        for (const double way : p.back ? std::vector<double>{1.0, -1.0} : std::vector<double>{1.0}) {
            const auto move = movePieces(way * d, v, a, j, p.run);
            out.insert(out.end(), move.begin(), move.end());
            if (p.dwell > 0.0) out.push_back({p.dwell, 0.0, 0.0});
        }
    }
    return out;
}

double totalTime(const std::vector<Piece>& pieces) {
    double t = 0.0;
    for (const Piece& p : pieces) t += p.T;
    return t;
}

// Its points every 'dt' and at its end, in base units.
std::vector<ProfilePoint> sample(const std::vector<Piece>& pieces, double dt) {
    std::vector<ProfilePoint> out;
    const double total = totalTime(pieces);
    std::size_t i = 0;
    double start = 0.0, s0 = 0.0, v0 = 0.0;
    const std::size_t steps = static_cast<std::size_t>(std::ceil(total / dt - 1e-9));
    for (std::size_t k = 0; k <= steps; ++k) {
        const double t = std::min(total, k * dt);
        while (i < pieces.size() && t > start + pieces[i].T + 1e-12) {
            const Piece& p = pieces[i];
            s0 += v0 * p.T + p.a0 * p.T * p.T / 2.0 + p.j * p.T * p.T * p.T / 6.0;
            v0 += p.a0 * p.T + p.j * p.T * p.T / 2.0;
            start += p.T;
            ++i;
        }
        ProfilePoint pt;
        pt.t = t;
        if (i < pieces.size()) {
            const Piece& p = pieces[i];
            const double tau = t - start;
            pt.accel = p.a0 + p.j * tau;
            pt.speed = v0 + p.a0 * tau + p.j * tau * tau / 2.0;
            pt.position = s0 + v0 * tau + p.a0 * tau * tau / 2.0 + p.j * tau * tau * tau / 6.0;
        } else {
            pt.position = s0;
            pt.speed = 0.0;
        }
        if (std::fabs(pt.speed) < 1e-12) pt.speed = 0.0;
        out.push_back(pt);
    }
    return out;
}

bool working(ElementType t) {
    return t == ElementType::Winder || t == ElementType::Roll || t == ElementType::RotaryLoad || t == ElementType::LinearLoad;
}
double passEta(const Element& e) {
    switch (e.type) {
        case ElementType::Coupling:
        case ElementType::Gearbox:
        case ElementType::Screw:
        case ElementType::Rack:
        case ElementType::Belt: return std::clamp(e.param("eta"), 0.01, 1.0);
        default: return 1.0;
    }
}
// Its own inertia where it moves: kgm2 on its input shaft, or kg on a linear input.
double ownInertia(const Element& e) {
    switch (e.type) {
        case ElementType::Motor:
        case ElementType::Coupling:
        case ElementType::Screw:
        case ElementType::Rack:
        case ElementType::Belt:
        case ElementType::Roll:
        case ElementType::RotaryLoad: return e.param("J");
        case ElementType::Gearbox: return e.param("J1");
        case ElementType::LinearLoad: return e.param("m");
        case ElementType::Winder: {
            const double d = e.param("D") / 1000.0, d0 = e.param("D0") / 1000.0;
            return kPi * e.param("rho") * e.param("b") / 1000.0 * (std::pow(d, 4) - std::pow(d0, 4)) / 32.0 + e.param("Jc");
        }
        default: return 0.0;
    }
}

struct Stat {
    double peak = 0.0, sq = 0.0;
    void add(double v, double dt) {
        peak = std::max(peak, std::fabs(v));
        sq += v * v * dt;
    }
};

}  // namespace

std::vector<ProfilePoint> plannedProfile(const MoveProfile& profile, bool linear, double dt) {
    auto points = sample(profilePieces(profile, linear), std::max(1e-5, dt));
    for (ProfilePoint& p : points) {
        if (linear) {
            p.position *= 1000.0;
        } else {
            p.speed *= 60.0;
            p.accel *= 2.0 * kPi;
        }
    }
    return points;
}

Sizing size(const Model& model, const MoveProfile& profile, double dt) {
    Sizing out;
    const Result nominal = solve(model);
    if (!nominal.problems.empty()) {
        out.problems = nominal.problems;
        return out;
    }
    const std::size_t n = model.elements.size();
    std::map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < n; ++i) index[model.elements[i].tag] = i;
    // The profile's element, and the motor that drives it.
    std::size_t at = n;
    for (std::size_t i = 0; i < n; ++i) {
        if (profile.element.empty() ? working(model.elements[i].type) : model.elements[i].tag == profile.element) {
            at = i;
            break;
        }
    }
    if (at == n) {
        out.problems.push_back(profile.element.empty() ? "no load, winder or roll to move" : "no element " + profile.element);
        return out;
    }
    std::size_t root = at;
    for (int guard = 0; model.elements[root].type != ElementType::Motor && guard < 1000; ++guard) root = index.at(model.elements[root].from);
    out.element = model.elements[at].tag;
    out.linear = nominal.elements[at].out.linear;
    std::vector<std::vector<std::size_t>> children(n);
    for (std::size_t i = 0; i < n; ++i) {
        if (model.elements[i].type != ElementType::Motor) children[index.at(model.elements[i].from)].push_back(i);
    }
    std::vector<std::size_t> tree;  // the motor's elements, parents first
    std::function<void(std::size_t)> walk = [&](std::size_t i) {
        tree.push_back(i);
        for (const std::size_t c : children[i]) walk(c);
    };
    walk(root);
    // The planned profile; a long one stepped coarser.
    const auto pieces = profilePieces(profile, out.linear);
    out.cycleTime = totalTime(pieces) / std::max(1, profile.cycles);
    if (totalTime(pieces) <= 0.0) {
        out.problems.push_back("the move takes no time: give its distance, speed and acceleration");
        return out;
    }
    const double step = std::max(dt, totalTime(pieces) / 20000.0);
    const auto points = sample(pieces, step);
    const std::size_t every = std::max<std::size_t>(1, points.size() / 4000);

    Model m = model;
    std::vector<Stat> in(n), outLoad(n);
    std::vector<double> peakSpeed(n, 0.0);
    Stat motor, power;
    double meanSpeed = 0.0, meanPower = 0.0, regen = 0.0, regenPeak = 0.0, loadJ = 0.0;
    std::vector<bool> full(n, false);
    std::size_t firstWinder = n;
    for (const std::size_t i : tree) {
        if (model.elements[i].type == ElementType::Winder && firstWinder == n) firstWinder = i;
    }
    for (std::size_t k = 0; k < points.size(); ++k) {
        const ProfilePoint& p = points[k];
        const double h = k + 1 < points.size() ? points[k + 1].t - p.t : 0.0;  // the time this point stands for
        // The profile in the element's own units: m/s, m/s2 or min-1, min-1/s.
        const double v = out.linear ? p.speed : p.speed * 60.0;
        const double a = out.linear ? p.accel : p.accel * 60.0;
        const double sgn = v > 1e-12 ? 1.0 : v < -1e-12 ? -1.0 : 0.0;
        // The model as it stands: its loads mirrored for a move back, so the efficiencies go the right way.
        Model now = m;
        for (const std::size_t i : tree) {
            Element& e = now.elements[i];
            if (e.type == ElementType::Motor) e.params["n"] = 1000.0;
            if (e.type == ElementType::LinearLoad) {
                if (sgn == 0.0) e.params["mu"] = 0.0, e.params["F"] = 0.0;
                if (sgn < 0.0) e.params["angle"] = -e.param("angle");
            }
            if (sgn == 0.0 && e.type == ElementType::RotaryLoad) e.params["M"] = 0.0;
            if (sgn == 0.0 && e.type == ElementType::Roll) e.params["F"] = 0.0;
            if (e.type == ElementType::Winder) {
                const double d0 = e.param("D0"), dmax = e.param("Dmax");
                const double taper = dmax > d0 ? std::clamp(e.param("taper"), 0.0, 1.0) * (e.param("D") - d0) / (dmax - d0) : 0.0;
                e.params["T"] = model.elements[i].param("T") * (1.0 - taper);
                if (sgn < 0.0) e.kind = e.kind == "unwinding" ? "winding" : "unwinding";
            }
        }
        const Result r = solve(now);
        if (!r.problems.empty()) {
            out.problems = r.problems;
            return out;
        }
        const double ratio = r.elements[at].out.speed / 1000.0;
        if (std::fabs(ratio) < 1e-15) {
            out.problems.push_back(out.element + ": the motor does not move it");
            return out;
        }
        const double nm = v / ratio;                     // min-1
        const double wm = nm * 2.0 * kPi / 60.0;         // rad/s
        const double am = a / ratio * 2.0 * kPi / 60.0;  // rad/s2
        const double side = sgn < 0.0 ? -1.0 : 1.0;      // the static loads back from the mirror
        // Each element's motion per radian of the motor (rad/rad or m/rad), its inertia reflected.
        std::vector<double> g(n, 0.0), jm(n, 0.0), jfree(n, 0.0);
        for (const std::size_t i : tree) {
            const AxisState& s = r.elements[i].in;
            g[i] = model.elements[i].type == ElementType::Motor ? 1.0 : s.linear ? s.speed / (1000.0 * 2.0 * kPi / 60.0) : s.speed / 1000.0;
        }
        const bool driving = am * wm > 0.0;
        std::function<void(std::size_t)> reflect = [&](std::size_t i) {
            const double own = ownInertia(now.elements[i]);
            double below = 0.0, belowFree = 0.0;
            for (const std::size_t c : children[i]) {
                reflect(c);
                below += jm[c];
                belowFree += jfree[c];
            }
            const double eta = passEta(now.elements[i]);
            jm[i] = own * g[i] * g[i] + below * (driving ? 1.0 / eta : eta);
            jfree[i] = own * g[i] * g[i] + belowFree;
        };
        reflect(root);
        // Each element's input: its static load and the inertia it accelerates.
        std::vector<double> total(n, 0.0);
        for (const std::size_t i : tree) total[i] = side * r.elements[i].in.load + (g[i] > 0.0 ? jm[i] * am / g[i] : 0.0);
        for (const std::size_t i : tree) {
            double o = 0.0;
            for (const std::size_t c : children[i]) o += total[c];
            if (children[i].empty()) o = total[i];
            in[i].add(total[i], h);
            outLoad[i].add(o, h);
            const AxisState& s = r.elements[i].in;
            peakSpeed[i] = std::max(peakSpeed[i], std::fabs(s.speed / 1000.0 * nm));
        }
        const double mm = total[root];
        const double pw = mm * wm;
        motor.add(mm, h);
        power.add(pw, h);
        meanSpeed += std::fabs(nm) * h;
        meanPower += pw * h;
        if (pw < 0.0) regen += -pw * h, regenPeak = std::max(regenPeak, -pw);
        loadJ = std::max(loadJ, jfree[root] - ownInertia(now.elements[root]));
        out.motorInertia = ownInertia(now.elements[root]);
        if (k % every == 0 || k + 1 == points.size()) {
            Sample smp;
            smp.t = p.t;
            smp.position = out.linear ? p.position * 1000.0 : p.position;
            smp.speed = p.speed * (out.linear ? 1.0 : 60.0);
            smp.accel = p.accel * (out.linear ? 1.0 : 2.0 * kPi);
            smp.motorSpeed = nm;
            smp.motorTorque = mm;
            smp.motorPower = pw;
            if (firstWinder != n) {
                smp.diameter = m.elements[firstWinder].param("D");
                smp.tension = now.elements[firstWinder].param("T");
            }
            out.samples.push_back(smp);
        }
        // The winders' rolls grow (or shrink) with the web that passed.
        for (const std::size_t i : tree) {
            Element& e = m.elements[i];
            if (e.type != ElementType::Winder) continue;
            const double web = r.elements[i].out.speed / 1000.0 * nm * h * 1000.0;  // mm
            const double d = e.param("D"), d0 = e.param("D0"), dmax = e.param("Dmax");
            const double grow = (e.kind == "unwinding" ? -1.0 : 1.0) * 4.0 * e.param("h") * web / kPi;
            const double next = std::sqrt(std::max(0.0, d * d + grow));
            if ((next > dmax || next < d0) && !full[i]) {
                full[i] = true;
                out.warnings.push_back(e.tag + ": its roll reaches " + (next > dmax ? "its largest diameter" : "its core"));
            }
            e.params["D"] = std::clamp(next, d0, dmax);
        }
    }
    const double time = std::max(1e-9, points.back().t);
    const int cycles = std::max(1, profile.cycles);
    out.peakTorque = motor.peak;
    out.rmsTorque = std::sqrt(motor.sq / time);
    out.peakPower = power.peak;
    out.meanPower = meanPower / time;
    out.meanSpeed = meanSpeed / time;
    out.regenEnergy = regen / cycles;
    out.regenPeak = regenPeak;
    out.loadInertia = loadJ;
    out.inertiaRatio = out.motorInertia > 0.0 ? loadJ / out.motorInertia : 0.0;
    // Each element's loads and its ratings.
    for (const std::size_t i : tree) {
        const Element& e = model.elements[i];
        ElementLoads l;
        l.tag = e.tag;
        l.linearIn = nominal.elements[i].in.linear;
        l.linearOut = nominal.elements[i].out.linear;
        l.peakIn = in[i].peak;
        l.rmsIn = std::sqrt(in[i].sq / time);
        l.peakOut = outLoad[i].peak;
        l.rmsOut = std::sqrt(outLoad[i].sq / time);
        l.peakSpeedIn = peakSpeed[i];
        const auto rate = [&](double value, double rating, const std::string& what) {
            if (rating <= 0.0) return;
            l.use = std::max(l.use, value / rating);
            if (value > rating) l.warnings.push_back(what + " " + num(value) + " over " + num(rating));
        };
        switch (e.type) {
            case ElementType::Motor: {
                const double mn = 9550.0 * e.param("P") / std::max(1.0, e.param("nN"));
                const double mmax = e.param("Mmax") > 0.0 ? e.param("Mmax") : 2.5 * mn;
                out.peakSpeed = l.peakSpeedIn;
                rate(out.peakTorque, mmax, "peak torque (Nm): its maximum");
                rate(out.rmsTorque, mn, "RMS torque (Nm): its rated");
                rate(out.peakSpeed, e.param("nmax"), "speed (min-1): its maximum");
                const double limit = e.kind == "servo" ? 10.0 : e.kind == "stepper" ? 5.0 : 0.0;
                if (limit > 0.0 && out.inertiaRatio > limit) {
                    l.warnings.push_back("the load's inertia " + num(out.inertiaRatio, 3) + " times its own, over " + num(limit) +
                                         ": a gearbox, a larger ratio or a motor with more inertia");
                }
                break;
            }
            case ElementType::Coupling:
                rate(l.peakIn, 2.0 * e.param("TKN"), "peak torque (Nm): its maximum TKmax");
                rate(l.rmsIn, e.param("TKN"), "RMS torque (Nm): its rated TKN");
                rate(l.peakSpeedIn, e.param("nmax"), "speed (min-1): its maximum");
                break;
            case ElementType::Gearbox:
                rate(l.peakOut, e.param("T2B"), "peak output torque (Nm): its maximum T2B");
                rate(l.rmsOut, e.param("T2N"), "RMS output torque (Nm): its rated T2N");
                rate(l.peakSpeedIn, e.param("n1max"), "input speed (min-1): its maximum n1max");
                break;
            case ElementType::Screw:
            case ElementType::Rack:
            case ElementType::Belt: rate(l.peakOut, e.param("Fmax"), "peak force (N): its rated"); break;
            default: break;
        }
        for (const std::string& w : l.warnings) out.warnings.push_back(e.tag + ": " + w);
        out.elements.push_back(l);
    }
    return out;
}

}  // namespace ctrl3d::core::motion
