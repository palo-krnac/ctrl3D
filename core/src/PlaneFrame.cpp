#include "ctrl3d/core/PlaneFrame.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

using Mat = std::array<std::array<double, 6>, 6>;
using Six = std::array<double, 6>;

// A symmetric matrix kept by columns from their first entry down to the diagonal, and its L D Lᵀ.
class Envelope {
public:
    explicit Envelope(std::vector<int> first) : m_first(std::move(first)), m_start(m_first.size() + 1, 0) {
        for (std::size_t j = 0; j < m_first.size(); ++j) m_start[j + 1] = m_start[j] + static_cast<int>(j) - m_first[j] + 1;
        m_value.assign(static_cast<std::size_t>(m_start.back()), 0.0);
    }
    double& at(int i, int j) { return m_value[static_cast<std::size_t>(m_start[static_cast<std::size_t>(j)] + i - m_first[static_cast<std::size_t>(j)])]; }
    // How many pivots came out negative; -1 when one is nothing.
    int factor() {
        int negative = 0;
        const int n = static_cast<int>(m_first.size());
        double largest = 0.0;
        for (int j = 0; j < n; ++j) largest = std::max(largest, std::fabs(at(j, j)));
        for (int j = 0; j < n; ++j) {
            const int fj = m_first[static_cast<std::size_t>(j)];
            for (int i = fj; i < j; ++i) {
                double sum = at(i, j);
                for (int k = std::max(fj, m_first[static_cast<std::size_t>(i)]); k < i; ++k) sum -= at(k, i) * at(k, j);
                at(i, j) = sum;  // L D so far
            }
            double pivot = at(j, j);
            for (int i = fj; i < j; ++i) {
                const double l = at(i, j) / at(i, i);
                pivot -= l * at(i, j);
                at(i, j) = l;
            }
            // The rows above were kept as L D: the sum over k needs L of one and L D of the other.
            at(j, j) = pivot;
            if (std::fabs(pivot) <= 1e-13 * largest) return -1;
            if (pivot < 0.0) ++negative;
        }
        return negative;
    }
    void solve(std::vector<double>& b) {
        const int n = static_cast<int>(m_first.size());
        for (int j = 0; j < n; ++j)
            for (int i = m_first[static_cast<std::size_t>(j)]; i < j; ++i) b[static_cast<std::size_t>(j)] -= at(i, j) * b[static_cast<std::size_t>(i)];
        for (int j = 0; j < n; ++j) b[static_cast<std::size_t>(j)] /= at(j, j);
        for (int j = n - 1; j >= 0; --j)
            for (int i = m_first[static_cast<std::size_t>(j)]; i < j; ++i) b[static_cast<std::size_t>(i)] -= at(i, j) * b[static_cast<std::size_t>(j)];
    }

private:
    std::vector<int> m_first, m_start;
    std::vector<double> m_value;
};

struct Local {
    double c = 1.0, s = 0.0, L = 0.0;
};
Local localOf(const PlaneFrame& f, const FrameBar& bar) {
    const FrameNode& a = f.nodes[static_cast<std::size_t>(bar.a)];
    const FrameNode& b = f.nodes[static_cast<std::size_t>(bar.b)];
    Local l;
    l.L = std::hypot(b.x - a.x, b.y - a.y);
    l.c = (b.x - a.x) / l.L;
    l.s = (b.y - a.y) / l.L;
    return l;
}

// The bar's stiffness in its own directions, P its compression, and the forces its load (qx, qy its
// own directions) puts on the held ends; the hinges taken out of both.
void barMatrix(const FrameBar& bar, double L, double P, double qx, double qy, Mat& k, Six& f) {
    k = {};
    const double e = bar.EA / L, a = bar.EI / (L * L * L);
    k[0][0] = k[3][3] = e;
    k[0][3] = k[3][0] = -e;
    const std::array<int, 4> at = {1, 2, 4, 5};
    const std::array<std::array<double, 4>, 4> bend = {{{12.0, 6.0 * L, -12.0, 6.0 * L}, {6.0 * L, 4.0 * L * L, -6.0 * L, 2.0 * L * L},
                                                        {-12.0, -6.0 * L, 12.0, -6.0 * L}, {6.0 * L, 2.0 * L * L, -6.0 * L, 4.0 * L * L}}};
    const std::array<std::array<double, 4>, 4> geom = {{{36.0, 3.0 * L, -36.0, 3.0 * L}, {3.0 * L, 4.0 * L * L, -3.0 * L, -L * L},
                                                        {-36.0, -3.0 * L, 36.0, -3.0 * L}, {3.0 * L, -L * L, -3.0 * L, 4.0 * L * L}}};
    for (std::size_t i = 0; i < 4; ++i)
        for (std::size_t j = 0; j < 4; ++j) k[static_cast<std::size_t>(at[i])][static_cast<std::size_t>(at[j])] = a * bend[i][j] - P / (30.0 * L) * geom[i][j];
    f = {qx * L / 2.0, qy * L / 2.0, qy * L * L / 12.0, qx * L / 2.0, qy * L / 2.0, -qy * L * L / 12.0};
    for (const int h : {bar.hingeA ? 2 : -1, bar.hingeB ? 5 : -1}) {
        if (h < 0) continue;
        const std::size_t r = static_cast<std::size_t>(h);
        const double pivot = k[r][r];
        if (std::fabs(pivot) < 1e-9) continue;  // the other hinge took it all
        const Mat was = k;
        for (std::size_t i = 0; i < 6; ++i) {
            f[i] -= i == r ? 0.0 : was[i][r] / pivot * f[r];
            for (std::size_t j = 0; j < 6; ++j) k[i][j] = was[i][j] - was[i][r] * was[r][j] / pivot;
        }
        for (std::size_t i = 0; i < 6; ++i) k[i][r] = k[r][i] = 0.0;
        f[r] = 0.0;
    }
}

struct System {
    std::vector<int> number;  // of each node's three moves; -1: held
    std::vector<int> first;
    int count = 0;
};
System numbering(const PlaneFrame& f) {
    System out;
    out.number.assign(f.nodes.size() * 3, -1);
    // A node all of whose bars are hinged there does not turn.
    std::vector<bool> turns(f.nodes.size(), false);
    for (const FrameBar& bar : f.bars) {
        if (!bar.hingeA) turns[static_cast<std::size_t>(bar.a)] = true;
        if (!bar.hingeB) turns[static_cast<std::size_t>(bar.b)] = true;
    }
    for (std::size_t i = 0; i < f.nodes.size(); ++i) {
        const FrameNode& n = f.nodes[i];
        if (!n.holdX) out.number[3 * i] = out.count++;
        if (!n.holdY) out.number[3 * i + 1] = out.count++;
        if (!n.holdTurn && (turns[i] || n.springTurn > 0.0)) out.number[3 * i + 2] = out.count++;
    }
    out.first.resize(static_cast<std::size_t>(out.count));
    for (int i = 0; i < out.count; ++i) out.first[static_cast<std::size_t>(i)] = i;
    for (const FrameBar& bar : f.bars) {
        int low = out.count;
        for (const int node : {bar.a, bar.b})
            for (int k = 0; k < 3; ++k)
                if (const int at = out.number[static_cast<std::size_t>(3 * node + k)]; at >= 0) low = std::min(low, at);
        for (const int node : {bar.a, bar.b})
            for (int k = 0; k < 3; ++k)
                if (const int at = out.number[static_cast<std::size_t>(3 * node + k)]; at >= 0) out.first[static_cast<std::size_t>(at)] = std::min(out.first[static_cast<std::size_t>(at)], low);
    }
    return out;
}

std::array<int, 6> placesOf(const System& s, const FrameBar& bar) {
    std::array<int, 6> out{};
    for (std::size_t k = 0; k < 3; ++k) {
        out[k] = s.number[static_cast<std::size_t>(3 * bar.a) + k];
        out[k + 3] = s.number[static_cast<std::size_t>(3 * bar.b) + k];
    }
    return out;
}

Six toLocal(const Local& l, const Six& g) {
    return {l.c * g[0] + l.s * g[1], -l.s * g[0] + l.c * g[1], g[2], l.c * g[3] + l.s * g[4], -l.s * g[3] + l.c * g[4], g[5]};
}
Six toGlobal(const Local& l, const Six& v) {
    return {l.c * v[0] - l.s * v[1], l.s * v[0] + l.c * v[1], v[2], l.c * v[3] - l.s * v[4], l.s * v[3] + l.c * v[4], v[5]};
}
Mat globalOf(const Local& l, const Mat& k) {
    Mat half{}, out{};
    for (std::size_t j = 0; j < 6; ++j) {
        Six column{};
        for (std::size_t i = 0; i < 6; ++i) column[i] = k[i][j];
        const Six turned = toGlobal(l, column);
        for (std::size_t i = 0; i < 6; ++i) half[i][j] = turned[i];
    }
    for (std::size_t i = 0; i < 6; ++i) out[i] = toGlobal(l, half[i]);
    return out;
}

// The whole frame's matrix with these compressions, and its load.
Envelope assemble(const PlaneFrame& f, const System& s, const std::vector<double>& P, const FrameLoad* load, std::vector<double>* right) {
    Envelope K(s.first);
    for (std::size_t i = 0; i < f.nodes.size(); ++i) {
        const std::array<double, 3> springs = {f.nodes[i].springX, f.nodes[i].springY, f.nodes[i].springTurn};
        for (std::size_t k = 0; k < 3; ++k) {
            const int at = s.number[3 * i + k];
            if (at < 0) continue;
            K.at(at, at) += springs[k];
            if (load != nullptr) (*right)[static_cast<std::size_t>(at)] += load->nodes[i][k];
        }
    }
    for (std::size_t b = 0; b < f.bars.size(); ++b) {
        const FrameBar& bar = f.bars[b];
        const Local l = localOf(f, bar);
        const double qx = load != nullptr ? load->bars[b][0] : 0.0, qy = load != nullptr ? load->bars[b][1] : 0.0;
        Mat k;
        Six q;
        barMatrix(bar, l.L, P[b], l.c * qx + l.s * qy, -l.s * qx + l.c * qy, k, q);
        if (load != nullptr && !load->heat.empty()) q[0] -= bar.EA * load->heat[b], q[3] += bar.EA * load->heat[b];
        const Mat g = globalOf(l, k);
        const Six fg = toGlobal(l, q);
        const auto places = placesOf(s, bar);
        for (std::size_t i = 0; i < 6; ++i) {
            if (places[i] < 0) continue;
            if (load != nullptr) (*right)[static_cast<std::size_t>(places[i])] += fg[i];
            for (std::size_t j = 0; j < 6; ++j)
                if (places[j] >= places[i]) K.at(places[i], places[j]) += g[i][j];
        }
    }
    return K;
}

}  // namespace

void FrameLoad::add(const FrameLoad& other, double factor) {
    for (std::size_t i = 0; i < bars.size(); ++i)
        for (std::size_t k = 0; k < 2; ++k) bars[i][k] += factor * other.bars[i][k];
    for (std::size_t i = 0; i < nodes.size(); ++i)
        for (std::size_t k = 0; k < 3; ++k) nodes[i][k] += factor * other.nodes[i][k];
    if (other.heat.empty()) return;
    heat.resize(bars.size(), 0.0);
    for (std::size_t i = 0; i < heat.size(); ++i) heat[i] += factor * other.heat[i];
}

FrameLoad PlaneFrame::noLoad() const {
    FrameLoad out;
    out.bars.assign(bars.size(), {0.0, 0.0});
    out.nodes.assign(nodes.size(), {0.0, 0.0, 0.0});
    return out;
}

std::optional<FrameResult> PlaneFrame::solve(const FrameLoad& load, bool secondOrder) const {
    const System s = numbering(*this);
    std::vector<double> P(bars.size(), 0.0);
    FrameResult out;
    for (int round = 0; round < (secondOrder ? 25 : 1); ++round) {
        std::vector<double> x(static_cast<std::size_t>(s.count), 0.0);
        Envelope K = assemble(*this, s, P, &load, &x);
        if (K.factor() != 0) return std::nullopt;
        K.solve(x);
        out.rounds = round + 1;
        out.moves.assign(nodes.size(), {0.0, 0.0, 0.0});
        for (std::size_t i = 0; i < nodes.size(); ++i)
            for (std::size_t k = 0; k < 3; ++k)
                if (const int at = s.number[3 * i + k]; at >= 0) out.moves[i][k] = x[static_cast<std::size_t>(at)];
        out.bars.assign(bars.size(), {});
        out.reactions.assign(nodes.size(), {0.0, 0.0, 0.0});
        double change = 0.0, most = 1.0;
        for (std::size_t b = 0; b < bars.size(); ++b) {
            const FrameBar& bar = bars[b];
            const Local l = localOf(*this, bar);
            const double qx = load.bars[b][0], qy = load.bars[b][1];
            Mat k;
            Six q;
            barMatrix(bar, l.L, P[b], l.c * qx + l.s * qy, -l.s * qx + l.c * qy, k, q);
            if (!load.heat.empty()) q[0] -= bar.EA * load.heat[b], q[3] += bar.EA * load.heat[b];
            const auto& ma = out.moves[static_cast<std::size_t>(bar.a)];
            const auto& mb = out.moves[static_cast<std::size_t>(bar.b)];
            const Six u = toLocal(l, {ma[0], ma[1], ma[2], mb[0], mb[1], mb[2]});
            Six r{};
            for (std::size_t i = 0; i < 6; ++i) {
                r[i] = -q[i];
                for (std::size_t j = 0; j < 6; ++j) r[i] += k[i][j] * u[j];
            }
            // What the joints do to the bar's ends, as section forces.
            out.bars[b][0] = {r[0], r[1], -r[2]};
            out.bars[b][1] = {-r[3], -r[4], r[5]};
            const Six g = toGlobal(l, r);
            for (std::size_t i = 0; i < 3; ++i) {
                out.reactions[static_cast<std::size_t>(bar.a)][i] += g[i];
                out.reactions[static_cast<std::size_t>(bar.b)][i] += g[i + 3];
            }
            const double mean = (r[0] - r[3]) / 2.0;
            change = std::max(change, std::fabs(mean - P[b]));
            most = std::max(most, std::fabs(mean));
            P[b] = mean;
        }
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const std::array<bool, 3> held = {nodes[i].holdX || nodes[i].springX > 0.0, nodes[i].holdY || nodes[i].springY > 0.0, nodes[i].holdTurn || nodes[i].springTurn > 0.0};
            for (std::size_t k = 0; k < 3; ++k) out.reactions[i][k] = held[k] ? out.reactions[i][k] - load.nodes[i][k] : 0.0;
        }
        if (round > 0 && change < 1e-5 * most) break;
    }
    return out;
}

std::optional<double> PlaneFrame::buckling(const FrameResult& state, double upTo) const {
    const System s = numbering(*this);
    std::vector<double> P(bars.size(), 0.0);
    const auto stable = [&](double factor) {
        for (std::size_t b = 0; b < bars.size(); ++b) P[b] = factor * (state.bars[b][0].N + state.bars[b][1].N) / 2.0;
        return assemble(*this, s, P, nullptr, nullptr).factor() == 0;
    };
    double low = 0.0, high = 1.0;
    while (stable(high)) {
        low = high;
        if (high >= upTo) return std::nullopt;
        high = std::min(high * 2.0, upTo);
    }
    for (int i = 0; i < 40 && high - low > 1e-7 * high; ++i) {
        const double mid = (low + high) / 2.0;
        (stable(mid) ? low : high) = mid;
    }
    return (low + high) / 2.0;
}

std::vector<std::array<double, 3>> PlaneFrame::bucklingShape(const FrameResult& state, double factor) const {
    const System s = numbering(*this);
    std::vector<double> P(bars.size(), 0.0);
    for (std::size_t b = 0; b < bars.size(); ++b) P[b] = factor * (1.0 - 1e-6) * (state.bars[b][0].N + state.bars[b][1].N) / 2.0;
    Envelope K = assemble(*this, s, P, nullptr, nullptr);
    std::vector<std::array<double, 3>> out(nodes.size(), {0.0, 0.0, 0.0});
    if (K.factor() < 0) return out;
    std::vector<double> x(static_cast<std::size_t>(s.count));
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = 1.0 + 0.37 * std::sin(1.7 * static_cast<double>(i));  // nothing it could be square to
    for (int round = 0; round < 4; ++round) {
        K.solve(x);
        double most = 0.0;
        for (const double each : x) most = std::max(most, std::fabs(each));
        for (double& each : x) each /= most;
    }
    double most = 1e-300;
    for (std::size_t i = 0; i < nodes.size(); ++i)
        for (std::size_t k = 0; k < 3; ++k)
            if (const int at = s.number[3 * i + k]; at >= 0) {
                out[i][k] = x[static_cast<std::size_t>(at)];
                if (k < 2) most = std::max(most, std::fabs(out[i][k]));
            }
    for (auto& each : out)
        for (double& v : each) v /= most;
    return out;
}

}  // namespace ctrl3d::core
