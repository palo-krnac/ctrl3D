// A G-code job: kept as text, run as a timeline.

#include "ctrl3d/core/GCodeJob.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace ctrl3d::core::gcode {

namespace {
std::string num(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.10g", v);
    return b;
}
std::vector<std::string> split(const std::string& text, char by) {
    std::vector<std::string> out;
    std::string cur;
    for (const char c : text) {
        if (c == by) out.push_back(cur), cur.clear();
        else cur += c;
    }
    out.push_back(cur);
    return out;
}
}  // namespace

std::string jobText(const Job& job) {
    std::ostringstream out;
    out << "job|" << job.name << "\ndialect|" << dialectName(job.dialect) << "\nmachine|" << num(job.machine.rapid) << "|" << num(job.machine.arcTolerance)
        << "|" << num(job.machine.cornerTolerance) << "\n";
    for (int a = 0; a < kAxes; ++a) {
        const Axis& x = job.machine.axes[a];
        out << "axis|" << axisName(a) << "|" << num(x.speed) << "|" << num(x.accel) << "|" << num(x.jerk) << "|" << num(x.low) << "|" << num(x.high) << "|"
            << num(x.mass) << "|" << num(x.friction) << "\n";
    }
    for (const AxisJoint& b : job.axes) out << "bind|" << axisName(b.axis) << "|" << b.joint << "|" << num(b.scale) << "|" << num(b.offset) << "\n";
    if (job.tool != 0) out << "tool|" << job.tool << "|" << num(job.tip[0]) << " " << num(job.tip[1]) << " " << num(job.tip[2]) << "\n";
    // The program last, as it is.
    out << "program|\n" << job.text;
    return out.str();
}

std::optional<Job> jobFromText(const std::string& text) {
    Job job;
    bool named = false;
    const auto programAt = text.find("program|\n");
    const std::string head = programAt == std::string::npos ? text : text.substr(0, programAt);
    if (programAt != std::string::npos) job.text = text.substr(programAt + 9);
    std::istringstream in(head);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        const auto d = [&](std::size_t i) { return i < f.size() ? std::atof(f[i].c_str()) : 0.0; };
        if (f[0] == "job" && f.size() >= 2) job.name = f[1], named = true;
        else if (f[0] == "dialect" && f.size() >= 2) job.dialect = dialectFrom(f[1]).value_or(Dialect::LinuxCNC);
        else if (f[0] == "machine") job.machine.rapid = d(1), job.machine.arcTolerance = d(2), job.machine.cornerTolerance = d(3);
        else if (f[0] == "axis" && f.size() >= 9 && !f[1].empty()) {
            const int a = axisIndex(f[1][0]);
            if (a < 0) continue;
            Axis& x = job.machine.axes[a];
            x.speed = d(2), x.accel = d(3), x.jerk = d(4), x.low = d(5), x.high = d(6), x.mass = d(7), x.friction = d(8);
        } else if (f[0] == "bind" && f.size() >= 5 && !f[1].empty()) {
            AxisJoint b;
            b.axis = axisIndex(f[1][0]);
            if (b.axis < 0) continue;
            b.joint = static_cast<JointId>(std::strtoull(f[2].c_str(), nullptr, 10));
            b.scale = d(3);
            b.offset = d(4);
            job.axes.push_back(b);
        } else if (f[0] == "tool" && f.size() >= 3) {
            job.tool = static_cast<ComponentId>(std::strtoull(f[1].c_str(), nullptr, 10));
            std::istringstream p(f[2]);
            p >> job.tip[0] >> job.tip[1] >> job.tip[2];
        }
    }
    if (!named) return std::nullopt;
    return job;
}

Machine machineOf(const Job& job, const std::vector<Joint>& joints) {
    Machine m = job.machine;
    for (const AxisJoint& b : job.axes) {
        Axis& x = m.axes[b.axis];
        if (x.high > x.low || std::fabs(b.scale) < 1e-12) continue;
        for (const Joint& j : joints) {
            if (j.id != b.joint || !(j.high > j.low)) continue;
            const double p = (j.low - b.offset) / b.scale, q = (j.high - b.offset) / b.scale;
            x.low = std::min(p, q);
            x.high = std::max(p, q);
        }
    }
    return m;
}

JobRun jobRun(const Job& job, const std::vector<Joint>& joints, double fps) {
    JobRun out;
    out.program = parse(job.text, job.dialect);
    const Machine machine = machineOf(job, joints);
    out.run = plan(out.program, machine, 1.0 / std::max(fps, 1.0));
    study::Timeline& line = out.timeline;
    line.duration = out.run.duration;
    line.linear = true;
    line.problems = out.program.problems;
    for (const auto& p : out.run.problems) line.problems.push_back(p);
    line.warnings = out.program.warnings;
    for (const auto& o : out.run.overtravel) line.warnings.push_back("overtravel " + o);
    for (const Sample& s : out.run.samples) {
        study::Frame f;
        f.t = s.t;
        f.speed = s.speed;
        f.line = s.line;
        for (const AxisJoint& b : job.axes) f.values.push_back({b.joint, b.offset + b.scale * s.at[b.axis]});
        line.frames.push_back(std::move(f));
    }
    return out;
}

}  // namespace ctrl3d::core::gcode
