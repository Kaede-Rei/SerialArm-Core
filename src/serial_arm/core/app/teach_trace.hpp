#pragma once

#include "serial_arm/trajectory/plan.hpp"
#include "serial_arm/dynamics/gravity_correction.hpp"

#include <algorithm>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace serial_arm::trajectory {

// First-pass geometry is shared by all repetitions and their time reversals.
// Evaluate FK in a private model, never in the control cycle or on its model.
inline std::string trace_json(const ReplayPlan& plan, RobotCfg cfg) {
    Dynamics model;
    if(!configure_robot_dynamics(cfg, model))
        throw std::runtime_error("cannot initialize trajectory preview model");
    const JointVector zero(cfg.joint_names.size());
    auto point = [&](double t) -> Eigen::Vector3d {
        const auto sample = plan.at(t);
        if(!model.update_state({sample.state.q, zero, zero}, zero))
            throw std::runtime_error("trajectory preview forward kinematics failed");
        return (model.get_tool_pose() * plan.tool_offset).translation();
    };
    const auto& knots = plan.trace_knots;
    const double end = knots.empty() ? plan.duration_s : knots.back();
    std::set<double> times{0., end};
    for(const auto& visit : plan.visits)
        if(visit.time_s >= 0 && visit.time_s <= end) times.insert(visit.time_s);
    for(const auto& b : plan.boundaries) {
        if(b.pass != 0 || b.time_s > end) break;
        times.insert(b.time_s);
        times.insert(std::min(end, b.time_s + b.dwell_s));
    }
    // Cap the display polyline only. Never simplify the executable reference.
    constexpr std::size_t budget = 8192;
    if(times.size() > budget) throw std::runtime_error("too many mandatory trajectory preview markers");
    const auto stride = 1 + knots.size() / std::max<std::size_t>(1, budget - times.size());
    bool limited = stride > 1;
    for(std::size_t i=0; i<knots.size() && times.size()<budget; i+=stride) times.insert(knots[i]);
    auto extra = budget - times.size();
    std::ostringstream out;
    out << std::setprecision(12) << R"({"ok":true,"plan_id":)" << std::quoted(plan.id)
        << R"(,"tool_frame":)" << std::quoted(plan.tool_frame)
        << R"(,"offset_m":[)" << plan.tool_offset.translation().x() << ',' << plan.tool_offset.translation().y()
        << ',' << plan.tool_offset.translation().z() << R"(],"points":[)";
    auto write = [&](double t, const Eigen::Vector3d& p) {
        out << '[' << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ']';
    };
    // Test quarter points as well as the midpoint to catch S-shaped motion.
    auto span = [&](auto&& self, double a, const Eigen::Vector3d& p, double b, const Eigen::Vector3d& q, int depth) -> void {
        const auto m = (a+b)*.5;
        const auto mid = point(m);
        constexpr double chord_error_m = .00025;
        if((mid-(p+q)*.5).norm()>chord_error_m ||
           (point((a+m)*.5) - (.75*p+.25*q)).norm()>chord_error_m ||
           (point((b+m)*.5) - (.25*p+.75*q)).norm()>chord_error_m) {
            if(extra && depth<12) {
                --extra;
                self(self, a, p, m, mid, depth+1);
                self(self, m, mid, b, q, depth+1);
                return;
            }
            limited = true;
        }
        out << ',';
        write(b, q);
    };
    double previous = 0.;
    auto p = point(previous);
    write(previous, p);
    for(double t : times) {
        if(t <= previous) continue;
        auto q = point(t);
        span(span, previous, p, t, q, 0);
        previous = t;
        p = q;
    }
    out << R"(],"limited":)" << std::boolalpha << limited << '}';
    return out.str();
}

} // namespace serial_arm::trajectory
