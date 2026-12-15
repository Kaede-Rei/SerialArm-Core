#pragma once
#include "serial_arm/trajectory/geometry.hpp"
#include "serial_arm/trajectory/teach_record.hpp"

namespace serial_arm::trajectory {

struct Frame {
    State state;
    std::size_t source_index{}, pass{};
    std::string event_id;
    bool holding{};
};

struct Boundary {
    double time_s{}, dwell_s{};
    std::string event_id;
    std::size_t pass{}, source_index{};
    bool require_arrival{}, pass_end{}, legacy_dwell{};
    // Physical hold after stable arrival. A strict source interval may be longer.
    double required_dwell_s{};
};

struct PlanVisit {
    std::size_t source_index{};
    double time_s{}, dwell_s{};
    bool stop{}, rounded{};
};

struct ReplayPlan {
    struct Data;
    std::shared_ptr<const Data> data;
    std::string id, source, tool_frame, timing_policy, algorithm, time_source;
    double rate{1}, base_motion_s{}, blend_radius_mm{};
    bool cartesian_checked{};
    Eigen::Isometry3d tool_offset{Eigen::Isometry3d::Identity()};
    // Absolute timestamps in first-pass order, including holds and both endpoints.
    std::vector<double> trace_knots;
    std::vector<PlanVisit> visits;
    double duration_s{}, motion_s{}, dwell_s{}, effort_ratio{}, tcp_speed_m_s{}, normal_acc_m_s2{};
    bool strict{}, reserve_known{}, friction_applied{};
    GeometryReport geometry;
    JointVector peak_velocity, peak_acceleration, peak_jerk, max_jerk;
    JointVector max_vel, max_acc, max_effort, effort_reserve;
    double max_tcp_speed{}, max_normal_acc{}, roll_error_rad{};
    bool roll_checked{}, tcp_offset_applied{};
    std::vector<Boundary> boundaries;
    JointVector arrival_position, arrival_velocity;
    // Optional tolerance for the unmarked endpoint of one ordinary teaching pass.
    JointVector endpoint_position;
    double settle_s{}, arrival_timeout_s{};
    bool operator_position{}, operator_velocity{}, operator_settle{}, operator_timeout{};
    Frame at(double seconds) const;
};

std::shared_ptr<const ReplayPlan> build_plan(const teach_record::Record &, const RobotCfg &,
                                             const YAML::Node &options);
std::shared_ptr<const ReplayPlan> prepare_directory(const std::string &directory, const RobotCfg &,
                                                    const YAML::Node &options);
RobotCfg preview_config(const std::string &config_path);
std::string summary_json(const ReplayPlan &);
std::string sample_json(const ReplayPlan &, double seconds);

} // namespace serial_arm::trajectory
