#pragma once

#include "serial_arm/dynamics/dynamics.hpp"

#include <array>
#include <optional>

namespace serial_arm::trajectory {

// Derivatives use the independent variable of the evaluator (station or seconds).
struct State {
    JointVector q, v, a, jerk;
};

struct Cubic {
    double begin{}, end{};
    std::array<JointVector, 4> control;
    State at(double station) const;
};

struct GeometryOptions {
    JointVector tolerance, lower, upper;
    Eigen::Isometry3d tool_offset{Eigen::Isometry3d::Identity()};
    std::optional<double> tcp_tolerance_m, orientation_tolerance_rad;
};

struct GeometryReport {
    double joint_ratio{}, position_m{}, orientation_rad{};
    double position_bound_m{}, orientation_bound_rad{};
    std::size_t worst_position_source{}, worst_orientation_source{};
    bool position_certified{true};
};

struct Geometry {
    std::vector<Cubic> pieces;
    std::vector<double> source_station;
    std::size_t source_begin{};
    GeometryReport report;
    State at(double station) const;
    std::size_t source_index(double station) const;
    double length() const { return source_station.back(); }
};

// Source samples remain in acquisition order, including repeated visits.
// A motion block is bounded by rest/hold events, not by single-axis reversals.
Geometry build_geometry(const std::vector<JointVector>& positions, std::size_t source_begin,
                        const std::vector<std::size_t>& required, const GeometryOptions& options,
                        Dynamics& model);

// Detect a full reversal using incoming/outgoing unit vectors in joint-tolerance
// coordinates. An extremum of only one moving axis is a regular through-knot.
std::vector<std::size_t> full_reversals(const std::vector<JointVector>& positions,
                                        const JointVector& tolerance);

} // namespace serial_arm::trajectory
