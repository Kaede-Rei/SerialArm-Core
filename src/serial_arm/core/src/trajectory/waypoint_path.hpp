#pragma once

#include "serial_arm/trajectory/plan.hpp"
#include <set>

namespace serial_arm::trajectory::waypoints {

struct Method {
    std::string path, passing, timing;
    double radius{};
};
Eigen::MatrixXd jacobian(Dynamics &, const GeometryOptions &, bool include_rotation);
Method parse(const std::string &algorithm, double radius_mm);

struct Segment {
    Eigen::Vector3d begin, end;
    double length{};
    Eigen::Vector3d center{Eigen::Vector3d::Zero()}, axis{Eigen::Vector3d::Zero()};
    double angle{};
    Eigen::Vector3d at(double u) const;
};

struct Path {
    std::vector<Eigen::Isometry3d> targets;
    std::vector<Segment> segments;
    std::vector<bool> rounded;
};

// Work in the base frame at the configured TCP, including its tool offset.
Path geometry(const Method &, const teach_record::Rows &, Dynamics &, const GeometryOptions &,
              std::set<std::size_t> &cuts);

struct Samples {
    teach_record::Record knots;
    std::vector<std::size_t> marks;
    std::vector<Eigen::Isometry3d> checks;
};
Samples sample(const Method &, const Path &, std::size_t first, const teach_record::Rows &, Dynamics &,
               const GeometryOptions &, unsigned refinement);
bool check(const Eigen::Isometry3d &, const JointVector &, Dynamics &, const GeometryOptions &, GeometryReport &);
} // namespace serial_arm::trajectory::waypoints
