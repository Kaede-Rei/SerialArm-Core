#include "waypoint_path.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace serial_arm::trajectory::waypoints {
using teach_record::require;
using Vec = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using Rotation = Eigen::Quaterniond;

Method parse(const std::string &algorithm, double radius_mm) {
    // The original stop/smooth identifiers stay readable. New methods must
    // fail on older executors rather than silently reverting to joint motion.
    if (algorithm.empty() || algorithm == "stop" || algorithm == "smooth") {
        require(radius_mm == 0, "unexpected blend radius");
        return {"ptp", algorithm, algorithm == "smooth" ? "minimum_jerk" : "quintic", 0};
    }
    const auto a = algorithm.find(':'), b = algorithm.find(':', a + 1);
    require(a != std::string::npos && b != std::string::npos, "invalid waypoint method");
    Method m{algorithm.substr(0, a), algorithm.substr(a + 1, b - a - 1), algorithm.substr(b + 1), radius_mm / 1000};
    const bool joint = m.path == "ptp", line = m.path == "lin";
    require((joint || line || m.path == "circ") &&
                (m.passing == "stop" || (!joint && m.passing == "smooth") || (line && m.passing == "blend")) &&
                (m.timing == "scurve" || m.timing == "trapezoid" || (!joint && m.timing == "quintic")),
            "unsupported waypoint method");
    require(m.passing == "blend" ? std::isfinite(radius_mm) && radius_mm > 0 : radius_mm == 0,
            "invalid blend radius");
    return m;
}

Vec Segment::at(double u) const {
    if (!angle)
        return begin + u * (end - begin);
    return center + Eigen::AngleAxisd(u * angle, axis) * (begin - center);
}

Eigen::MatrixXd jacobian(Dynamics &model, const GeometryOptions &geo, bool include_rotation) {
    // World-aligned Jacobians, tool-local offset, base-relative TCP.
    const auto world = model.get_frame_pose("universe");
    const auto base = model.get_frame_jacobian(model.get_info().base_frame);
    require(bool(world) && bool(base), "missing base/world transform for TCP");
    const auto &pose = model.get_tool_pose();
    const Vec offset = pose.linear() * geo.tool_offset.translation();
    const auto &j = model.get_tool_jacobian();
    Eigen::MatrixXd result(include_rotation ? 6 : 3, j.cols());
    result.topRows(3) = world->linear() * (j.topRows(3) - base->topRows(3));
    for (Eigen::Index i = 0; i < j.cols(); ++i) {
        const Vec w = world->linear() * j.col(i).tail<3>();
        const Vec wb = world->linear() * base->col(i).tail<3>();
        result.col(i).head<3>() += w.cross(offset) - wb.cross(pose.translation() + offset);
        if (include_rotation)
            result.col(i).tail<3>() = w - wb;
    }
    return result;
}

namespace {
Pose fk(Dynamics &model, const GeometryOptions &options, const JointVector &q) {
    const JointVector zero(q.size());
    require(bool(model.update_state({q, zero, zero}, zero)), "TCP forward kinematics failed");
    return model.get_tool_pose() * options.tool_offset;
}

double rotation_error(const Pose &a, const Pose &b) {
    return Rotation(a.linear()).angularDistance(Rotation(b.linear()));
}

// Solve from the preceding sample on the same branch, using the same world
// and moving-base convention as the TCP speed check. No joint-limit clipping
// is accepted as an IK solution without checking the resulting tool pose.
JointVector solve(Dynamics &model, const GeometryOptions &g, const Pose &target, JointVector q,
                  std::size_t destination) {
    constexpr double lever = .2;
    for (int iteration = 0; iteration < 32; ++iteration) {
        const Pose current = fk(model, g, q);
        const Eigen::AngleAxisd turn(target.linear() * current.linear().transpose());
        Eigen::Matrix<double, 6, 1> error;
        error.head<3>() = target.translation() - current.translation();
        error.tail<3>() = lever * turn.angle() * turn.axis();
        if (error.norm() < 1e-9)
            return q;
        auto jac = jacobian(model, g, true);
        jac.bottomRows(3) *= lever;
        Eigen::Matrix<double, 6, 6> normal = jac * jac.transpose();
        normal.diagonal().array() += 1e-10;
        const Eigen::VectorXd step = jac.transpose() * normal.ldlt().solve(error);
        if (!step.allFinite() || step.norm() < 1e-12)
            break;
        const double scale = .08 / std::max(.08, step.cwiseAbs().maxCoeff());
        for (std::size_t k = 0; k < q.size(); ++k)
            q[k] = std::clamp(q[k] + step[k] * scale, g.lower[k], g.upper[k]);
    }
    throw std::runtime_error("TCP inverse kinematics failed before waypoint " + std::to_string(destination + 1));
}

double quintic(double t) {
    return t * t * t * (10 + t * (-15 + 6 * t));
}
struct Progress {
    double s{}, v{}, a{};
};

// Integrate seven constant-jerk phases. The trapezoidal option uses short
// acceleration ramps so that C2 continuity also holds at phase boundaries.
std::vector<double> boundaries(const std::string &law) {
    if (law == "quintic")
        return {0, 1};
    const double ramp = law == "scurve" ? .125 : .02;
    return {0, ramp, .32 - ramp, .32, .68, .68 + ramp, 1 - ramp, 1};
}
Progress progress(const std::vector<double> &phases, double t) {
    if (phases.size() == 2)
        return {quintic(t), 30 * t * t * (1 - t) * (1 - t), 60 * t * (1 - t) * (1 - 2 * t)};
    const double jerk = 1 / (phases[1] * phases[2] * phases[4]);
    constexpr int signs[] = {1, 0, -1, 0, -1, 0, 1};
    Progress p;
    for (std::size_t i = 0; i < 7 && phases[i] < t; ++i) {
        const double h = std::min(t, phases[i + 1]) - phases[i], j = jerk * signs[i];
        p.s += h * (p.v + h * (p.a / 2 + h * j / 6));
        p.v += h * (p.a + h * j / 2);
        p.a += h * j;
    }
    return t >= 1 ? Progress{1, 0, 0} : p;
}

void circle(Path &path, std::size_t i) {
    const Vec a = path.targets[i].translation(), b = path.targets[i + 1].translation(),
              c = path.targets[i + 2].translation();
    const Vec u = b - a, v = c - a, w = u.cross(v);
    require(std::min({u.norm(), v.norm(), (c - b).norm()}) > 1e-6 && w.norm() > 1e-5 * u.norm() * v.norm(),
            "CIRC needs three distinct non-collinear points at waypoint " + std::to_string(i + 1));
    const Vec center = a + (u.squaredNorm() * v.cross(w) + v.squaredNorm() * w.cross(u)) / (2 * w.squaredNorm());
    const Vec axis = w.normalized();
    for (std::size_t k = i; k < i + 2; ++k) {
        auto &s = path.segments[k];
        s.center = center;
        s.axis = axis;
        const Vec p = s.begin - center, q = s.end - center;
        s.angle = std::atan2(axis.dot(p.cross(q)), p.dot(q));
        if (s.angle < 0)
            s.angle += 2 * std::acos(-1.);
        s.length = p.norm() * s.angle;
    }
}
} // namespace

Path geometry(const Method &m, const teach_record::Rows &rows, Dynamics &model, const GeometryOptions &g,
              std::set<std::size_t> &cuts) {
    Path path;
    if (m.path == "ptp")
        return path;
    const auto count = rows.size();
    require(count <= 2049, "too many Cartesian waypoints");
    if (m.path == "circ")
        require(count >= 3 && count % 2 == 1, "CIRC requires 3, 5, ... waypoints");
    for (const auto &q : rows) {
        for (std::size_t j = 0; j < q.size(); ++j)
            require(q[j] >= g.lower[j] && q[j] <= g.upper[j], "Cartesian waypoint outside joint limits");
        path.targets.push_back(fk(model, g, q));
    }
    path.rounded.resize(count, false);
    for (std::size_t i = 1; i < count; ++i) {
        const Vec a = path.targets[i - 1].translation(), b = path.targets[i].translation();
        path.segments.push_back({a, b, (a - b).norm()});
    }
    if (m.path == "circ") {
        for (std::size_t i = 0; i + 2 < count; i += 2) {
            circle(path, i);
            cuts.insert(i + 2);
        }
        return path;
    }
    for (std::size_t i = 1; i + 1 < count; ++i) {
        if (cuts.count(i))
            continue;
        const auto &left = path.segments[i - 1], &right = path.segments[i];
        if (left.length < 1e-7 || right.length < 1e-7) {
            cuts.insert(i);
            continue;
        }
        const double cosine = (left.end - left.begin).normalized().dot((right.end - right.begin).normalized());
        if (cosine > 1 - 1e-10)
            continue;
        if (m.passing != "blend" || cosine < -1 + 1e-8)
            cuts.insert(i);
        else
            path.rounded[i] = true;
    }
    return path;
}

namespace {
// Distances are measured along the requested TCP path. The visit for a
// rounded corner is at the midpoint of its fillet, not at the bypassed vertex.
struct Curve {
    std::vector<Segment> pieces;
    std::vector<double> ends, visits{0};
    double length{};
    void append(const Segment &piece) {
        length += piece.length;
        pieces.push_back(piece);
        ends.push_back(length);
    }
    Vec at(double distance) const {
        const auto k = std::min<std::size_t>(pieces.size() - 1,
                                             std::lower_bound(ends.begin(), ends.end(), distance) - ends.begin());
        const auto &s = pieces[k];
        return s.at(std::clamp(1 - (ends[k] - distance) / s.length, 0., 1.));
    }
};

Curve curve(const Path &path, std::size_t first, std::size_t last, double radius) {
    Curve line;
    Vec start = path.targets[first].translation();
    for (std::size_t i = first; i < last; ++i) {
        auto segment = path.segments[i];
        Segment arc;
        const bool round = path.rounded[i + 1];
        if (round) {
            const Vec u = (segment.end - segment.begin).normalized();
            const Vec v = (path.segments[i + 1].end - segment.end).normalized();
            arc.axis = u.cross(v).normalized();
            arc.angle = std::acos(std::clamp(u.dot(v), -1., 1.));
            arc.length = radius * arc.angle;
            const double trim = radius * std::tan(arc.angle / 2);
            arc.begin = segment.end - trim * u;
            arc.end = segment.end + trim * v;
            arc.center = arc.begin + radius * arc.axis.cross(u);
            segment.end = arc.begin;
        }
        if (!segment.angle) {
            const Vec original = path.segments[i].end - path.segments[i].begin;
            segment.begin = start;
            segment.length = (segment.end - start).norm();
            if (original.norm() < 1e-7) {
                // An isolated rotation has no translation to parameterise.
                segment.length =
                    std::max(segment.length, .1 * rotation_error(path.targets[i], path.targets[i + 1]));
                require(segment.length > 1e-10, "same TCP pose on different joint branches");
            } else {
                require((segment.end - start).dot(original.normalized()) > 1e-8,
                        "blend radius too large at segment " + std::to_string(i + 1));
            }
        }
        line.append(segment);
        start = segment.end;
        if (round) {
            line.append(arc);
            start = arc.end;
        }
        line.visits.push_back(line.length - (round ? arc.length / 2 : 0));
    }
    return line;
}

double time_at(const std::vector<double> &phases, double distance) {
    if (distance <= 0)
        return 0;
    if (distance >= 1)
        return 1;
    double lo = 0, hi = 1;
    for (unsigned i = 0; i < 50; ++i) {
        const double t = (lo + hi) / 2;
        if (progress(phases, t).s < distance)
            lo = t;
        else
            hi = t;
    }
    return (lo + hi) / 2;
}
} // namespace

Samples sample(const Method &m, const Path &path, std::size_t first, const teach_record::Rows &rows,
               Dynamics &model, const GeometryOptions &g, unsigned refinement) {
    Samples result;
    auto &knots = result.knots;
    const auto phases = boundaries(m.timing);
    if (m.path == "ptp") {
        require(rows.size() == 2, "joint timing requires a single segment");
        for (double t : phases) {
            const auto p = progress(phases, t);
            JointVector q = rows.front(), v(q.size()), a(q.size());
            for (std::size_t j = 0; j < q.size(); ++j) {
                const double delta = rows.back()[j] - q[j];
                q[j] += delta * p.s;
                v[j] = delta * p.v;
                a[j] = delta * p.a;
            }
            knots.times_s.push_back(t);
            knots.positions.push_back(t == 1 ? rows.back() : q);
            knots.velocities.push_back(v);
            knots.accelerations.push_back(a);
        }
        result.marks = {0, phases.size() - 1};
        return result;
    }
    const auto line = curve(path, first, first + rows.size() - 1, m.radius);
    require(std::isfinite(line.length) && line.length <= 50, "Cartesian path too long");
    knots.times_s.push_back(0);
    knots.positions.push_back(rows.front());
    result.marks.push_back(0);
    for (std::size_t i = 1; i < rows.size(); ++i) {
        const double a = line.visits[i - 1], b = line.visits[i];
        const auto &from = path.targets[first + i - 1], &to = path.targets[first + i];
        auto target = [&](double t) {
            const double s = std::clamp(progress(phases, t).s * line.length, a, b);
            const double u = (s - a) / (b - a);
            Pose pose = Pose::Identity();
            pose.translation() = line.at(s);
            pose.linear() = Rotation(from.linear())
                                .slerp(rows.size() > 2 ? quintic(u) : u, Rotation(to.linear()))
                                .toRotationMatrix();
            return pose;
        };
        const double t0 = knots.times_s.back(), t1 = time_at(phases, b / line.length);
        const double density = std::max({16., (b - a) / .004, rotation_error(from, to) / .04});
        const auto count = static_cast<unsigned>(std::ceil(density)) * refinement;
        require(knots.positions.size() + count <= 16384 && t1 - t0 > count * 1e-10,
                "Cartesian sampling limit exceeded");
        for (unsigned k = 1; k <= count; ++k) {
            const double t = k == count ? t1 : t0 + (t1 - t0) * k / count;
            const auto &previous = knots.positions.back();
            const bool anchored = k == count && !path.rounded[first + i];
            const auto q = anchored ? rows[i] : solve(model, g, target(t), previous, first + i);
            for (std::size_t j = 0; j < q.size(); ++j)
                require(std::abs(q[j] - previous[j]) <= .20,
                        "discontinuous TCP inverse at waypoint " + std::to_string(first + i + 1));
            const double start = knots.times_s.back();
            for (double fraction : {.25, .5, .75})
                result.checks.push_back(target(start + (t - start) * fraction));
            knots.times_s.push_back(t);
            knots.positions.push_back(q);
        }
        result.marks.push_back(knots.positions.size() - 1);
    }
    return result;
}

bool check(const Pose &target, const JointVector &q, Dynamics &model, const GeometryOptions &g,
           GeometryReport &report) {
    const Pose actual = fk(model, g, q);
    const double position = (actual.translation() - target.translation()).norm(),
                 angle = rotation_error(actual, target);
    report.position_certified = false;
    report.position_m = std::max(report.position_m, position);
    report.orientation_rad = std::max(report.orientation_rad, angle);
    return position <= std::min(.00005, g.tcp_tolerance_m.value_or(.00005)) &&
           angle <= std::min(.0005, g.orientation_tolerance_rad.value_or(.0005));
}
} // namespace serial_arm::trajectory::waypoints
