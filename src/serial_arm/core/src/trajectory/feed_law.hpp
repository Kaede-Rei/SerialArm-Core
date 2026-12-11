#pragma once
#include "serial_arm/trajectory/geometry.hpp"
#include "polynomial.hpp"
#include <functional>
#include <limits>
#include <map>

namespace serial_arm::trajectory {

struct FeedLaw {
    std::vector<double> station;
    double duration{};
};

namespace feed_detail {

// A quintic Bézier segment with prescribed physical-time endpoint derivatives.
inline FeedLaw quintic(double lo, double hi, double v0, double a0, double v1, double a1, double dt) {
    return {{lo, lo + dt * v0 / 5, lo + 2 * dt * v0 / 5 + dt * dt * a0 / 20,
             hi - 2 * dt * v1 / 5 + dt * dt * a1 / 20, hi - dt * v1 / 5, hi},
            dt};
}

inline bool monotone(const FeedLaw &law) {
    // Nonnegative first-difference coefficients bound the derivative on [0,1].
    return std::is_sorted(law.station.begin(), law.station.end());
}

// metric(s) = d(TCP arc length)/ds. Integrating it sets the duration of each
// cell. Hermite interpolation of the inverse arc map gives reusable polynomial
// coefficients rather than performing quadrature in the control cycle.
inline std::vector<FeedLaw> invert_arc(const std::vector<double> &knots,
                                       const std::function<double(double)> &metric, double speed,
                                       double tolerance) {
    if (knots.size() < 2 || !std::isfinite(speed) || !(speed > 0) || !std::isfinite(tolerance) ||
        !(tolerance > 0 && tolerance < speed))
        throw std::invalid_argument(
            "constant TCP feed needs positive speed and a smaller absolute speed tolerance");
    std::map<double, double> cached;
    auto value = [&](double s) {
        const auto found = cached.find(s);
        if (found != cached.end())
            return found->second;
        if (cached.size() >= 262144)
            throw std::runtime_error("TCP feed quadrature budget exhausted near station " + std::to_string(s));
        const double m = metric(s);
        if (!std::isfinite(m) || !(m > 1e-13))
            throw std::invalid_argument("constant TCP feed crosses stationary TCP at station " + std::to_string(s));
        cached.emplace(s, m);
        return m;
    };
    std::map<double, double> accel;
    auto acceleration = [&](double s, double width) {
        const auto prior = accel.find(s);
        if (prior != accel.end())
            return prior->second;
        // The derivative of the metric is shared across adjacent C2 pieces.
        // Use a symmetric stencil where available and a second-order one-sided
        // stencil at either end of the selected process interval.
        const double a = knots.front(), b = knots.back();
        const double h = std::min((b - a) / 4, std::max(width * 1e-4, 32 * std::numeric_limits<double>::epsilon() *
                                                                          std::max(1., std::abs(s))));
        if (!(h > 0) || s + h == s)
            throw std::invalid_argument("unresolved TCP feed station");
        double derivative;
        if (s - h < a)
            derivative = (-3 * value(s) + 4 * value(s + h) - value(s + 2 * h)) / (2 * h);
        else if (s + h > b)
            derivative = (3 * value(s) - 4 * value(s - h) + value(s - 2 * h)) / (2 * h);
        else
            derivative = (value(s + h) - value(s - h)) / (2 * h);
        const double m = value(s);
        const double acceleration = -speed * speed * derivative / (m * m * m);
        if (!std::isfinite(acceleration))
            throw std::invalid_argument("non-finite TCP arc inverse derivative");
        accel.emplace(s, acceleration);
        return acceleration;
    };
    std::vector<FeedLaw> result;
    auto split = [&](auto &&self, double lo, double hi, unsigned depth) -> void {
        const double h = hi - lo, mid = lo + .5 * h;
        const double m0 = value(lo), m1 = value(hi), mm = value(mid);
        const double coarse = h * (m0 + 4 * mm + m1) / 6;
        const double fine = h * (m0 + 4 * value(lo + .25 * h) + 2 * mm + 4 * value(lo + .75 * h) + m1) / 12;
        const double duration = fine / speed;
        auto law = quintic(lo, hi, speed / m0, acceleration(lo, h), speed / m1, acceleration(hi, h), duration);
        bool accepted = std::isfinite(duration) && duration > 0 && monotone(law) &&
                        std::abs(fine - coarse) <= fine * std::min(1e-5, tolerance / (8 * speed));
        if (accepted) {
            const auto derivative = polynomial::derivative(law.station, duration);
            for (unsigned i = 0; i <= 12; ++i) {
                const double u = double(i) / 12;
                const double actual =
                    value(std::clamp(polynomial::eval(law.station, u), lo, hi)) * polynomial::eval(derivative, u);
                if (std::abs(actual - speed) > tolerance * .75) {
                    accepted = false;
                    break;
                }
            }
        }
        if (accepted)
            result.push_back(std::move(law));
        else {
            if (depth == 18 || !(lo < mid && mid < hi))
                throw std::runtime_error("constant TCP feed tolerance unresolved at station " + std::to_string(lo) +
                                         ".." + std::to_string(hi));
            self(self, lo, mid, depth + 1);
            self(self, mid, hi, depth + 1);
        }
    };
    for (std::size_t i = 1; i < knots.size(); ++i) {
        if (!(knots[i - 1] < knots[i]))
            throw std::invalid_argument("TCP feed stations must increase");
        split(split, knots[i - 1], knots[i], 0);
    }
    return result;
}
} // namespace feed_detail

// Returns only the requested constant-feed interval. Start/stop transitions use
// separate cells outside that interval and the same station derivatives at joins.
inline std::vector<FeedLaw> make_feed_laws(const Geometry &path, Dynamics &model, const Eigen::Isometry3d &offset,
                                           double first, double last, double feed_m_s, double tolerance_m_s) {
    if (path.pieces.empty() || !std::isfinite(first) || !std::isfinite(last) || !(first < last) ||
        first < path.pieces.front().begin || last > path.pieces.back().end)
        throw std::invalid_argument("invalid process feed interval");
    const auto &info = model.get_info();
    std::vector<double> knots{first};
    for (const auto &piece : path.pieces) {
        const double lo = std::max(piece.begin, first), hi = std::min(piece.end, last);
        if (!(lo < hi))
            continue;
        double angular_variation = 0;
        for (std::size_t j = 0; j < info.joints_count; ++j) {
            if (info.joint_types[j] == "prismatic")
                continue;
            polynomial::Coeff ctrl;
            for (const auto &p : piece.control)
                ctrl.push_back(p[j]);
            const auto clipped = polynomial::restrict_to(ctrl, (lo - piece.begin) / (piece.end - piece.begin),
                                                         (hi - piece.begin) / (piece.end - piece.begin));
            for (std::size_t k = 1; k < clipped.size(); ++k)
                angular_variation += std::abs(clipped[k] - clipped[k - 1]);
        }
        // Prevent undersampling of multiple turns with nearly coincident TCP endpoints.
        const double subdivisions = std::ceil(angular_variation / .25);
        if (!std::isfinite(subdivisions) || subdivisions + knots.size() > 262144)
            throw std::runtime_error("angular variation exceeds TCP feed quadrature budget");
        const auto n = std::max<std::size_t>(1, static_cast<std::size_t>(subdivisions));
        for (std::size_t k = 1; k < n; ++k)
            knots.push_back(lo + (hi - lo) * k / n);
        knots.push_back(hi);
    }
    const JointVector zero(info.joints_count, 0.);
    auto metric = [&](double s) {
        const auto curve = path.at(s);
        if (!model.update_state({curve.q, zero, zero}, zero))
            throw std::runtime_error("unable to evaluate TCP kinematics for process feed");
        const auto world = model.get_frame_pose("universe");
        const auto base = model.get_frame_jacobian(info.base_frame);
        if (!world || !base)
            throw std::runtime_error("missing base/world transform for TCP feed");
        const Eigen::Map<const Eigen::VectorXd> slope(curve.v.data(), curve.v.size());
        const Eigen::Matrix<double, 6, 1> tool_twist = model.get_tool_jacobian() * slope,
                                          base_twist = (*base) * slope;
        const auto &pose = model.get_tool_pose();
        const Eigen::Vector3d arm = pose.linear() * offset.translation();
        const auto rotate = world->linear();
        // Jacobians use LOCAL_WORLD_ALIGNED; express both twists and lever arms
        // in the configured base and subtract its motion before taking the norm.
        const Eigen::Vector3d velocity = rotate * (tool_twist.head<3>() - base_twist.head<3>()) +
                                         (rotate * tool_twist.tail<3>()).cross(arm) -
                                         (rotate * base_twist.tail<3>()).cross(pose.translation() + arm);
        return velocity.norm();
    };
    return feed_detail::invert_arc(knots, metric, feed_m_s, tolerance_m_s);
}

inline FeedLaw connect_feed_law(double first, double last, double v0, double a0, double v1, double a1,
                                double preferred_duration_s = 0.) {
    if (!(first < last) || !std::isfinite(last - first) || !(v0 >= 0 && v1 >= 0) ||
        !std::isfinite(v0 + v1 + a0 + a1) || !std::isfinite(preferred_duration_s) || preferred_duration_s < 0 ||
        (!(v0 + v1 > 0) && !(preferred_duration_s > 0)))
        throw std::invalid_argument("invalid boundary states for TCP feed transition");
    double dt = preferred_duration_s > 0 ? preferred_duration_s : 2 * (last - first) / (v0 + v1);
    for (unsigned i = 0; i < 32; ++i, dt *= .5) {
        auto law = feed_detail::quintic(first, last, v0, a0, v1, a1, dt);
        if (dt > 0 && feed_detail::monotone(law))
            return law;
    }
    throw std::runtime_error("no monotone transition for process feed boundary");
}

} // namespace serial_arm::trajectory
