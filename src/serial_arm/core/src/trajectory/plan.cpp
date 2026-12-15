#include "serial_arm/trajectory/plan.hpp"
#include "serial_arm/dynamics/gravity_correction.hpp"
#include "serial_arm/runtime/taught_path.hpp"
#include "serial_arm/runtime/joint_motion.hpp"
#include "polynomial.hpp"
#include "feed_law.hpp"
#include "minimum_jerk.hpp"
#include "waypoint_path.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <tuple>

namespace serial_arm::trajectory {
namespace {
using polynomial::Coeff;
using teach_record::Event;
using teach_record::Record;
using teach_record::require;

struct Cell {
    double end{};
    std::vector<Coeff> q;
    Coeff station;
    std::size_t first{}, last{};
    State at(double u, double dt) const {
        State out;
        for (const auto &position : q) {
            std::array<double, 16> work{};
            std::copy(position.begin(), position.end(), work.begin());
            std::array<double, 4> value{};
            for (unsigned r = 0; r < 4 && r < position.size(); ++r) {
                const unsigned n = position.size() - 1 - r;
                auto sample = work;
                for (unsigned m = n; m > 0; --m)
                    for (unsigned i = 0; i < m; ++i)
                        sample[i] += (sample[i + 1] - sample[i]) * u;
                value[r] = sample[0];
                for (unsigned i = 0; i < n; ++i)
                    work[i] = (work[i + 1] - work[i]) * n / dt;
            }
            out.q.push_back(value[0]);
            out.v.push_back(value[1]);
            out.a.push_back(value[2]);
            out.jerk.push_back(value[3]);
        }
        return out;
    }
};
struct Block {
    std::vector<Cell> cells;
    std::shared_ptr<const Geometry> geometry;
    std::vector<double> sample_times;
    std::size_t first{}, last{};
    double duration() const { return cells.back().end; }
    Frame at(double t) const {
        auto it =
            std::lower_bound(cells.begin(), cells.end(), t, [](const Cell &c, double s) { return c.end < s; });
        if (it == cells.end())
            --it;
        const double begin = it == cells.begin() ? 0 : std::prev(it)->end;
        const double dt = it->end - begin, u = std::clamp((t - begin) / dt, 0.0, 1.0);
        Frame out;
        out.state = it->at(u, dt);
        out.source_index =
            geometry ? geometry->source_index(polynomial::eval(it->station, u)) : (u >= 1 ? it->last : it->first);
        if (!sample_times.empty()) {
            auto sample = std::upper_bound(sample_times.begin(), sample_times.end(), t);
            out.source_index = first + (sample == sample_times.begin() ? 0 : std::size_t(sample - sample_times.begin() - 1));
        }
        if (t <= 0)
            out.source_index = first;
        if (t >= duration())
            out.source_index = last;
        return out;
    }
};
struct Span {
    std::shared_ptr<const Block> block;
    double begin{}, end{};
    std::size_t pass{}, index{};
    bool reverse{};
    std::string event;
    JointVector hold;
};
struct Constraint {
    GeometryOptions geo;
    JointVector vel, acc, jerk, reserve;
    double tcp_speed{}, normal_acc{};
};
JointVector option_vector(const YAML::Node &node, const std::string &key, std::size_t n, bool positive) {
    if (!node[key])
        return {};
    auto result = node[key].IsScalar() ? JointVector(n, node[key].as<double>()) : node[key].as<JointVector>();
    require(result.size() == n, "incorrect dimension for " + key);
    for (double v : result)
        require(std::isfinite(v) && (positive ? v > 0 : v >= 0), "invalid " + key);
    return result;
}
Constraint constraints(const RobotCfg &cfg, const Dynamics &model, const YAML::Node &opts) {
    const auto &lim = cfg.safety.limits;
    const auto n = cfg.joint_names.size();
    Constraint c;
    c.vel = lim.max_vel;
    c.acc = lim.max_acc;
    c.jerk = option_vector(opts, "max_jerk", n, true);
    c.reserve = option_vector(opts, "effort_reserve", n, false);
    c.geo.tolerance = option_vector(opts, "joint_tolerance", n, true);
    if (c.geo.tolerance.empty())
        c.geo.tolerance =
            taught_path::default_tolerances(model.get_info().joint_types, c.vel, cfg.runtime.ctrl_frequency_hz);
    c.geo.lower = lim.min_pos;
    c.geo.upper = lim.max_pos;
    for (std::size_t j = 0; j < n; ++j) {
        if (lim.has_position_limit[j]) {
            c.geo.lower[j] += lim.pos_margin[j];
            c.geo.upper[j] -= lim.pos_margin[j];
        } else {
            c.geo.lower[j] = -INFINITY;
            c.geo.upper[j] = INFINITY;
        }
        require(std::isfinite(c.vel[j]) && c.vel[j] > 0 && std::isfinite(c.acc[j]) && c.acc[j] > 0,
                "invalid axis dynamic limit");
        require(c.reserve.empty() || c.reserve[j] < lim.max_effort[j],
                "effort reserve exceeds capacity for " + cfg.joint_names[j]);
    }
    auto positive = [&](const std::string &name) {
        const double x = opts[name].as<double>(0);
        require(std::isfinite(x) && (!opts[name] || x > 0), "invalid " + name);
        return x;
    };
    c.tcp_speed = positive("max_tcp_speed_m_s");
    c.normal_acc = positive("max_normal_acc_m_s2");
    if (opts["tcp_tolerance_m"])
        c.geo.tcp_tolerance_m = positive("tcp_tolerance_m");
    if (opts["orientation_tolerance_rad"])
        c.geo.orientation_tolerance_rad = positive("orientation_tolerance_rad");
    if (opts["tcp_offset_m"]) {
        auto v = opts["tcp_offset_m"].as<JointVector>();
        require(v.size() == 3, "TCP offset needs three components");
        for (int i = 0; i < 3; ++i) {
            require(std::isfinite(v[i]), "nonfinite TCP offset");
            c.geo.tool_offset.translation()[i] = v[i];
        }
    }
    if (opts["tcp_quaternion_xyzw"]) {
        auto v = opts["tcp_quaternion_xyzw"].as<JointVector>();
        require(v.size() == 4, "TCP quaternion needs four components");
        Eigen::Quaterniond q(v[3], v[0], v[1], v[2]);
        require(std::abs(q.norm() - 1) < 1e-6, "TCP quaternion must be normalized");
        c.geo.tool_offset.linear() = q.normalized().toRotationMatrix();
    }
    return c;
}
double invert(const Coeff &s, double target) {
    if (target <= s.front())
        return 0;
    if (target >= s.back())
        return 1;
    double l = 0, r = 1;
    for (int k = 0; k < 52; ++k) {
        const double m = (l + r) / 2;
        if (polynomial::eval(s, m) < target)
            l = m;
        else
            r = m;
    }
    return (l + r) / 2;
}
using Law = FeedLaw;
std::vector<Law> time_law(const Geometry &g, const Constraint &c) {
    std::vector<double> s{0}, caps{INFINITY};
    double acceleration = INFINITY;
    for (const auto &piece : g.pieces) {
        double cap = INFINITY;
        const auto h = piece.end - piece.begin;
        for (std::size_t j = 0; j < c.vel.size(); ++j) {
            Coeff q;
            for (const auto &ctrl : piece.control)
                q.push_back(ctrl[j]);
            auto v = polynomial::derivative(q, h), a = polynomial::derivative(v, h);
            for (double x : v)
                if (std::abs(x) > 1e-15) {
                    cap = std::min(cap, c.vel[j] / std::abs(x));
                    acceleration = std::min(acceleration, c.acc[j] / std::abs(x));
                }
            for (double x : a)
                if (std::abs(x) > 1e-15)
                    cap = std::min(cap, std::sqrt(c.acc[j] / std::abs(x)));
        }
        caps.back() = std::min(caps.back(), cap);
        s.push_back(piece.end);
        caps.push_back(cap);
    }
    require(std::isfinite(acceleration) && acceleration > 0, "unresolvable scalar acceleration");
    if (s.size() == 2) {
        s.insert(s.begin() + 1, s.back() / 2);
        caps.insert(caps.begin() + 1, caps.back());
    }
    caps.front() = 0;
    caps.back() = 0;
    for (std::size_t i = 1; i < s.size(); ++i)
        caps[i] = std::min(caps[i], std::sqrt(caps[i - 1] * caps[i - 1] + 2 * acceleration * (s[i] - s[i - 1])));
    for (std::size_t i = s.size() - 1; i > 0; --i)
        caps[i - 1] = std::min(caps[i - 1], std::sqrt(caps[i] * caps[i] + 2 * acceleration * (s[i] - s[i - 1])));
    std::vector<std::size_t> knots{0};
    for (std::size_t i = 1; i + 1 < s.size(); ++i) {
        const double dl = caps[i] - caps[i - 1], dr = caps[i + 1] - caps[i];
        if ((dl > 0 && dr <= 0) || (dl < 0 && dr >= 0) || (dl == 0 && dr != 0))
            knots.push_back(i);
    }
    knots.push_back(s.size() - 1);
    std::vector<Law> out;
    for (std::size_t k = 1; k < knots.size(); ++k) {
        const auto i = knots[k - 1], j = knots[k];
        const double h = s[j] - s[i], v = caps[i], w = caps[j];
        if (v + w > 0) {
            const double T = 2 * h / (v + w);
            out.push_back({polynomial::bernstein({s[i], T * v, 0, T * (w - v), -.5 * T * (w - v)}), T});
        } else {
            const double T = std::sqrt(10 * h / (std::sqrt(3.) * acceleration));
            out.push_back({{s[i], s[i], s[i], s[j], s[j], s[j]}, T});
        }
        out.back().station.front() = s[i];
        out.back().station.back() = s[j];
    }
    return out;
}
std::vector<Law> process_law(const Geometry &g, Dynamics &model, const Constraint &c, const YAML::Node &feed) {
    const auto lo = g.source_station.at(feed["first"].as<std::size_t>() - g.source_begin);
    const auto hi = g.source_station.at(feed["last"].as<std::size_t>() - g.source_begin);
    require(lo > 0 && hi < g.length(),
            "constant feed needs start and stop transitions outside the process interval");
    auto laws = make_feed_laws(g, model, c.geo.tool_offset, lo, hi, feed["feed_m_s"].as<double>(),
                               feed["tolerance_m_s"].as<double>());
    auto derivatives = [](const FeedLaw &law, bool end) {
        auto velocity = polynomial::derivative(law.station, law.duration);
        auto acceleration = polynomial::derivative(velocity, law.duration);
        return std::make_pair(end ? velocity.back() : velocity.front(),
                              end ? acceleration.back() : acceleration.front());
    };
    const auto [vi, ai] = derivatives(laws.front(), false);
    const auto [vf, af] = derivatives(laws.back(), true);
    laws.insert(laws.begin(), connect_feed_law(0, lo, 0, 0, vi, ai));
    laws.push_back(connect_feed_law(hi, g.length(), vf, af, 0, 0));
    return laws;
}
Block retime(std::shared_ptr<Geometry> g, const Constraint &c, const std::vector<Law> &laws) {
    Block out;
    out.geometry = g;
    out.first = g->source_begin;
    out.last = out.first + g->source_station.size() - 1;
    std::size_t k = 0;
    double t = 0;
    for (const auto &law : laws) {
        const auto &s = law.station;
        while (k < g->pieces.size() && g->pieces[k].begin < s.back()) {
            const auto &p = g->pieces[k];
            const double lo = invert(s, p.begin), hi = invert(s, p.end);
            if (hi > lo) {
                auto station = polynomial::restrict_to(s, lo, hi);
                Cell cell;
                cell.end = t + hi * law.duration;
                cell.station = station;
                for (auto &x : station)
                    x = std::clamp((x - p.begin) / (p.end - p.begin), 0., 1.);
                for (std::size_t j = 0; j < c.vel.size(); ++j) {
                    std::array<double, 4> q{};
                    for (std::size_t v = 0; v < 4; ++v)
                        q[v] = p.control[v][j] - p.control[0][j];
                    auto poly = polynomial::compose(q, station);
                    for (double &x : poly)
                        x += p.control[0][j];
                    cell.q.push_back(std::move(poly));
                }
                out.cells.push_back(std::move(cell));
            }
            if (p.end > s.back())
                break;
            ++k;
        }
        t += law.duration;
    }
    require(!out.cells.empty(), "time law contains no motion");
    return out;
}

Block timed_block(const Record &r, std::size_t first, std::size_t last) {
    Block b;
    b.first = first;
    b.last = last;
    for (std::size_t i = first; i < last; ++i) {
        const double dt = r.times_s[i + 1] - r.times_s[i];
        Cell cell;
        cell.end = r.times_s[i + 1] - r.times_s[first];
        cell.first = i;
        cell.last = i + 1;
        for (std::size_t j = 0; j < r.positions[i].size(); ++j) {
            const double a = r.positions[i][j], z = r.positions[i + 1][j];
            if (r.velocities.empty())
                cell.q.push_back({a, z});
            else {
                const double va = r.velocities[i][j] * dt, vz = r.velocities[i + 1][j] * dt;
                if (r.accelerations.empty())
                    cell.q.push_back({a, a + va / 3, z - vz / 3, z});
                else
                    cell.q.push_back(feed_detail::quintic(a, z, r.velocities[i][j], r.accelerations[i][j],
                                                          r.velocities[i + 1][j], r.accelerations[i + 1][j], dt).station);
            }
        }
        b.cells.push_back(std::move(cell));
    }
    return b;
}

// Fit time, not station. All boundaries and marked visits retain the original
// timestamps. An omitted sample is allowed only inside the same-time envelope.
Block spline_block(const teach_record::Rows &rows, const std::vector<double> &t,
                   const std::vector<std::size_t> &indices, std::size_t first) {
    Record knots;
    for (auto i : indices) {
        knots.positions.push_back(rows[i]);
        knots.times_s.push_back(t[i]);
    }
    minimum_jerk(knots);
    auto block = timed_block(knots, 0, indices.size() - 1);
    block.first = first;
    block.last = first + rows.size() - 1;
    for (std::size_t i = 0; i < block.cells.size(); ++i) {
        block.cells[i].first = first + indices[i];
        block.cells[i].last = first + indices[i + 1];
    }
    return block;
}

Block recorded_block(const teach_record::Rows &rows, const std::vector<double> &time,
                     std::vector<std::size_t> knots, std::size_t first, Dynamics &model,
                     const GeometryOptions &geo, GeometryReport &report) {
    const auto &info = model.get_info();
    const auto n = rows.front().size();
    const JointVector zero(n);
    double reach = info.fixed_base_tool_reach_m.value_or(0) + geo.tool_offset.translation().norm();
    require(!geo.tcp_tolerance_m || info.fixed_base_tool_reach_m, "missing reach bound for recorded TCP tolerance");
    for (std::size_t j = 0; j < n; ++j)
        if (info.joint_types[j] == "prismatic") {
            double travel = 0;
            for (const auto &row : rows)
                travel = std::max(travel, std::abs(row[j]));
            reach += travel + geo.tolerance[j];
        }
    const auto pose = [&](const JointVector &q) -> Eigen::Isometry3d {
        require(bool(model.update_state({q, zero, zero}, zero)), "recorded trajectory FK failed");
        return model.get_tool_pose() * geo.tool_offset;
    };
    if (knots.empty() || knots.front() != 0)
        knots.insert(knots.begin(), 0);
    if (knots.back() != rows.size() - 1)
        knots.push_back(rows.size() - 1);
    auto fitted = rows;
    std::size_t worst = 0;
    double worst_ratio = 0;
    // Insert at most one worst sample per failed interval and solve together.
    // Bound the work on bad data; never turn an error into a timing change.
    for (int iteration = 0; iteration < 32; ++iteration) {
        auto block = spline_block(fitted, time, knots, first);
        bool restored = false;
        report = {};
        report.position_certified = info.fixed_base_tool_reach_m.has_value();
        std::vector<std::size_t> next{0};
        worst_ratio = 0;
        for (std::size_t k = 0; k < block.cells.size(); ++k) {
            const auto &cell = block.cells[k];
            const auto begin = knots[k], end = knots[k + 1];
            const double dt = time[end] - time[begin];
            double peak = 1 + 1e-10;
            auto split = begin;
            for (std::size_t i = begin; i < end; ++i) {
                const double lo = (time[i] - time[begin]) / dt, hi = (time[i + 1] - time[begin]) / dt;
                double ratio = 0, position = 0, angle = 0, left = 0, right = 0;
                for (std::size_t j = 0; j < n; ++j) {
                    auto error = polynomial::restrict_to(cell.q[j], lo, hi);
                    // Elevating the measured linear chord to degree five is
                    // exact, so subdivision bounds all times, not just knots.
                    for (std::size_t a = 0; a < error.size(); ++a)
                        error[a] -= rows[i][j] + (rows[i + 1][j] - rows[i][j]) * (a / 5.);
                    const auto bounds = polynomial::bounds(error);
                    const double e = std::max(std::abs(bounds.first), std::abs(bounds.second));
                    ratio = std::max(ratio, e / geo.tolerance[j]);
                    left = std::max(left, std::abs(error.front()) / geo.tolerance[j]);
                    right = std::max(right, std::abs(error.back()) / geo.tolerance[j]);
                    if (info.joint_types[j] == "prismatic")
                        position += e;
                    else {
                        position += reach * e;
                        angle += e;
                    }
                }
                report.joint_ratio = std::max(report.joint_ratio, ratio);
                report.position_bound_m = std::max(report.position_bound_m, position);
                report.orientation_bound_rad = std::max(report.orientation_bound_rad, angle);
                if (geo.tcp_tolerance_m)
                    ratio = std::max(ratio, position / *geo.tcp_tolerance_m);
                if (geo.orientation_tolerance_rad)
                    ratio = std::max(ratio, angle / *geo.orientation_tolerance_rad);
                if (ratio > worst_ratio) {
                    worst = i;
                    worst_ratio = ratio;
                }
                if (ratio > peak && end == begin + 1) {
                    for (auto a : {begin, end})
                        if (fitted[a] != rows[a]) {
                            fitted[a] = rows[a];
                            restored = true;
                        }
                }
                if (ratio > peak && end > begin + 1) {
                    peak = ratio;
                    split = std::clamp(left > right ? i : i + 1, begin + 1, end - 1);
                }
            }
            if (split != begin) {
                // The worst residual often selects an isolated encoder spike.
                // Only added knots receive a bounded, time-centred estimate.
                // Preserve marked visits exactly and certify against raw data.
                const double u = (time[split] - time[split - 1]) / (time[split + 1] - time[split - 1]);
                for (std::size_t j = 0; j < n; ++j) {
                    const double chord = rows[split - 1][j] + u * (rows[split + 1][j] - rows[split - 1][j]);
                    const double delta = .5 * (chord - rows[split][j]);
                    const double bound = .5 * geo.tolerance[j];
                    fitted[split][j] += std::clamp(delta, -bound, bound);
                }
                next.push_back(split);
            }
            next.push_back(end);
        }
        if (worst_ratio <= 1 + 1e-10) {
            block.sample_times = time;
            for (std::size_t i = 0; i < rows.size(); ++i) {
                const auto actual = pose(block.at(time[i]).state.q), expected = pose(rows[i]);
                const double d = (actual.translation() - expected.translation()).norm();
                const double a = Eigen::AngleAxisd(actual.linear().transpose() * expected.linear()).angle();
                if (d > report.position_m) {
                    report.position_m = d;
                    report.worst_position_source = first + i;
                }
                if (a > report.orientation_rad) {
                    report.orientation_rad = a;
                    report.worst_orientation_source = first + i;
                }
            }
            return block;
        }
        if (!restored && next.size() == knots.size())
            break;
        knots.swap(next);
    }
    throw std::runtime_error("recorded time-fit tolerance exceeded at source " + std::to_string(first + worst) +
                             ".." + std::to_string(first + worst + 1) + ", error ratio " + std::to_string(worst_ratio));
}

Block waypoint_block(const teach_record::Rows &rows, std::size_t first, const Constraint &c, bool smooth) {
    std::vector<double> times{0};
    std::vector<std::size_t> knots{0};
    for (std::size_t i = 1; i < rows.size(); ++i) {
        double h = 0;
        for (std::size_t j = 0; j < c.vel.size(); ++j) {
            const double d = std::abs(rows[i][j] - rows[i - 1][j]);
            h = std::max({h, 1.875 * d / c.vel[j], std::sqrt(10 * d / (std::sqrt(3.) * c.acc[j]))});
            if (!c.jerk.empty())
                h = std::max(h, std::cbrt(60 * d / c.jerk[j]));
        }
        require(h > 0 && std::isfinite(h), "invalid waypoints interval at source " + std::to_string(first + i));
        times.push_back(times.back() + h);
        knots.push_back(i);
    }
    // A two-knot spline is exactly 10u^3 - 15u^4 + 6u^5. In stop mode
    // the caller cuts at every visit, so every segment has this shape.
    auto block = spline_block(rows, times, knots, first);
    if (smooth)
        for (const auto &cell : block.cells) {
            double travel = 0;
            Coeff progress(6);
            for (std::size_t j = 0; j < c.vel.size(); ++j) {
                const auto &q = cell.q[j];
                const double delta = (q.back() - q.front()) / c.geo.tolerance[j];
                travel += delta * delta;
                for (std::size_t k = 0; k < progress.size(); ++k)
                    progress[k] += (q[k] - q.front()) / c.geo.tolerance[j] * delta;
            }
            require(polynomial::bounds(polynomial::derivative(progress, 1), 10).first >= -1e-8 * travel,
                    "smooth path reverses between visits " + std::to_string(cell.first) + ".." +
                    std::to_string(cell.last) + ", use stop mode");
        }
    return block;
}

struct Measures {
    JointVector v, a, j;
    double effort{}, speed{}, normal{};
    std::size_t effort_joint{};
};
void stretch(Block &b, double scale) {
    for (auto &cell : b.cells)
        cell.end *= scale;
    for (auto &t : b.sample_times)
        t *= scale;
}
Measures measure(const Block &b, const Constraint &c) {
    const auto n = c.vel.size();
    Measures m{JointVector(n), JointVector(n), JointVector(n)};
    double begin = 0;
    for (const auto &cell : b.cells) {
        const double dt = cell.end - begin;
        require(std::isfinite(dt) && dt > 0, "invalid motion period");
        for (std::size_t j = 0; j < n; ++j) {
            auto coeff = cell.q[j];
            const auto pos = polynomial::bounds(coeff);
            require(pos.first >= c.geo.lower[j] - 1e-10 && pos.second <= c.geo.upper[j] + 1e-10,
                    "position limit at source " + std::to_string(b.first) + " joint " + std::to_string(j));
            for (auto *target : {&m.v, &m.a, &m.j}) {
                coeff = polynomial::derivative(coeff, dt);
                const auto bound = polynomial::bounds(coeff);
                const double peak = std::max(std::abs(bound.first), std::abs(bound.second));
                require(std::isfinite(peak), "nonfinite joint derivative");
                (*target)[j] = std::max((*target)[j], peak);
            }
        }
        begin = cell.end;
    }
    return m;
}
double time_scale(const Measures &m, const Constraint &c) {
    double scale = 1;
    for (std::size_t j = 0; j < c.vel.size(); ++j) {
        scale = std::max({scale, m.v[j] / c.vel[j], std::sqrt(m.a[j] / c.acc[j])});
        if (!c.jerk.empty())
            scale = std::max(scale, std::cbrt(m.j[j] / c.jerk[j]));
    }
    return scale;
}
void sample_model(Measures &m, const State &st, Dynamics &model, const RobotCfg &cfg, const Constraint &c) {
    const auto n = st.q.size();
    const JointVector zero(n);
    require(bool(model.update_state({st.q, st.v, zero}, st.a)) && bool(model.update_reference(st.a)),
            "trajectory inverse dynamics or FK failed");
    const auto &friction = cfg.capability.admittance.calibration.friction;
    for (std::size_t j = 0; j < n; ++j) {
        double torque = model.get_state().inverse_dynamics[j];
        if (friction.enabled && st.v[j] != 0) {
            const bool pos = st.v[j] > 0;
            const double blend = friction_residual_blend(
                st.v[j], friction.velocity_transition.at(j),
                friction.velocity_resolution.empty() ? 0 : friction.velocity_resolution.at(j));
            // Calibration stores model-minus-measured. Subtract its signed
            // friction component to predict actuator effort in this direction.
            torque -=
                blend * ((pos ? friction.positive_coulomb : friction.negative_coulomb).at(j) +
                         std::abs(st.v[j]) * (pos ? friction.positive_viscous : friction.negative_viscous).at(j));
        }
        const double ratio = std::abs(torque) / (cfg.safety.limits.max_effort.at(j) -
                                                 (c.reserve.empty() ? 0 : c.reserve[j]));
        require(std::isfinite(ratio), "nonfinite trajectory effort");
        if (ratio > m.effort) {
            m.effort = ratio;
            m.effort_joint = j;
        }
    }
    if (!c.tcp_speed && !c.normal_acc)
        return;
    const auto J = waypoints::jacobian(model, c.geo, false);
    const Eigen::Map<const Eigen::VectorXd> v(st.v.data(), n), a(st.a.data(), n);
    const Eigen::Vector3d velocity = J * v;
    const double speed = velocity.norm();
    m.speed = std::max(m.speed, speed);
    if (c.normal_acc && speed > 1e-9) {
        const double h = 1e-5 / std::max(1., v.norm());
        auto shifted = [&](double dt) {
            auto q = st.q;
            for (std::size_t j = 0; j < n; ++j)
                q[j] += dt * st.v[j];
            require(bool(model.update_state({q, zero, zero}, zero)), "TCP acceleration FK failed");
            return waypoints::jacobian(model, c.geo, false);
        };
        const auto plus = shifted(h), minus = shifted(-h);
        const Eigen::Vector3d acc = J * a + ((plus - minus) / (2 * h)) * v;
        m.normal = std::max(m.normal, (acc - velocity * (acc.dot(velocity) / (speed * speed))).norm());
    }
}
void aggregate(JointVector &target, const JointVector &src) {
    if (target.empty())
        target = src;
    else
        for (std::size_t i = 0; i < src.size(); ++i)
            target[i] = std::max(target[i], src[i]);
}
class ReplayLimit : public std::runtime_error {
public:
    explicit ReplayLimit(const std::string &message, double stretch = 0)
        : std::runtime_error(message), stretch_needed(stretch) {}
    double stretch_needed;
};

void require_derivative_limits(const Measures &m, const Constraint &c, const RobotCfg &cfg,
                               const Block &block) {
    for (std::size_t j = 0; j < c.vel.size(); ++j) {
        auto check = [&](const char *kind, double peak, double limit, unsigned order) {
            if (peak <= limit * (1 + 1e-7))
                return;
            double begin = 0;
            for (const auto &cell : block.cells) {
                auto coeff = cell.q[j];
                for (unsigned k = 0; k < order; ++k)
                    coeff = polynomial::derivative(coeff, cell.end - begin);
                const auto bound = polynomial::bounds(coeff);
                if (std::max(std::abs(bound.first), std::abs(bound.second)) == peak) {
                    const auto a = block.geometry ? block.first : cell.first;
                    const auto b = block.geometry ? block.last : cell.last;
                    throw ReplayLimit("source " + std::to_string(a) + ".." + std::to_string(b) +
                                      " " + cfg.joint_names[j] + " " + kind + " peak=" +
                                      std::to_string(peak) + " limit=" + std::to_string(limit), time_scale(m, c));
                }
                begin = cell.end;
            }
            throw ReplayLimit("trajectory derivative limit exceeded");
        };
        check("velocity", m.v[j], c.vel[j], 1);
        check("acceleration", m.a[j], c.acc[j], 2);
        if (!c.jerk.empty())
            check("jerk", m.j[j], c.jerk[j], 3);
    }
}

// Baseline generation may lengthen an untimed block. Once a rate has been
// applied the result must be checked again without any local timing changes.
void verify(Block &b, Dynamics &model, const RobotCfg &cfg, const Constraint &c, ReplayPlan &plan,
            bool forward, bool reverse, bool continuity, bool baseline = false) {
    if (baseline)
        stretch(b, time_scale(measure(b, c), c));
    if (!baseline && (plan.strict || continuity)) {
        double begin = 0;
        State prev;
        for (const auto &cell : b.cells) {
            const auto left = cell.at(0, cell.end - begin), right = cell.at(1, cell.end - begin);
            if (!prev.q.empty())
                for (std::size_t j = 0; j < left.q.size(); ++j)
                    require(std::abs(left.v[j] - prev.v[j]) < 1e-7 &&
                                (!continuity || std::abs(left.a[j] - prev.a[j]) < 1e-6),
                            "specified trajectory violates joint derivative continuity at sample " +
                                std::to_string(cell.first));
            prev = right;
            begin = cell.end;
        }
    }
    for (int attempt = 0; attempt < 7; ++attempt) {
        auto m = measure(b, c);
        require_derivative_limits(m, c, cfg, b);
        double begin = 0;
        for (const auto &cell : b.cells) {
            const double dt = cell.end - begin;
            // Fixed work per short polynomial, plus a time grid for sparse input.
            const unsigned count = static_cast<unsigned>(std::clamp(std::ceil(dt / .04), 4., 4096.));
            for (unsigned k = 0; k <= count; ++k) {
                auto st = cell.at(double(k) / count, dt);
                if (forward)
                    sample_model(m, st, model, cfg, c);
                if (reverse) {
                    for (auto &v : st.v)
                        v = -v;
                    sample_model(m, st, model, cfg, c);
                }
            }
            begin = cell.end;
        }
        double factor = 1;
        if (c.tcp_speed)
            factor = std::max(factor, m.speed / c.tcp_speed);
        if (c.normal_acc)
            factor = std::max(factor, std::sqrt(m.normal / c.normal_acc));
        if (m.effort > 1 + 1e-7)
            factor = std::max(1.25, factor);
        if (factor <= 1 + 1e-7) {
            if (baseline)
                return;
            aggregate(plan.peak_velocity, m.v);
            aggregate(plan.peak_acceleration, m.a);
            aggregate(plan.peak_jerk, m.j);
            plan.effort_ratio = std::max(plan.effort_ratio, m.effort);
            plan.tcp_speed_m_s = std::max(plan.tcp_speed_m_s, m.speed);
            plan.normal_acc_m_s2 = std::max(plan.normal_acc_m_s2, m.normal);
            return;
        }
        if (!baseline || attempt == 6) {
            const bool effort = m.effort > 1 + 1e-7, speed = c.tcp_speed && m.speed > c.tcp_speed;
            const auto reason = effort ? cfg.joint_names[m.effort_joint] + " effort ratio"
                                       : (speed ? "TCP speed" : "TCP normal acceleration");
            throw ReplayLimit("source " + std::to_string(b.first) + ".." + std::to_string(b.last) + " " + reason +
                              " peak=" + std::to_string(effort ? m.effort : speed ? m.speed : m.normal) +
                              " limit=" + std::to_string(effort ? 1. : speed ? c.tcp_speed : c.normal_acc));
        }
        stretch(b, 1.001 * factor);
    }
}
void update_report(GeometryReport &dst, const GeometryReport &src) {
    if (src.position_m > dst.position_m) {
        dst.position_m = src.position_m;
        dst.worst_position_source = src.worst_position_source;
    }
    if (src.orientation_rad > dst.orientation_rad) {
        dst.orientation_rad = src.orientation_rad;
        dst.worst_orientation_source = src.worst_orientation_source;
    }
    dst.position_certified &= src.position_certified;
    dst.joint_ratio = std::max(dst.joint_ratio, src.joint_ratio);
    dst.position_bound_m = std::max(dst.position_bound_m, src.position_bound_m);
    dst.orientation_bound_rad = std::max(dst.orientation_bound_rad, src.orientation_bound_rad);
}

// Fit in normalized time. Sampling and FK verification happen before the
// existing common retimer, which scales every cell of this block together.
Block shaped_block(const waypoints::Method &method, const waypoints::Path &path,
                   const teach_record::Rows &rows, std::size_t first, Dynamics &model,
                   const GeometryOptions &g, GeometryReport &report) {
    for (unsigned refinement : {1u, 2u, 4u, 8u}) {
        auto samples = waypoints::sample(method, path, first, rows, model, g, refinement);
        auto &r = samples.knots;
        if (method.path != "ptp")
            minimum_jerk(r);
        auto block = timed_block(r, 0, r.positions.size() - 1);
        block.first = first;
        block.last = first + rows.size() - 1;
        for (auto mark : samples.marks)
            block.sample_times.push_back(r.times_s[mark]);
        GeometryReport trial;
        bool valid = true;
        std::size_t visit = 0;
        for (std::size_t k = 0; valid && k < block.cells.size(); ++k) {
            auto &cell = block.cells[k];
            cell.first = first + visit;
            if (method.path != "ptp")
                for (unsigned j = 0; j < 3; ++j) {
                    auto q = cell.at(.25 * (j + 1), r.times_s[k + 1] - r.times_s[k]).q;
                    if (!waypoints::check(samples.checks[3 * k + j], q, model, g, trial)) {
                        valid = false;
                        break;
                    }
                }
            if (k + 1 == samples.marks[visit + 1])
                ++visit;
            cell.last = first + visit;
        }
        if (valid) {
            update_report(report, trial);
            stretch(block, .05);
            return block;
        }
    }
    throw std::runtime_error("TCP path tolerance exceeded at waypoint " + std::to_string(first + 1));
}

// Accumulate tool-local twist about the declared cutter z axis in source order.
// Limiting angular travel per increment also resolves visits containing full turns.
template <class Sample>
double roll_error(const Sample &sample, const std::vector<JointVector> &rows, Dynamics &model,
                  const GeometryOptions &opt) {
    const JointVector z(rows.front().size());
    auto pose = [&](const JointVector &q) {
        require(bool(model.update_state({q, z, z}, z)), "roll forward kinematics failed");
        return Eigen::Quaterniond(model.get_tool_pose().linear() * opt.tool_offset.linear());
    };
    auto twist = [](const Eigen::Quaterniond &from, const Eigen::Quaterniond &to) {
        const Eigen::Quaterniond delta = from.conjugate() * to;
        return std::remainder(2 * std::atan2(delta.z(), delta.w()), 2 * std::acos(-1.));
    };
    auto raw = pose(rows.front()), fit = raw;
    double difference = 0, peak = 0;
    for (std::size_t i = 1; i < rows.size(); ++i) {
        double travel = 0;
        for (std::size_t j = 0; j < z.size(); ++j)
            if (model.get_info().joint_types[j] != "prismatic")
                travel += std::abs(rows[i][j] - rows[i - 1][j]) + 2 * opt.tolerance[j];
        require(std::isfinite(travel) && travel < 1e5, "roll variation exceeds evaluation budget");
        const auto n = std::max<std::size_t>(4, static_cast<std::size_t>(std::ceil(travel / .1)));
        for (std::size_t k = 1; k <= n; ++k) {
            const double u = double(k) / n;
            auto q = rows[i - 1];
            for (std::size_t j = 0; j < q.size(); ++j)
                q[j] += u * (rows[i][j] - q[j]);
            const auto next_raw = pose(q);
            const auto next_fit = pose(sample(i, u));
            difference += twist(fit, next_fit) - twist(raw, next_raw);
            peak = std::max(peak, std::abs(difference));
            fit = next_fit;
            raw = next_raw;
        }
    }
    return peak;
}

// Fingerprint the evaluated inputs, model content and resolved limits. Transport
// fields (directory, confirmation, session and request IDs) have no effect.
struct Fingerprint {
    std::uint64_t hash = 14695981039346656037ull;
    void bytes(const void *ptr, std::size_t n) {
        auto data = static_cast<const unsigned char *>(ptr);
        for (std::size_t i = 0; i < n; ++i) {
            hash ^= data[i];
            hash *= 1099511628211ull;
        }
    }
    void str(const std::string &s) {
        bytes(s.data(), s.size());
        const char sep = 0;
        bytes(&sep, 1);
    }
    void vector(const JointVector &v) {
        auto n = v.size();
        bytes(&n, sizeof(n));
        bytes(v.data(), v.size() * sizeof(double));
    }
    void file(const std::string &path) {
        if (path.empty())
            return;
        std::ifstream in(path, std::ios::binary);
        require(in.good(), "cannot fingerprint trajectory model");
        char data[8192];
        while (in) {
            in.read(data, sizeof(data));
            bytes(data, in.gcount());
        }
    }
    std::string id() const {
        std::ostringstream out;
        out << "teach-" << std::hex << std::setw(16) << std::setfill('0') << hash;
        return out.str();
    }
};
} // namespace

struct ReplayPlan::Data {
    std::vector<Span> spans;
    std::map<std::size_t, std::string> waypoint;
};

Frame ReplayPlan::at(double t) const {
    require(std::isfinite(t), "sample time must be finite");
    t = std::clamp(t, 0., duration_s);
    const auto &s = data->spans;
    auto it = std::upper_bound(s.begin(), s.end(), t, [](double sec, const Span &x) { return sec < x.end; });
    if (it == s.end())
        --it;
    Frame out;
    if (it->block) {
        double u = std::clamp(t - it->begin, 0., it->block->duration());
        if (it->reverse)
            u = it->block->duration() - u;
        out = it->block->at(u);
        if (it->reverse) {
            for (auto &v : out.state.v)
                v = -v;
            for (auto &j : out.state.jerk)
                j = -j;
        }
    } else {
        out.source_index = it->index;
        out.event_id = it->event;
        out.holding = true;
        out.state.q = it->hold;
        out.state.v.assign(it->hold.size(), 0);
        out.state.a = out.state.jerk = out.state.v;
    }
    out.pass = it->pass;
    if (out.event_id.empty()) {
        const auto mark = data->waypoint.find(out.source_index);
        if (mark != data->waypoint.end())
            out.event_id = mark->second;
    }
    return out;
}

static std::shared_ptr<const ReplayPlan> build_plan_impl(const Record &input, const RobotCfg &snapshot, const YAML::Node &o) {
    RobotCfg cfg = snapshot;
    auto plan = std::make_shared<ReplayPlan>();
    auto data = std::make_shared<ReplayPlan::Data>();
    plan->data = data;
    const auto n = cfg.joint_names.size(), count = input.positions.size();
    require(n && count >= 2, "a plan requires at least two samples");
    Dynamics model;
    require(bool(configure_robot_dynamics(cfg, model)), "cannot initialize trajectory dynamics");
    auto c = constraints(cfg, model, o);
    const auto direction = o["direction"].as<std::string>("forward");
    const int cycles = o["cycles"].as<int>(1);
    const double rate = o["rate"] ? o["rate"].as<double>() : 1.;
    const double legacy = o["endpoint_dwell_s"].as<double>(0);
    require(direction == "forward" || direction == "reverse" || direction == "return" || direction == "cycle" ||
                direction == "contact_cycle",
            "unknown replay direction");
    const bool contact = o["source_kind"].as<std::string>("general") == "contact_first" || direction == "contact_cycle";
    require(cycles >= 1 && cycles <= 100 && std::isfinite(rate) &&
                (contact ? (rate >= .05 && rate <= 1) : (rate >= .20 && rate <= 2)) && legacy >= 0 && legacy <= 30,
            "invalid replay timing options");
    const bool teaching = input.input_type == "teaching";
    const bool strict = input.input_type == "timed" && !o["retime"].as<bool>(false);
    const std::string policy = strict ? "specified" : teaching && !contact && !o["feed"] ? "recorded" : "elastic";
    const bool recorded = policy == "recorded";
    require(o["timing_policy"].as<std::string>(policy) == policy, "timing policy does not match trajectory source");
    const auto algorithm = o["algorithm"].as<std::string>(input.algorithm);
    require(input.algorithm.empty() || !algorithm.empty(), "missing waypoint algorithm");
    const bool composed = !algorithm.empty();
    const double radius = o["blend_radius_mm"] ? o["blend_radius_mm"].as<double>() : input.blend_radius_mm;
    const auto method = waypoints::parse(algorithm, radius);
    require(input.algorithm.empty() || (input.algorithm == algorithm && input.blend_radius_mm == radius),
            "saved waypoint method mismatch");
    require(!composed || (input.input_type == "waypoints" && !o["feed"] && !contact),
            "invalid waypoint algorithm or source");
    plan->strict = strict;
    plan->timing_policy = policy;
    plan->time_source = input.time_source;
    plan->algorithm = algorithm;
    plan->blend_radius_mm = radius;
    plan->cartesian_checked = method.path != "ptp";
    plan->rate = rate;
    plan->tool_offset = c.geo.tool_offset;
    if (recorded) {
        const bool observed = input.time_source == "observed";
        require((observed || input.time_source == "nominal") && input.times_s.size() == count &&
                    (!observed || input.timing.size() == count), "recorded timing unavailable");
        for (std::size_t i = 0; i < count; ++i) {
            const auto t = input.times_s[i];
            require(std::isfinite(t) && (i ? t > input.times_s[i - 1] : t == 0),
                    "invalid recording time at sample " + std::to_string(i));
            if (observed) {
                const auto &row = input.timing[i];
                require(row.valid.size() == n && std::all_of(row.valid.begin(), row.valid.end(),
                            [](auto valid) { return valid != 0; }), "missing feedback at sample " + std::to_string(i));
            }
        }
    }
    const auto passes = teach_replay_plan(direction, cycles);
    const bool forward = passes.total_passes > 1 || !passes.first_reverse,
               reverse = passes.total_passes > 1 || passes.first_reverse;
    plan->source = input.input_type;
    plan->tool_frame = cfg.dynamics.tool_frame;
    plan->tcp_offset_applied = bool(o["tcp_offset_m"]) || bool(o["tcp_quaternion_xyzw"]);
    plan->max_vel = c.vel;
    plan->max_acc = c.acc;
    plan->max_effort = cfg.safety.limits.max_effort;
    plan->effort_reserve = c.reserve;
    plan->max_tcp_speed = c.tcp_speed;
    plan->max_normal_acc = c.normal_acc;
    require(!plan->strict || (rate == 1 && legacy == 0),
            "specified timestamps require rate 1 and file-defined holds; select retime to generate elastic motion");
    plan->max_jerk = c.jerk;
    plan->reserve_known = !c.reserve.empty();
    plan->friction_applied = cfg.capability.admittance.calibration.friction.enabled;
    for (std::size_t i = 0; i < count; ++i) {
        const auto &row = input.positions[i];
        require(row.size() == n, "trajectory joint dimension mismatch");
        for (std::size_t j = 0; j < n; ++j)
            require(std::isfinite(row[j]) && row[j] >= c.geo.lower[j] && row[j] <= c.geo.upper[j],
                    "source outside joint command range: " + cfg.joint_names[j] + " at sample " + std::to_string(i));
    }
    const auto &types = model.get_info().joint_types;
    plan->operator_position = bool(o["position_tolerance"]);
    plan->operator_velocity = bool(o["velocity_tolerance"]);
    plan->operator_settle = bool(o["settle_s"]);
    plan->operator_timeout = bool(o["timeout_s"]);
    plan->arrival_position = option_vector(o, "position_tolerance", n, true);
    plan->arrival_velocity = option_vector(o, "velocity_tolerance", n, true);
    for (const auto &type : types) {
        if (!plan->operator_position)
            plan->arrival_position.push_back(type == "prismatic" ? .0001 : .001);
        if (!plan->operator_velocity)
            plan->arrival_velocity.push_back(type == "prismatic" ? .001 : .01);
    }
    plan->settle_s = o["settle_s"].as<double>(.15);
    plan->arrival_timeout_s = o["timeout_s"].as<double>(3.);
    require(std::isfinite(plan->settle_s) && plan->settle_s >= 0 && std::isfinite(plan->arrival_timeout_s) &&
                plan->arrival_timeout_s > plan->settle_s,
            "arrival timeout must exceed the stable measurement window");
    std::optional<teach_record::Rows> unwrapped;
    if (o["unwrap_continuous"].as<bool>(false)) {
        require(input.time_source == "observed" && input.timing.size() == count,
                "continuous unwrap needs measured contiguous feedback");
        unwrapped = input.positions;
        const double tau = 2 * std::acos(-1.);
        for (std::size_t j = 0; j < n; ++j)
            if (types[j] == "continuous" && !cfg.safety.limits.has_position_limit[j]) {
                for (std::size_t i = 1; i < count; ++i) {
                    const auto &now = input.timing[i];
                    const auto &prev = input.timing[i - 1];
                    require(now.valid.at(j) && prev.valid.at(j) && now.receive_ns.at(j) > prev.receive_ns.at(j) &&
                                (now.ns - prev.ns) * 1e-9 * c.vel[j] < tau / 2,
                            "ambiguous continuous angle at sample " + std::to_string(i));
                    (*unwrapped)[i][j] = (*unwrapped)[i - 1][j] +
                                         std::remainder(input.positions[i][j] - input.positions[i - 1][j], tau);
                }
            }
        require(!plan->strict, "specified timed positions already choose the angular branch");
    }
    const auto &q = unwrapped ? *unwrapped : input.positions;
    std::optional<teach_record::Rows> pause_removed;
    std::set<std::size_t> removed;
    std::set<std::size_t> cuts{0, count - 1};
    std::map<std::size_t, Event> stops;
    std::set<std::size_t> required;
    std::map<std::size_t, std::size_t> skip;
    auto events = input.events;
    if (recorded) {
        // A detected pause is a candidate, not permission to replace motion.
        // Keep all measured samples unless a single held pose is valid.
        events.erase(std::remove_if(events.begin(), events.end(), [&](const Event &e) {
            teach_record::validate_event(e, count);
            if (e.type != "dwell" || e.origin != "pause_candidate")
                return false;
            if (e.first == e.last)
                return true;
            for (std::size_t i = e.first; i <= e.last; ++i)
                if (q[i] != q[e.first])
                    return true;
            return false;
        }), events.end());
    }
    std::set<std::size_t> specified_holds;
    if (input.input_type == "timed") {
        std::set<std::size_t> occupied;
        for (const auto &e : events)
            if (e.type == "dwell" || e.type == "remove_pause")
                for (std::size_t i = e.first; i < e.last; ++i)
                    occupied.insert(i);
        auto still = [&](std::size_t i) {
            if (occupied.count(i) || q[i] != q[i + 1])
                return false;
            for (const auto *rows : {&input.velocities, &input.accelerations})
                if (!rows->empty())
                    for (auto k : {i, i + 1})
                        for (double x : rows->at(k))
                            if (x != 0)
                                return false;
            return true;
        };
        for (std::size_t i = 0; i + 1 < count;) {
            if (!still(i)) {
                ++i;
                continue;
            }
            auto first = i;
            while (i + 1 < count && still(i))
                ++i;
            specified_holds.insert(first);
            events.push_back({"timed-hold-" + std::to_string(first), "dwell", first, i, events.size() + 1,
                              input.times_s.at(i) - input.times_s.at(first)});
        }
    }
    const auto feed = o["feed"];
    bool feed_used = false;
    if (feed)
        require(!plan->strict && rate == 1 && feed.IsMap(), "constant feed requires elastic input at nominal rate");
    for (const auto &e : events) {
        teach_record::validate_event(e, count);
        required.insert(e.first);
        required.insert(e.last);
        if (e.type == "waypoint") {
            data->waypoint.emplace(e.first, e.id);
            continue;
        }
        if (e.type != "remove_pause" || recorded) {
            cuts.insert(e.first);
            cuts.insert(e.last);
        }
        if (e.last > e.first) {
            require(!plan->strict || e.type != "remove_pause", "removing a pause requires elastic timing");
            for (std::size_t i = e.first; i <= e.last; ++i)
                for (std::size_t j = 0; j < n; ++j) {
                    const double tolerance = plan->strict ? 1e-9 : c.geo.tolerance[j];
                    require(std::abs(q[i][j] - q[e.first][j]) <= tolerance,
                            "moving source interval cannot be a hold: " + e.id);
                    if (plan->strict && !input.velocities.empty())
                        require(std::abs(input.velocities[i][j]) < 1e-9,
                                "specified hold has nonzero velocity: " + e.id);
                    if (plan->strict && !input.accelerations.empty())
                        require(std::abs(input.accelerations[i][j]) < 1e-8,
                                "specified hold has nonzero acceleration: " + e.id);
                }
            require(!skip.count(e.first), "overlapping pause intervals: " + e.id);
            skip[e.first] = e.last;
            if (e.type == "remove_pause") {
                if (!pause_removed)
                    pause_removed = q;
                removed.insert(e.first);
                std::fill(pause_removed->begin() + e.first, pause_removed->begin() + e.last + 1, q[e.first]);
            }
            if (plan->strict)
                require(e.duration_s <= input.times_s.at(e.last) - input.times_s.at(e.first) + 1e-8,
                        "insufficient specified dwell: " + e.id);
        } else if (e.type == "dwell" && plan->strict)
            throw std::runtime_error("specified dwell needs distinct arrival and departure samples: " + e.id);
        if (e.type != "remove_pause") {
            auto found = stops.find(e.first);
            require(found == stops.end() || e.type == "stop" || found->second.type == "stop",
                    "multiple dwell durations at one visit");
            if (found == stops.end() || e.type == "dwell")
                stops[e.first] = e;
        }
    }
    const auto &motion_rows = pause_removed ? *pause_removed : q;
    if (!plan->strict)
        for (auto i : full_reversals(motion_rows, c.geo.tolerance))
            cuts.insert(i);
    if (composed) {
        require(std::any_of(q.begin(), q.end(), [&](const auto &row) { return row != q.front(); }),
                "waypoint sequence has no motion");
        for (std::size_t i = 1; i < count; ++i) {
            if (method.passing == "stop" || q[i] == q[i - 1] || (i + 1 < count && q[i - 1] == q[i + 1]))
                cuts.insert(i);
            if (q[i] == q[i - 1])
                cuts.insert(i - 1);
        }
    }
    if (plan->cartesian_checked)
        for (const auto &e : events)
            require(e.first == e.last && e.type != "remove_pause", "invalid Cartesian waypoint event");
    const auto path = waypoints::geometry(method, q, model, c.geo, cuts);
    // A retained hold can contain operator point marks. Keep their source visit
    // order while subdividing the existing stationary time, including on return.
    std::map<std::size_t, std::vector<Event>> hold_marks;
    for (const auto &e : events) {
        if (e.type != "waypoint" && e.type != "stop")
            continue;
        auto range = skip.upper_bound(e.first);
        if (range == skip.begin())
            continue;
        --range;
        auto entry = stops.find(range->first);
        if (entry != stops.end() && entry->second.type == "dwell" && e.first < range->second)
            hold_marks[range->first].push_back(e);
    }
    for (auto &[first, marks] : hold_marks)
        std::sort(marks.begin(), marks.end(), [](const Event &a, const Event &b) {
            return std::tie(a.first, a.visit) < std::tie(b.first, b.visit);
        });
    std::size_t prior_end = 0;
    for (auto [first, last] : skip) {
        require(first >= prior_end, "overlapping pause ranges");
        prior_end = last;
        auto it = cuts.upper_bound(first);
        while (it != cuts.end() && *it < last) {
            if (required.count(*it)) {
                const auto inner = stops.find(*it);
                require(hold_marks.count(first) && (inner == stops.end() || inner->second.type == "stop"),
                        "event inside a removed pause or nested dwell");
            }
            it = cuts.erase(it);
        }
        auto inner = required.upper_bound(first);
        require(hold_marks.count(first) || inner == required.end() || *inner >= last,
                "waypoint inside a removed pause");
    }
    // Normalize noise in a confirmed stationary interval to the visit's held
    // position, so departure and arrival meet at exactly the same commanded pose.
    std::map<std::size_t, JointVector> departure;
    for (auto [first, last] : skip)
        departure[last] = departure.count(first) ? departure.at(first) : q[first];
    struct Part {
        std::shared_ptr<Block> block;
        std::optional<Event> event;
        std::size_t index{};
        double dwell{};
    };
    std::vector<Part> parts;
    std::size_t cartesian_cells = 0;
    for (auto it = cuts.begin(); it != cuts.end(); ++it) {
        const auto first = *it;
        if (auto e = stops.find(first); e != stops.end()) {
            const auto &event = e->second;
            double dwell = event.duration_s;
            if (plan->strict && event.last > first)
                dwell = input.times_s.at(event.last) - input.times_s.at(first);
            if (recorded && event.type == "dwell" && event.origin == "pause_candidate")
                dwell = (input.times_s.at(event.last) - input.times_s.at(first)) / rate;
            parts.push_back({{}, event, first, dwell});
        }
        if (std::next(it) == cuts.end())
            break;
        const auto last = *std::next(it);
        if (skip.count(first) && (recorded || !removed.count(first)))
            continue;
        auto block = std::make_shared<Block>();
        bool process = false;
        if (plan->strict) {
            *block = timed_block(input, first, last);
        } else {
            std::vector<JointVector> rows(motion_rows.begin() + first, motion_rows.begin() + last + 1);
            if (departure.count(first))
                rows.front() = departure.at(first);
            const bool stationary = std::all_of(rows.begin(), rows.end(), [&](const auto &x) { return x == rows.front(); });
            if (!recorded && stationary)
                continue;
            std::vector<std::size_t> anchors;
            for (auto k = required.lower_bound(first); k != required.end() && *k <= last; ++k)
                anchors.push_back(*k - first);
            std::vector<double> times;
            if (recorded) {
                for (auto i = first; i <= last; ++i)
                    times.push_back(input.times_s[i] - input.times_s[first]);
                GeometryReport report;
                *block = recorded_block(rows, times, anchors, first, model, c.geo, report);
                update_report(plan->geometry, report);
            } else if (composed && algorithm != "stop" && algorithm != "smooth") {
                *block = shaped_block(method, path, rows, first, model, c.geo, plan->geometry);
                if (plan->cartesian_checked) {
                    cartesian_cells += block->cells.size();
                    require(cartesian_cells <= 65536, "Cartesian sampling limit exceeded");
                }
                times = block->sample_times;
            } else if (composed) {
                *block = waypoint_block(rows, first, c, algorithm == "smooth");
                times.push_back(0);
                for (const auto &cell : block->cells)
                    times.push_back(cell.end);
            } else {
                auto g = std::make_shared<Geometry>(build_geometry(rows, first, anchors, c.geo, model));
                update_report(plan->geometry, g->report);
                if (feed && feed["first"].as<std::size_t>() >= first && feed["last"].as<std::size_t>() <= last) {
                    *block = retime(g, c, process_law(*g, model, c, feed));
                    process = true;
                    feed_used = true;
                } else
                    *block = retime(g, c, time_law(*g, c));
            }
            if (o["tool_roll_tolerance_rad"]) {
                const double limit = o["tool_roll_tolerance_rad"].as<double>();
                plan->roll_checked = true;
                const auto sample = [&](std::size_t i, double u) {
                    const auto &s = block->geometry ? block->geometry->source_station : times;
                    const auto x = s[i - 1] + u * (s[i] - s[i - 1]);
                    return block->geometry ? block->geometry->at(x).q : block->at(x).state.q;
                };
                plan->roll_error_rad = std::max(plan->roll_error_rad, roll_error(sample, rows, model, c.geo));
                require(std::isfinite(limit) && limit > 0 && plan->roll_error_rad <= limit,
                        "tool roll tolerance exceeded at source " + std::to_string(first));
            }
        }
        if (!recorded && !plan->strict && !process)
            verify(*block, model, cfg, c, *plan, forward, reverse, false, true);
        // For an untimed composition, leave room for the entire rate range:
        // its fastest validated reference is 2x, and 1x takes twice as long.
        stretch(*block, (composed ? 2. : 1.) / rate);
        verify(*block, model, cfg, c, *plan, forward, reverse,
               recorded || composed || (plan->strict && (!c.jerk.empty() || o["require_c2"].as<bool>(false))));
        if (plan->strict)
            for (const auto &boundary : {std::make_pair(first, 0.), std::make_pair(last, block->duration())}) {
                if (!stops.count(boundary.first) && !departure.count(boundary.first))
                    continue;
                const auto st = block->at(boundary.second).state;
                for (auto v : st.v)
                    require(std::abs(v) < 1e-7, "specified motion reaches stop with nonzero velocity");
                if (!c.jerk.empty() || o["require_c2"].as<bool>(false))
                    for (auto a : st.a)
                        require(std::abs(a) < 1e-6, "specified motion reaches stop with nonzero acceleration");
            }
        if (plan->strict && o["require_rest_endpoints"].as<bool>(false)) {
            for (auto t : {0., block->duration()}) {
                auto st = block->at(t).state;
                for (std::size_t j = 0; j < n; ++j)
                    require(std::abs(st.v[j]) < 1e-8 && std::abs(st.a[j]) < 1e-7,
                            "specified motion violates rest endpoint");
            }
        }
        // Mirroring reverses velocity at the pass junction. A specified
        // nonzero endpoint velocity cannot reverse instantaneously.
        if(plan->strict && passes.total_passes>1) {
            for(auto endpoint:{std::make_pair(first,0.),std::make_pair(last,block->duration())}) {
                if(endpoint.first!=0 && endpoint.first!=count-1)continue;
                const auto st=block->at(endpoint.second).state;
                for(double v:st.v)require(std::abs(v)<1e-7,"nonzero endpoint velocity at specified reversal");
            }
        }
        parts.push_back({block, {}, first, 0});
    }
    require(!feed || feed_used, "constant-feed interval must lie within one moving visit");
    if (parts.empty()) {
        require(skip.empty(), "removing all stationary intervals leaves no motion or dwell to replay");
        const double dwell = input.times_s.size() == count ? input.times_s.back() - input.times_s.front() : 0;
        require(dwell > 0, "stationary waypoints need an explicit dwell duration");
        parts.push_back({{}, Event{"stationary", "dwell", 0, count - 1, 1, dwell}, 0, dwell});
    }
    auto hold = [&](std::size_t index, std::size_t pose_index, double seconds, const std::string &id,
                    std::size_t pass) {
        const auto &held = departure.count(pose_index) ? departure.at(pose_index) : q[pose_index];
        const JointVector z(n);
        Measures m{};
        sample_model(m, {held, z, z, z}, model, cfg, c);
        require(m.effort <= 1 + 1e-7, "static effort budget exceeded at visit " + std::to_string(index));
        plan->effort_ratio = std::max(plan->effort_ratio, m.effort);
        if (seconds > 0)
            data->spans.push_back({{}, plan->duration_s, plan->duration_s + seconds, pass, index, false, id, held});
        plan->dwell_s += seconds;
        plan->duration_s += seconds;
    };
    for (int pass = 0; pass < passes.total_passes; ++pass) {
        const bool rev = passes.first_reverse ^ (pass % 2 != 0);
        const auto end = rev ? 0 : count - 1;
        for (std::size_t k = 0; k < parts.size(); ++k) {
            const auto &part = parts[rev ? parts.size() - 1 - k : k];
            if (part.block) {
                const double d = part.block->duration();
                data->spans.push_back({part.block,
                                       plan->duration_s,
                                       plan->duration_s + d,
                                       static_cast<std::size_t>(pass),
                                       part.index,
                                       rev,
                                       {},
                                       {}});
                plan->motion_s += d;
                plan->duration_s += d;
            } else {
                // Only the turning visit is shared by the two passes. A
                // repeated pose can omit motion spans between distinct visits.
                const auto &event = *part.event;
                const bool natural = recorded && event.type == "dwell" && event.origin == "pause_candidate";
                const auto start_index = rev ? count - 1 : 0;
                if (pass && k == 0 && !natural && (!composed || part.index == start_index))
                    continue;
                const bool gate = !natural && (!plan->strict || !specified_holds.count(part.index));
                const auto append = [&](std::size_t index, const Event &label, double duration, double required) {
                    // Natural holds are already on the recording clock. Adding
                    // an arrival barrier here would silently extend each pause.
                    if (!natural || label.type == "stop")
                        plan->boundaries.push_back({plan->duration_s, natural ? 0. : duration, label.id,
                                                    static_cast<std::size_t>(pass), index, gate || label.type == "stop",
                                                    false, false, required});
                    hold(index, part.index, duration, label.id, pass);
                };
                std::size_t index = rev ? event.last : part.index;
                auto marks = hold_marks.find(part.index);
                if (marks == hold_marks.end()) {
                    append(index, event, part.dwell, gate ? event.duration_s : 0.0);
                    continue;
                }
                const auto stamp = [&](std::size_t i) {
                    return input.times_s.size() == count ? input.times_s[i] : static_cast<double>(i);
                };
                const double start = stamp(index);
                const double interval = stamp(event.last) - stamp(event.first);
                const Event *active = &event;
                double consumed = 0;
                const auto advance = [&](double elapsed) {
                    const double piece = std::max(0., elapsed - consumed);
                    append(index, *active, piece, gate ? event.duration_s * (piece / part.dwell) : 0.);
                    consumed = elapsed;
                };
                for (std::size_t m = 0; m < marks->second.size(); ++m) {
                    const auto &mark = marks->second[rev ? marks->second.size() - 1 - m : m];
                    advance(part.dwell * (std::abs(stamp(mark.first) - start) / interval));
                    index = mark.first;
                    active = &mark;
                }
                advance(part.dwell);
            }
        }
        auto &bounds = plan->boundaries;
        const bool ends_here = !bounds.empty() && bounds.back().pass == static_cast<std::size_t>(pass) &&
                               std::abs(bounds.back().time_s + bounds.back().dwell_s - plan->duration_s) < 1e-10;
        const double endpoint_hold = (direction == "contact_cycle" ? rev : !rev) ? legacy : 0;
        if (ends_here && !((recorded || composed) && endpoint_hold > 0 && bounds.back().dwell_s > 0)) {
            bounds.back().pass_end = true;
            if (bounds.back().dwell_s == 0 && endpoint_hold > 0) {
                bounds.back().dwell_s = bounds.back().required_dwell_s = endpoint_hold;
                bounds.back().legacy_dwell = true;
                hold(end, end, endpoint_hold, bounds.back().event_id, pass);
            }
        } else {
            bounds.push_back({plan->duration_s,
                              endpoint_hold,
                              {},
                              static_cast<std::size_t>(pass),
                              end,
                              true,
                              true,
                              endpoint_hold > 0,
                              endpoint_hold});
            hold(end, end, endpoint_hold, {}, pass);
        }
    }
    require(!data->spans.empty() && plan->duration_s > 0, "plan has zero duration");
    // Only the last unmarked arrival may use the ordinary MIT teaching preset.
    // Do not change explicit limits, stops, process holds or turnarounds.
    const auto preset = o["arrival_preset"].as<std::string>("precision");
    require(preset == "precision" || preset == "teaching", "unknown arrival preset");
    const auto mode = o["mode"].as<std::string>("RIGID");
    const auto &last = plan->boundaries.back();
    if (preset == "teaching" && !plan->operator_position && passes.total_passes == 1 &&
        o["source_kind"].as<std::string>("general") == "general" && !plan->strict &&
        cfg.runtime.control_path == ControlPath::MIT && (mode == "RIGID" || mode == "COMPLIANT") &&
        last.pass_end && last.event_id.empty() && last.dwell_s == 0.) {
        plan->endpoint_position = plan->arrival_position;
        const double radians = (mode == "COMPLIANT" ? 3. : 1.) * std::acos(-1.) / 180.;
        for (std::size_t i = 0; i < n; ++i)
            if (types[i] == "revolute" || types[i] == "continuous")
                plan->endpoint_position[i] = radians;
    }
    if (plan->peak_velocity.empty())
        plan->peak_velocity = plan->peak_acceleration = plan->peak_jerk = JointVector(n);
    // Trace and label only the first pass. Later passes retrace the same path.
    plan->trace_knots.push_back(0.);
    if (composed) {
        plan->visits.resize(count);
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t index = passes.first_reverse ? count - 1 - i : i;
            plan->visits[i] = {index, -1., 0., cuts.count(index) != 0,
                               !path.rounded.empty() && path.rounded[index]};
        }
    }
    auto visit = [&](std::size_t index, double t, double dwell = 0.) {
        if (!composed)
            return;
        auto &v = plan->visits[passes.first_reverse ? count - 1 - index : index];
        if (v.time_s < 0)
            v.time_s = t;
        v.dwell_s += dwell;
    };
    for (const auto &span : data->spans) {
        if (span.pass)
            break;
        if (span.block) {
            const auto &marks = span.block->sample_times;
            if (composed)
                for (std::size_t j = 0; j < marks.size(); ++j)
                    visit(span.block->first + j, span.reverse ? span.end - marks[j] : span.begin + marks[j]);
            const auto &cells = span.block->cells;
            for (std::size_t k = 0; k < cells.size(); ++k) {
                const auto i = span.reverse ? cells.size() - 1 - k : k;
                const auto &cell = cells[i];
                const double end = span.reverse ? span.end - (i ? cells[i - 1].end : 0.) : span.begin + cell.end;
                if (marks.empty()) {
                    visit(span.reverse ? cell.last : cell.first, plan->trace_knots.back());
                    visit(span.reverse ? cell.first : cell.last, end);
                }
                plan->trace_knots.push_back(end);
            }
        } else {
            visit(span.index, span.begin, span.end - span.begin);
            plan->trace_knots.push_back(span.end);
        }
    }
    double previous = 0.;
    for (auto &v : plan->visits) {
        // Consecutive copies of a pose have no intervening motion.
        if (v.time_s < 0)
            v.time_s = previous;
        previous = v.time_s + v.dwell_s;
    }
    plan->base_motion_s = plan->motion_s * rate;
    Fingerprint hash;
    hash.str("rhythm-quintic-v2");
    hash.str(plan->timing_policy);
    hash.str(plan->algorithm);
    if (radius > 0)
        hash.vector({radius});
    if (o["execution_identity"])
        hash.str(o["execution_identity"].as<std::string>());
    hash.str(input.input_type);
    hash.str(input.time_source);
    hash.str(input.pause_policy);
    hash.str(direction);
    hash.vector({double(cycles), rate, legacy, double(plan->strict), cfg.runtime.ctrl_frequency_hz});
    for (const auto &row : q)
        hash.vector(row);
    for (const auto *rows : {&input.velocities, &input.accelerations})
        for (const auto &row : *rows)
            hash.vector(row);
    hash.vector(input.times_s);
    for (const auto &e : input.events) {
        hash.str(e.id);
        hash.str(e.type);
        hash.str(e.origin);
        hash.vector({double(e.first), double(e.last), double(e.visit), e.duration_s});
    }
    for (const auto &name : cfg.joint_names)
        hash.str(name);
    hash.file(cfg.dynamics.urdf_path);
    hash.file(cfg.dynamics.gravity_correction_path);
    hash.str(cfg.dynamics.base_frame);
    hash.str(cfg.dynamics.tool_frame);
    hash.vector(cfg.dynamics.gravity_scale);
    hash.bytes(cfg.dynamics.gravity.data(), 3 * sizeof(double));
    for (const auto *v : {&c.geo.tolerance, &c.geo.lower, &c.geo.upper, &c.vel, &c.acc, &c.jerk, &c.reserve})
        hash.vector(*v);
    hash.vector(cfg.safety.limits.max_effort);
    hash.bytes(c.geo.tool_offset.matrix().data(), 16 * sizeof(double));
    const auto &friction = cfg.capability.admittance.calibration.friction;
    if (friction.enabled)
        for (const auto *values :
             {&friction.positive_coulomb, &friction.negative_coulomb, &friction.positive_viscous,
              &friction.negative_viscous, &friction.velocity_transition, &friction.velocity_resolution})
            hash.vector(*values);
    hash.vector({c.tcp_speed, c.normal_acc, c.geo.tcp_tolerance_m.value_or(0),
                 c.geo.orientation_tolerance_rad.value_or(0), plan->duration_s, plan->effort_ratio});
    if (!plan->endpoint_position.empty()) {
        hash.str("teaching_endpoint");
        hash.vector(plan->endpoint_position);
    }
    for (auto key :
         {"position_tolerance", "velocity_tolerance", "settle_s", "timeout_s", "feed", "tool_roll_tolerance_rad",
          "require_c2", "require_rest_endpoints", "require_effort_reserve", "require_jerk", "require_tool_limits"})
        if (o[key]) {
            hash.str(key);
            hash.str(YAML::Dump(o[key]));
        }
    require(!o["require_effort_reserve"].as<bool>(false) || plan->reserve_known,
            "required effort reserve is missing");
    require(!o["require_jerk"].as<bool>(false) || !c.jerk.empty(), "required jerk limit is missing");
    require(!o["require_tool_limits"].as<bool>(false) || (c.tcp_speed && c.normal_acc),
            "required tool limits are missing");
    plan->id = hash.id();
    return plan;
}

std::shared_ptr<const ReplayPlan> build_plan(const Record &input, const RobotCfg &cfg, const YAML::Node &o) {
    try {
        return build_plan_impl(input, cfg, o);
    } catch (const ReplayLimit &failure) {
        const double rate = o["rate"].as<double>(1.);
        if (rate <= .2 || o["feed"] || o["source_kind"].as<std::string>("general") == "contact_first" ||
            o["direction"].as<std::string>("forward") == "contact_cycle" ||
            (input.input_type == "timed" && !o["retime"].as<bool>(false)))
            throw;
        // A recorded block has fixed geometry. Its velocity, acceleration and
        // jerk scale with r, r² and r³. A later block can be more restrictive.
        // Bound the work and always verify the entire candidate, including
        // effort and both directions. Never return a substituted plan.
        auto options = YAML::Clone(o);
        double candidate = rate, scale = failure.stretch_needed;
        const auto check = [&](double slower) {
            options["rate"] = slower;
            try {
                return bool(build_plan_impl(input, cfg, options));
            } catch (const ReplayLimit &next) {
                scale = next.stretch_needed;
            } catch (const std::exception &) {
                scale = 0;
            }
            return false;
        };
        bool verified = false;
        for (int i = 0; input.input_type == "teaching" && i < 2 && scale > 1 && candidate > .2; ++i) {
            candidate = std::max(.2, std::floor(candidate * 100 / scale + 1e-9) / 100);
            if ((verified = check(candidate)))
                break;
        }
        if (!verified && candidate > .2) {
            candidate = std::max(.2, std::floor(candidate * 50 + 1e-9) / 100);
            verified = check(candidate);
        }
        if (!verified)
            throw;
        std::ostringstream message;
        message << failure.what() << " [verified_rate=" << std::fixed << std::setprecision(2) << candidate << "]";
        throw ReplayLimit(message.str());
    }
}

RobotCfg preview_config(const std::string &file) {
    const auto model = load_dynamics_cfg(file);
    if (!model)
        throw std::runtime_error(model.error().message);
    HardwareCapabilities caps;
    for (const auto &name : model->joint_names) {
        ActuatorCapability cap;
        cap.actuator_name = name;
        cap.joint_name = name;
        cap.min_pos = -1e6;
        cap.max_pos = 1e6;
        cap.max_vel = 1e12;
        cap.max_effort = 1e12;
        cap.max_kp = 1e12;
        cap.max_kd = 1e12;
        cap.supports_csp = true;
        caps.push_back(cap);
    }
    auto cfg = load_robot_cfg(file, caps);
    if (!cfg)
        throw std::runtime_error(cfg.error().message);
    return *cfg;
}

std::shared_ptr<const ReplayPlan> prepare_directory(const std::string &name, const RobotCfg &cfg,
                                                    const YAML::Node &o) {
    namespace fs = std::filesystem;
    const fs::path dir(name);
    require(fs::is_directory(dir), "trajectory directory does not exist");
    fs::path manifest = dir / "metadata.json";
    std::string file = "trajectory.csv";
    if (fs::exists(manifest)) {
        auto m = YAML::LoadFile(manifest.string());
        const auto version = m["format_version"].as<int>(1);
        require(version == 1 || version == 2, "unsupported trajectory manifest version");
        if (version == 2) {
            const auto type = m["input_type"].as<std::string>();
            file = type == "timed" ? "timed.csv" : type == "waypoints" ? "waypoints.csv" : "trajectory.csv";
        } else
            manifest.clear();
    } else
        manifest.clear();
    Dynamics model;
    require(bool(model.configure(cfg.dynamics)), "cannot inspect trajectory joint types");
    const auto record =
        teach_record::read_record(dir / file, manifest, cfg.joint_names, model.get_info().joint_types);
    return build_plan(record, cfg, o);
}

namespace {
std::string quoted(const std::string &s) {
    std::ostringstream out;
    out << '"';
    for (unsigned char ch : s) {
        if (ch == '"' || ch == '\\')
            out << '\\' << static_cast<char>(ch);
        else if (ch < 32)
            out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(ch) << std::dec;
        else
            out << static_cast<char>(ch);
    }
    out << '"';
    return out.str();
}
std::string array(const JointVector &q) {
    std::ostringstream out;
    out << std::setprecision(17) << '[';
    for (std::size_t j = 0; j < q.size(); ++j) {
        if (j)
            out << ',';
        out << q[j];
    }
    out << ']';
    return out.str();
}
} // namespace
std::string summary_json(const ReplayPlan &p) {
    std::ostringstream out;
    out << std::setprecision(17) << std::boolalpha;
    out << "{\"ok\":true,\"plan_id\":" << quoted(p.id) << ",\"duration_s\":" << p.duration_s
        << ",\"motion_s\":" << p.motion_s << ",\"dwell_s\":" << p.dwell_s << ",\"source\":" << quoted(p.source)
        << ",\"rate\":" << p.rate << ",\"base_motion_s\":" << p.base_motion_s
        << ",\"time_source\":" << quoted(p.time_source) << ",\"timing_policy\":" << quoted(p.timing_policy)
        << ",\"algorithm\":" << quoted(p.algorithm) << ",\"blend_radius_mm\":" << p.blend_radius_mm
        << ",\"visits\":[";
    for (std::size_t i = 0; i < p.visits.size(); ++i) {
        const auto &v = p.visits[i];
        if (i)
            out << ',';
        out << "{\"source_index\":" << v.source_index << ",\"time_s\":" << v.time_s
            << ",\"stop\":" << v.stop << ",\"rounded\":" << v.rounded << ",\"dwell_s\":" << v.dwell_s << "}";
    }
    out << "]" << ",\"strict\":" << p.strict << ",\"diagnostics\":{"
        << "\"tool_frame\":" << quoted(p.tool_frame) << ",\"tcp_offset_applied\":" << p.tcp_offset_applied
        << ",\"cartesian_checked\":" << p.cartesian_checked
        << ",\"geometric_error_evaluated\":" << (!p.strict && p.algorithm.empty()) << ",\"roll_checked\":" << p.roll_checked
        << ",\"sampled_roll_error_rad\":" << p.roll_error_rad << ","
        << "\"joint_max_error_ratio\":" << p.geometry.joint_ratio
        << ",\"tcp_error_observed_m\":" << p.geometry.position_m
        << ",\"tcp_error_bound_m\":" << p.geometry.position_bound_m
        << ",\"position_certified\":" << p.geometry.position_certified
        << ",\"orientation_error_observed_rad\":" << p.geometry.orientation_rad
        << ",\"orientation_error_bound_rad\":" << p.geometry.orientation_bound_rad
        << ",\"worst_position_source\":" << p.geometry.worst_position_source
        << ",\"worst_orientation_source\":" << p.geometry.worst_orientation_source
        << ",\"peak_velocity\":" << array(p.peak_velocity)
        << ",\"peak_acceleration\":" << array(p.peak_acceleration) << ",\"peak_jerk\":" << array(p.peak_jerk)
        << ",\"jerk_limit_known\":" << (!p.max_jerk.empty()) << ",\"sampled_effort_ratio\":" << p.effort_ratio
        << ",\"reserve_known\":" << p.reserve_known << ",\"friction_applied\":" << p.friction_applied
        << ",\"external_force\":\"unknown\",\"tcp_speed_sample_m_s\":" << p.tcp_speed_m_s
        << ",\"effective_max_vel\":" << array(p.max_vel) << ",\"effective_max_acc\":" << array(p.max_acc)
        << ",\"arrival_position\":" << array(p.arrival_position)
        << ",\"endpoint_position\":" << array(p.endpoint_position.empty() ? p.arrival_position : p.endpoint_position)
        << ",\"arrival_velocity\":" << array(p.arrival_velocity) << ",\"settle_s\":" << p.settle_s
        << ",\"arrival_timeout_s\":" << p.arrival_timeout_s
        << ",\"position_tolerance_source\":" << quoted(p.operator_position ? "operator" : "per_joint_default")
        << ",\"velocity_tolerance_source\":" << quoted(p.operator_velocity ? "operator" : "per_joint_default")
        << ",\"settle_source\":" << quoted(p.operator_settle ? "operator" : "default")
        << ",\"timeout_source\":" << quoted(p.operator_timeout ? "operator" : "default")
        << ",\"effective_max_effort\":" << array(p.max_effort) << ",\"max_jerk\":" << array(p.max_jerk)
        << ",\"effort_reserve\":" << array(p.effort_reserve)
        << ",\"tcp_speed_limit_known\":" << (p.max_tcp_speed > 0) << ",\"max_tcp_speed_m_s\":" << p.max_tcp_speed
        << ",\"normal_acc_limit_known\":" << (p.max_normal_acc > 0)
        << ",\"max_normal_acc_m_s2\":" << p.max_normal_acc << ",\"normal_acc_sample_m_s2\":" << p.normal_acc_m_s2
        << "},\"event_count\":" << p.boundaries.size() << "}";
    return out.str();
}
std::string sample_json(const ReplayPlan &p, double t) {
    const auto f = p.at(t);
    std::ostringstream out;
    out << std::setprecision(17) << std::boolalpha;
    out << "{\"ok\":true,\"plan_id\":" << quoted(p.id) << ",\"time_s\":" << std::clamp(t, 0., p.duration_s)
        << ",\"duration_s\":" << p.duration_s << ",\"positions\":" << array(f.state.q)
        << ",\"velocities\":" << array(f.state.v) << ",\"accelerations\":" << array(f.state.a)
        << ",\"jerk\":" << array(f.state.jerk) << ",\"source_index\":" << f.source_index << ",\"pass\":" << f.pass
        << ",\"event_id\":" << quoted(f.event_id) << ",\"holding\":" << f.holding << "}";
    return out.str();
}
} // namespace serial_arm::trajectory
