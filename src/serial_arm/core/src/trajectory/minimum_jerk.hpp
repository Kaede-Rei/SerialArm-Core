#pragma once

#include "serial_arm/trajectory/teach_record.hpp"

#include <Eigen/Core>
#include <Eigen/LU>

namespace serial_arm::trajectory {

// With position and time fixed, a quintic on every interval is determined by
// the velocity and acceleration at both ends. The integral of squared jerk
// gives a positive definite block tridiagonal system in the interior (v,a)
// pairs. Each 2x2 pivot is shared by all axes. Endpoints are at rest.
inline void minimum_jerk(teach_record::Record &knots) {
    const auto count = knots.positions.size(), n = knots.positions.front().size();
    knots.velocities.assign(count, std::vector<double>(n));
    knots.accelerations.assign(count, std::vector<double>(n));
    if (count <= 2)
        return;
    using Matrix = Eigen::Matrix2d;
    std::vector<Matrix> upper(count, Matrix::Zero());
    Matrix lower = Matrix::Zero();
    for (std::size_t i = 1; i + 1 < count; ++i) {
        const double l = 1 / (knots.times_s[i] - knots.times_s[i - 1]);
        const double r = 1 / (knots.times_s[i + 1] - knots.times_s[i]);
        const double l2 = l * l, r2 = r * r, l3 = l2 * l, r3 = r2 * r;
        Matrix pivot, cross;
        pivot << 192 * (l3 + r3), 36 * (r2 - l2), 36 * (r2 - l2), 9 * (l + r);
        cross << 168 * r3, -24 * r2, 24 * r2, -3 * r;
        pivot -= lower * upper[i - 1];
        teach_record::require(pivot.allFinite() && pivot.determinant() > 0, "invalid spline time spacing");
        const Matrix inv = pivot.inverse();
        upper[i] = inv * cross;
        for (std::size_t j = 0; j < n; ++j) {
            const double dl = (knots.positions[i][j] - knots.positions[i - 1][j]) * l3;
            const double dr = (knots.positions[i + 1][j] - knots.positions[i][j]) * r3;
            const Eigen::Vector2d rhs(360 * (dl * l + dr * r), 60 * (dr - dl));
            const Eigen::Vector2d prior(knots.velocities[i - 1][j], knots.accelerations[i - 1][j]);
            const Eigen::Vector2d x = inv * (rhs - lower * prior);
            knots.velocities[i][j] = x[0];
            knots.accelerations[i][j] = x[1];
        }
        lower = cross.transpose();
    }
    for (std::size_t i = count - 1; i-- > 1;)
        for (std::size_t j = 0; j < n; ++j) {
            const Eigen::Vector2d next(knots.velocities[i + 1][j], knots.accelerations[i + 1][j]);
            const Eigen::Vector2d correction = upper[i] * next;
            knots.velocities[i][j] -= correction[0];
            knots.accelerations[i][j] -= correction[1];
            teach_record::require(std::isfinite(knots.velocities[i][j]) && std::isfinite(knots.accelerations[i][j]),
                                  "nonfinite spline derivative");
        }
}

} // namespace serial_arm::trajectory
