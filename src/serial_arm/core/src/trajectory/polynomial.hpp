#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace serial_arm::trajectory::polynomial {
using Coeff = std::vector<double>;

inline double choose(unsigned n, unsigned k) {
    double c = 1;
    for (unsigned i = 1; i <= k; ++i)
        c *= double(n - i + 1) / i;
    return c;
}

inline Coeff bernstein(const Coeff &power) {
    Coeff b(power.size());
    for (unsigned i = 0; i < b.size(); ++i)
        for (unsigned k = 0; k <= i; ++k)
            b[i] += power[k] * choose(i, k) / choose(b.size() - 1, k);
    return b;
}

inline double eval(const Coeff &b, double x) {
    std::array<double, 16> v{};
    std::copy(b.begin(), b.end(), v.begin());
    for (std::size_t n = b.size(); n > 1; --n)
        for (std::size_t i = 0; i < n - 1; ++i)
            v[i] += (v[i + 1] - v[i]) * x;
    return v[0];
}

inline Coeff derivative(const Coeff &b, double dt) {
    if (b.size() < 2)
        return {0};
    Coeff out(b.size() - 1);
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i] = out.size() * (b[i + 1] - b[i]) / dt;
    return out;
}

inline std::pair<Coeff, Coeff> split(const Coeff &b, double x) {
    Coeff work = b, left(b.size()), right(b.size());
    for (std::size_t k = 0; k < b.size(); ++k) {
        left[k] = work.front();
        right[b.size() - 1 - k] = work[b.size() - 1 - k];
        for (std::size_t j = 0; j + 1 < b.size() - k; ++j)
            work[j] += (work[j + 1] - work[j]) * x;
    }
    return {left, right};
}

inline Coeff restrict_to(const Coeff &b, double l, double r) {
    if (l == 0 && r == 1)
        return b;
    auto left = split(b, r).first;
    return l == 0 ? left : split(left, l / r).second;
}

// Bounds cover the entire polynomial. Subdivision tightens the coefficient hull
// without creating additional knots in the executed trajectory.
inline std::pair<double, double> bounds(const Coeff &b, int depth = 5) {
    const auto mm = std::minmax_element(b.begin(), b.end());
    const double lo = std::min(b.front(), b.back()), hi = std::max(b.front(), b.back());
    if (!depth || (*mm.first >= lo - 1e-12 && *mm.second <= hi + 1e-12))
        return {*mm.first, *mm.second};
    const auto halves = split(b, .5);
    const auto a = bounds(halves.first, depth - 1), c = bounds(halves.second, depth - 1);
    return {std::min(a.first, c.first), std::max(a.second, c.second)};
}

inline Coeff product(const Coeff &a, const Coeff &b) {
    const unsigned n = a.size() - 1, m = b.size() - 1;
    Coeff out(n + m + 1);
    for (unsigned i = 0; i <= n; ++i)
        for (unsigned j = 0; j <= m; ++j)
            out[i + j] += a[i] * b[j] * choose(n, i) * choose(m, j) / choose(n + m, i + j);
    return out;
}

// de Casteljau composition in Bernstein form avoids subtracting nearly equal
// absolute positions when a short piece sits late in a long recording.
inline Coeff compose(const std::array<double, 4> &q, const Coeff &station) {
    Coeff complement = station;
    for (double &v : complement)
        v = 1 - v;
    std::array<Coeff, 4> c{{{q[0]}, {q[1]}, {q[2]}, {q[3]}}};
    for (std::size_t n = 3; n > 0; --n)
        for (std::size_t i = 0; i < n; ++i) {
            auto a = product(complement, c[i]);
            const auto b = product(station, c[i + 1]);
            for (std::size_t j = 0; j < a.size(); ++j)
                a[j] += b[j];
            c[i] = std::move(a);
        }
    return c[0];
}
} // namespace serial_arm::trajectory::polynomial
