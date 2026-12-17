#pragma once
#include "paper_sss/collision_geometry.hpp"
#include <map>
#include <algorithm>
#include <stdexcept>
#include <optional>
namespace paper_sss {
namespace detail {
// Certified sign filter only. An interval containing zero NEVER chooses an approximate sign.
inline DecimalInterval interval_add(DecimalInterval a, DecimalInterval b) {
    return {a.lo + b.lo, a.hi + b.hi};
}
inline DecimalInterval interval_multiply(DecimalInterval a, DecimalInterval b) {
    std::array<ExactDecimal, 4> v{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
    return {*std::min_element(v.begin(), v.end()), *std::max_element(v.begin(), v.end())};
}
inline DecimalInterval rational_bounds(const Ratio &x) {
    auto bounds = decimal_quotient_bounds(x.numerator, x.denominator, 32);
    return {bounds.first, bounds.second};
}
inline DecimalInterval cached_root_bounds(const Ratio &x) {
    using Key = std::pair<std::string, std::string>;
    static thread_local std::map<Key, DecimalInterval> cache;
    Key key{x.numerator.str(), x.denominator.str()};
    auto found = cache.find(key);
    if (found != cache.end())
        return found->second;
    auto bounds = sqrt_ratio_bounds(x, 32);
    if (cache.size() >= 64)
        cache.clear();
    cache.emplace(std::move(key), bounds);
    return bounds;
}
inline DecimalInterval quadratic_bounds(const QuadraticNumber &x) {
    auto base = rational_bounds(x.a);
    if (!x.b.numerator.sign())
        return base;
    return interval_add(base,
                        interval_multiply(rational_bounds(x.b), cached_root_bounds(x.radicand)));
}
inline std::optional<int> interval_sign(DecimalInterval x) {
    if (x.lo.sign() > 0)
        return 1;
    if (x.hi.sign() < 0)
        return -1;
    if (x.lo.zero() && x.hi.zero())
        return 0;
    return std::nullopt;
}
inline std::size_t coefficient_size(const Ratio &x) {
    return x.numerator.str().size() + x.denominator.str().size();
}
inline std::optional<int> quadratic_filtered_sign(const Ratio &a, const Ratio &b,
                                                  const Ratio &rad) {
    if (coefficient_size(a) + coefficient_size(b) + coefficient_size(rad) < 128)
        return std::nullopt;
    try {
        return interval_sign(interval_add(
            rational_bounds(a), interval_multiply(rational_bounds(b), cached_root_bounds(rad))));
    } catch (const std::runtime_error &) {
        return std::nullopt;
    }
}
inline std::optional<int> biquadratic_filtered_sign(const QuadraticNumber &a,
                                                    const QuadraticNumber &b, const Ratio &rad) {
    if (coefficient_size(a.a) + coefficient_size(a.b) + coefficient_size(b.a) +
            coefficient_size(b.b) + coefficient_size(rad) <
        256)
        return std::nullopt;
    try {
        return interval_sign(interval_add(
            quadratic_bounds(a), interval_multiply(quadratic_bounds(b), cached_root_bounds(rad))));
    } catch (const std::runtime_error &) {
        return std::nullopt;
    }
}
} // namespace detail
} // namespace paper_sss
