#include "paper_sss/rotation_bounds.hpp"
#include <algorithm>
#include <stdexcept>
#include <sstream>
namespace paper_sss {
namespace {
using I = DecimalInterval;
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
ExactDecimal integer(unsigned n) {
    return ExactDecimal::parse(std::to_string(n));
}
I exact(const ExactDecimal &x) {
    return {x, x};
}
I neg(I a) {
    return {-a.hi, -a.lo};
}
I round(I a, unsigned p) {
    auto l = decimal_quotient_bounds(a.lo, D("1"), p), h = decimal_quotient_bounds(a.hi, D("1"), p);
    return {l.first, h.second};
}
I add(I a, I b) {
    return {a.lo + b.lo, a.hi + b.hi};
}
I sub(I a, I b) {
    return add(a, neg(b));
}
I mul(I a, I b, unsigned p) {
    std::array<ExactDecimal, 4> v{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
    return round({*std::min_element(v.begin(), v.end()), *std::max_element(v.begin(), v.end())}, p);
}
I div(I a, const ExactDecimal &b, unsigned p) {
    if (b.sign() <= 0)
        throw std::runtime_error("interval division requires positive scalar");
    return {decimal_quotient_bounds(a.lo, b, p).first, decimal_quotient_bounds(a.hi, b, p).second};
}
ExactDecimal maxabs(I a) {
    return std::max(a.lo.sign() < 0 ? -a.lo : a.lo, a.hi.sign() < 0 ? -a.hi : a.hi);
}
ExactDecimal minabs(I a) {
    if (a.lo.sign() <= 0 && a.hi.sign() >= 0)
        return {};
    return std::min(a.lo.sign() < 0 ? -a.lo : a.lo, a.hi.sign() < 0 ? -a.hi : a.hi);
}
I error(I a, const ExactDecimal &e) {
    return {a.lo - e, a.hi + e};
}
I atan_inverse(unsigned denominator, unsigned p) {
    auto x = div(exact(D("1")), integer(denominator), p), square = mul(x, x, p), power = x,
         sum = exact(D("0"));
    unsigned N = p + 8;
    for (unsigned k = 0; k < N; ++k) {
        auto term = div(power, integer(2 * k + 1), p);
        sum = k % 2 ? sub(sum, term) : add(sum, term);
        power = mul(power, square, p);
    }
    return error(sum, maxabs(div(power, integer(2 * N + 1), p)));
}
I pi(unsigned p) {
    return sub(mul(exact(D("16")), atan_inverse(5, p), p),
               mul(exact(D("4")), atan_inverse(239, p), p));
}
ExactDecimal reduce_degrees(ExactDecimal a) {
    auto q = decimal_quotient_bounds(a, D("360"), 0).first;
    a = a - q * D("360");
    if (D("180") < a)
        a = a - D("360");
    return a;
}
std::pair<I, I> half_trig(const ExactDecimal &degrees, I pi_bound, unsigned p) {
    auto a = reduce_degrees(degrees);
    auto zero = exact(D("0")), one = exact(D("1"));
    if (a.zero())
        return {one, zero};
    if (a == D("180"))
        return {zero, one};
    if (a == D("-180"))
        return {zero, neg(one)};
    auto x = div(mul(exact(a), pi_bound, p), D("360"), p), square = mul(x, x, p);
    I sine = x, cosine = one, st = x, ct = one;
    unsigned N = p + 8;
    for (unsigned k = 1; k <= N; ++k) {
        st = neg(div(mul(st, square, p), integer((2 * k) * (2 * k + 1)), p));
        ct = neg(div(mul(ct, square, p), integer((2 * k - 1) * (2 * k)), p));
        sine = add(sine, st);
        cosine = add(cosine, ct);
    }
    auto sr = div(mul(st, square, p), integer((2 * N + 2) * (2 * N + 3)), p),
         cr = div(mul(ct, square, p), integer((2 * N + 1) * (2 * N + 2)), p);
    return {error(cosine, maxabs(cr)), error(sine, maxabs(sr))};
}
std::array<I, 4> hamilton(const std::array<I, 4> &a, const std::array<I, 4> &b, unsigned p) {
    auto m = [&](int i, int j) { return mul(a[i], b[j], p); };
    return {sub(sub(sub(m(0, 0), m(1, 1)), m(2, 2)), m(3, 3)),
            sub(add(add(m(0, 1), m(1, 0)), m(2, 3)), m(3, 2)),
            add(sub(add(m(0, 2), m(2, 0)), m(1, 3)), m(3, 1)),
            add(sub(add(m(0, 3), m(1, 2)), m(2, 1)), m(3, 0))};
}
} // namespace
RotationBounds enclose_rotation(const PoseInput &pose, unsigned p) {
    if (p < 12 || p > 128)
        throw std::runtime_error("rotation precision must be 12..128 decimal places");
    RotationBounds out;
    out.precision = p;
    if (pose.encoding == OrientationEncoding::RawQuaternion) {
        if (pose.orientation.size() != 4)
            throw std::runtime_error("quaternion requires 4 coordinates");
        bool nonzero = false;
        for (int k = 0; k < 4; ++k) {
            out.quaternion[k] = exact(pose.orientation[k]);
            nonzero = nonzero || !pose.orientation[k].zero();
        }
        if (!nonzero)
            throw std::runtime_error("zero quaternion");
    } else {
        if (pose.orientation.size() != 3)
            throw std::runtime_error("legacy rotation requires 3 angles");
        unsigned work = p + 16;
        auto pb = pi(work);
        auto phi = half_trig(pose.orientation[0], pb, work),
             theta = half_trig(pose.orientation[1], pb, work),
             xi = half_trig(pose.orientation[2], pb, work);
        auto z = exact(D("0"));
        out.quaternion = hamilton(
            hamilton({theta.first, theta.second, z, z}, {phi.first, z, z, phi.second}, work),
            {xi.first, xi.second, z, z}, work);
        for (auto &v : out.quaternion)
            v = round(v, p);
    }
    for (int c = 0; c < 4; ++c) {
        bool possible = true, certified = true;
        for (int j = 0; j < 4; ++j)
            if (c != j) {
                if (maxabs(out.quaternion[c]) < minabs(out.quaternion[j]))
                    possible = false;
                if (minabs(out.quaternion[c]) < maxabs(out.quaternion[j]))
                    certified = false;
            }
        if (possible)
            out.possible_charts.push_back(c);
        if (certified && minabs(out.quaternion[c]).sign() > 0)
            out.certified_charts.push_back(c);
    }
    out.chart_membership_resolved = out.possible_charts == out.certified_charts;
    return out;
}
std::string rotation_bounds_report(const PoseInput &pose, unsigned precision) {
    auto b = enclose_rotation(pose, precision);
    std::ostringstream s;
    s << "{\"precision\":" << b.precision
      << ",\"membership_resolved\":" << (b.chart_membership_resolved ? "true" : "false")
      << ",\"quaternion_bounds\":[";
    for (int k = 0; k < 4; ++k) {
        if (k)
            s << ',';
        s << "[" << b.quaternion[k].lo.str() << ',' << b.quaternion[k].hi.str() << ']';
    }
    s << "],\"possible_charts\":[";
    for (std::size_t k = 0; k < b.possible_charts.size(); ++k) {
        if (k)
            s << ',';
        s << b.possible_charts[k];
    }
    s << "],\"certified_charts\":[";
    for (std::size_t k = 0; k < b.certified_charts.size(); ++k) {
        if (k)
            s << ',';
        s << b.certified_charts[k];
    }
    s << "]}";
    return s.str();
}

} // namespace paper_sss
