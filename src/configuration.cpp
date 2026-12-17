#include "paper_sss/configuration.hpp"
#include <algorithm>
#include <cmath>
namespace paper_sss {
namespace {
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
Ratio Q(const char *s) {
    return Ratio(D(s));
}
using N = QuadraticNumber;
using A = std::array<N, 4>;
N c(const char *s) {
    return {Q(s), {}, Q("2")};
}
A multiply(const A &a, const A &b) {
    return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}
std::optional<A> legacy_exact(const PoseInput &p) {
    if (p.encoding != OrientationEncoding::LegacyDegrees || p.orientation.size() != 3)
        return {};
    std::array<unsigned, 3> angles{};
    for (int i = 0; i < 3; ++i) {
        auto turns = decimal_quotient_bounds(p.orientation[i], D("45"), 0);
        if (p.orientation[i] != turns.first * D("45"))
            return {};
        auto cycles = decimal_quotient_bounds(turns.first, D("8"), 0).first;
        angles[i] = unsigned((turns.first - cycles * D("8")).unsigned_integer());
    }
    auto axis = [&](int which, unsigned angle) {
        A q{c("1"), c("0"), c("0"), c("0")};
        N t = c("0");
        switch (angle) {
        case 1:
            t = {Q("-1"), Q("1"), Q("2")};
            break;
        case 2:
            t = c("1");
            break;
        case 3:
            t = {Q("1"), Q("1"), Q("2")};
            break;
        case 4:
            q[0] = c("0");
            t = c("1");
            break;
        case 5:
            t = {Q("-1"), Q("-1"), Q("2")};
            break;
        case 6:
            t = c("-1");
            break;
        case 7:
            t = {Q("1"), Q("-1"), Q("2")};
            break;
        default:
            break;
        }
        q[which] = t;
        return q;
    };
    return multiply(multiply(axis(1, angles[1]), axis(3, angles[0])), axis(1, angles[2]));
}
DecimalInterval ratio_bounds(const Ratio &x, unsigned p) {
    auto b = decimal_quotient_bounds(x.numerator, x.denominator, p);
    return {b.first, b.second};
}
DecimalInterval mul(DecimalInterval a, DecimalInterval b) {
    std::array<ExactDecimal, 4> v{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
    return {*std::min_element(v.begin(), v.end()), *std::max_element(v.begin(), v.end())};
}
DecimalInterval bounds(const N &x, unsigned p) {
    auto a = ratio_bounds(x.a, p), b = ratio_bounds(x.b, p),
         root = sqrt_ratio_bounds(x.radicand, p);
    auto product = mul(b, root);
    return {a.lo + product.lo, a.hi + product.hi};
}
DecimalInterval ratio_interval(DecimalInterval numerator, DecimalInterval denominator, unsigned p) {
    if (denominator.lo.sign() <= 0 && denominator.hi.sign() >= 0)
        throw std::runtime_error("endpoint quaternion divisor contains zero");
    std::array<Ratio, 4> v{Ratio(numerator.lo, denominator.lo), Ratio(numerator.lo, denominator.hi),
                           Ratio(numerator.hi, denominator.lo),
                           Ratio(numerator.hi, denominator.hi)};
    auto lo = ratio_bounds(*std::min_element(v.begin(), v.end()), p),
         hi = ratio_bounds(*std::max_element(v.begin(), v.end()), p);
    return {lo.lo, hi.hi};
}
} // namespace
double approximate(const ExactDecimal &x) {
    try {
        double value = std::stod(x.str());
        return std::isfinite(value) ? value : 0.0;
    } catch (...) {
        return x.sign() * 1e100;
    }
}
const ChartEnclosure *pose_chart(const PoseEnclosure &p, int chart) {
    for (const auto &c : p.charts)
        if (c.chart == chart)
            return &c;
    return nullptr;
}
PoseEnclosure represent_pose(const PoseInput &p, unsigned precision) {
    PoseEnclosure out;
    out.source = p;
    try {
        if (auto exact = legacy_exact(p)) {
            auto q = *exact;
            std::array<N, 4> absolute = q;
            for (auto &x : absolute)
                if (x.sign() < 0)
                    x = c("0") - x;
            for (int chart = 0; chart < 4; ++chart) {
                bool largest = absolute[chart].sign() > 0;
                for (int j = 0; j < 4; ++j)
                    if ((absolute[chart] - absolute[j]).sign() < 0)
                        largest = false;
                if (!largest)
                    continue;
                ChartEnclosure enclosure;
                enclosure.chart = chart;
                for (int j = 0; j < 4; ++j) {
                    auto h = (c("0") - q[j]) / q[chart];
                    if (!h.sign())
                        enclosure.h[j] = {D("0"), D("0")};
                    else if (!(h - c("1")).sign())
                        enclosure.h[j] = {D("1"), D("1")};
                    else if (!(h + c("1")).sign())
                        enclosure.h[j] = {D("-1"), D("-1")};
                    else {
                        enclosure.h[j] = bounds(h, precision);
                        enclosure.h[j].lo = std::max(enclosure.h[j].lo, D("-1"));
                        enclosure.h[j].hi = std::min(enclosure.h[j].hi, D("1"));
                    }
                }
                out.charts.push_back(std::move(enclosure));
            }
        } else {
            auto q = enclose_rotation(p, precision);
            for (auto chart : q.certified_charts) {
                ChartEnclosure enclosure;
                enclosure.chart = chart;
                for (int j = 0; j < 4; ++j) {
                    if (j == chart)
                        enclosure.h[j] = {D("-1"), D("-1")};
                    else {
                        auto n = q.quaternion[j];
                        n = {-n.hi, -n.lo};
                        enclosure.h[j] = ratio_interval(n, q.quaternion[chart], precision);
                        enclosure.h[j].lo = std::max(enclosure.h[j].lo, D("-1"));
                        enclosure.h[j].hi = std::min(enclosure.h[j].hi, D("1"));
                    }
                }
                out.charts.push_back(std::move(enclosure));
            }
        }
        if (out.charts.empty()) {
            out.error = "no certified rotation chart (legacy algebraic/tie unresolved)";
            return out;
        }
        auto h = display_homogeneous(out, out.charts.front().chart);
        double norm = 0;
        for (int j = 0; j < 4; ++j) {
            out.display_quaternion[j] = approximate(h[j]);
            norm += out.display_quaternion[j] * out.display_quaternion[j];
        }
        norm = std::sqrt(norm);
        for (auto &x : out.display_quaternion)
            x /= norm;
    } catch (const std::exception &e) {
        out.error = e.what();
    }
    return out;
}
std::array<ExactDecimal, 4> display_homogeneous(const PoseEnclosure &p, int chart) {
    auto found = pose_chart(p, chart);
    if (!found)
        throw std::runtime_error("pose has no certified selected chart");
    std::array<ExactDecimal, 4> q;
    for (int k = 0; k < 4; ++k)
        q[k] = (found->h[k].lo + found->h[k].hi) * D("0.5");
    return q;
}
bool contains_pose(const ProductTree &tree, NodeId id, const PoseEnclosure &p) {
    const auto &n = tree.node(id);
    const auto &t = tree.translations().node(n.t);
    for (int k = 0; k < 3; ++k)
        if (p.source.position[k] < t.box.lo[k] || t.box.hi[k] < p.source.position[k])
            return false;
    if (!n.r)
        return !p.charts.empty();
    const auto &r = tree.rotations().node(n.r);
    auto chart = pose_chart(p, r.chart);
    if (!chart)
        return false;
    for (int k = 0; k < 4; ++k)
        if (chart->h[k].lo < r.box.lo[k] || r.box.hi[k] < chart->h[k].hi)
            return false;
    return true;
}
} // namespace paper_sss
