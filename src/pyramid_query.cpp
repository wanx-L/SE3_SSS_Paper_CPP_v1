#include "paper_sss/pyramid_query.hpp"
#include "paper_sss/detail/query_profile.hpp"
#include "paper_sss/detail/algebraic_filter.hpp"
#include <algorithm>
#include <stdexcept>
namespace paper_sss {
namespace {
using N = BiquadraticNumber;
using P = BiquadraticPoint;
Ratio Q(const char *s) {
    return Ratio(ExactDecimal::parse(s));
}
QuadraticNumber c(const Ratio &x, const Ratio &rad) {
    return {x, {}, rad};
}
void compatible(const N &x, const N &y) {
    if (!(x.outer_squared == y.outer_squared) || !(x.a.radicand == y.a.radicand))
        throw std::runtime_error("incompatible biquadratic fields");
}
N number(const Ratio &x, const Ratio &inner, const Ratio &outer) {
    return {c(x, inner), c({}, inner), outer};
}
P lift(const RationalPoint &p, const Ratio &inner, const Ratio &outer) {
    return {number(p[0], inner, outer), number(p[1], inner, outer), number(p[2], inner, outer)};
}
P add(const P &a, const P &b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
P sub(const P &a, const P &b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
N dot(const P &a, const P &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
P cross(const P &a, const P &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
bool zero(const P &a) {
    return !a[0].sign() && !a[1].sign() && !a[2].sign();
}
RationalPoint rcross(const RationalPoint &a, const RationalPoint &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
bool separation_axis(const P &axis, const std::vector<P> &a, const std::vector<P> &b) {
    if (zero(axis))
        return false;
    auto alo = dot(a[0], axis), ahi = alo, blo = dot(b[0], axis), bhi = blo;
    for (std::size_t i = 1; i < a.size(); ++i) {
        auto value = dot(a[i], axis);
        if ((value - alo).sign() < 0)
            alo = value;
        if ((value - ahi).sign() > 0)
            ahi = value;
    }
    for (std::size_t i = 1; i < b.size(); ++i) {
        auto value = dot(b[i], axis);
        if ((value - blo).sign() < 0)
            blo = value;
        if ((value - bhi).sign() > 0)
            bhi = value;
    }
    return (ahi - blo).sign() < 0 || (bhi - alo).sign() < 0;
}
} // namespace
BiquadraticNumber::BiquadraticNumber(QuadraticNumber first, QuadraticNumber second, Ratio outer)
    : a(std::move(first)), b(std::move(second)), outer_squared(std::move(outer)) {
    if (!(a.radicand == b.radicand) || outer_squared.numerator.sign() < 0)
        throw std::runtime_error("invalid biquadratic representation");
    if (!outer_squared.numerator.sign())
        b = c({}, a.radicand);
}
int BiquadraticNumber::sign() const {
    int sa = a.sign(), sb = b.sign();
    if (!sb)
        return sa;
    if (!sa)
        return sb;
    if (sa == sb)
        return sa;
    if (auto filtered = detail::biquadratic_filtered_sign(a, b, outer_squared))
        return *filtered;
    auto delta = a * a - b * b * c(outer_squared, a.radicand);
    int comparison = delta.sign();
    return !comparison ? 0 : comparison > 0 ? sa : sb;
}
N operator+(const N &x, const N &y) {
    compatible(x, y);
    return {x.a + y.a, x.b + y.b, x.outer_squared};
}
N operator-(const N &x, const N &y) {
    compatible(x, y);
    return {x.a - y.a, x.b - y.b, x.outer_squared};
}
N operator*(const N &x, const N &y) {
    compatible(x, y);
    return {x.a * y.a + x.b * y.b * c(x.outer_squared, x.a.radicand), x.a * y.b + x.b * y.a,
            x.outer_squared};
}
PyramidGeometry footprint_pyramid(const ApproximateFootprint &f) {
    PyramidGeometry out;
    const auto &a = f.rotation.means[0];
    const auto &b = f.rotation.means[1];
    auto edge = vector_subtract(b, a), normal = rcross(a, b);
    auto edge2 = vector_dot(edge, edge), normal2 = vector_dot(normal, normal),
         d2 = f.rotation.shared_radius_squared, t2 = f.translation_radius_squared;
    if (d2.numerator.sign() < 0 || t2.numerator.sign() < 0)
        throw std::runtime_error("negative footprint squared radius");
    if (!edge2.numerator.sign() || !normal2.numerator.sign())
        return out;
    auto h2 = normal2 / edge2;
    if (!(d2 < h2))
        return out; // No three-ball common tangent facets; no central pyramid.
    auto projection = vector_subtract(a, vector_scale(edge, vector_dot(a, edge) / edge2));
    out.active = true;
    out.inner_squared = d2 * t2;
    if (!d2.numerator.sign())
        out.outer_squared = t2 / normal2;
    else
        out.outer_squared = d2 * (h2 - d2) / (h2 * normal2);
    for (int vertex = 0; vertex < 3; ++vertex) {
        auto center = vertex == 0 ? a : vertex == 1 ? b : RationalPoint{};
        QuadraticNumber offset(vertex < 2 ? d2 / h2 : Q("0"), Q("1") / h2, out.inner_squared);
        QuadraticNumber height(Q("1"), {}, out.inner_squared);
        if (d2.numerator.sign())
            height = QuadraticNumber(vertex < 2 ? Q("1") : Q("0"), Q("1") / d2, out.inner_squared);
        for (int sign : {-1, 1}) {
            P point;
            for (int k = 0; k < 3; ++k) {
                auto base = c(f.translation_center[k] + center[k], out.inner_squared) -
                            offset * c(projection[k], out.inner_squared);
                auto vertical =
                    height * c(normal[k] * (sign > 0 ? Q("1") : Q("-1")), out.inner_squared);
                point[k] = N(base, vertical, out.outer_squared);
            }
            out.vertices[2 * vertex + (sign > 0 ? 0 : 1)] = point;
        }
    }
    return out;
}
bool separated_from_pyramid(const Feature &f, const PyramidGeometry &p) {
    if (f.vertices.empty() || f.vertices.size() > 3)
        throw std::runtime_error("pyramid query expects point, edge or facet");
    if (!p.active)
        return true;
    std::vector<P> a(p.vertices.begin(), p.vertices.end()), b;
    for (const auto &v : f.vertices)
        b.push_back(lift(v, p.inner_squared, p.outer_squared));
    auto separated = [&](const P &axis) { return separation_axis(axis, a, b); };
    std::vector<P> edges;
    for (int i = 0; i < 6; ++i)
        for (int j = i + 1; j < 6; ++j) {
            auto e = sub(a[j], a[i]);
            if (!zero(e))
                edges.push_back(e);
        }
    std::vector<P> feature_edges;
    for (std::size_t i = 0; i < b.size(); ++i)
        for (std::size_t j = i + 1; j < b.size(); ++j)
            feature_edges.push_back(sub(b[j], b[i]));
    for (int axis = 0; axis < 3; ++axis) {
        RationalPoint basis;
        basis[axis] = Q("1");
        if (separated(lift(basis, p.inner_squared, p.outer_squared)))
            return true;
    }
    P planar_normal{};
    bool planar = true;
    for (int i = 0; i < 6; ++i)
        for (int j = i + 1; j < 6; ++j)
            for (int k = j + 1; k < 6; ++k) {
                auto n = cross(sub(a[j], a[i]), sub(a[k], a[i]));
                if (zero(n))
                    continue;
                if (zero(planar_normal))
                    planar_normal = n;
                if (separated(n))
                    return true;
            }
    if (!zero(planar_normal))
        for (int i = 1; i < 6; ++i)
            if (dot(planar_normal, sub(a[i], a[0])).sign())
                planar = false;
    if (planar && !zero(planar_normal))
        for (const auto &e : edges)
            if (separated(cross(planar_normal, e)))
                return true;
    if (zero(planar_normal))
        for (const auto &e : edges) {
            if (separated(e))
                return true;
            for (int axis = 0; axis < 3; ++axis) {
                RationalPoint basis;
                basis[axis] = Q("1");
                if (separated(cross(e, lift(basis, p.inner_squared, p.outer_squared))))
                    return true;
            }
        }
    if (b.size() == 3) {
        auto n = cross(sub(b[1], b[0]), sub(b[2], b[0]));
        if (separated(n))
            return true;
        for (const auto &e : feature_edges)
            if (separated(cross(n, e)))
                return true;
    }
    if (b.size() < 3 || (b.size() == 3 && zero(cross(sub(b[1], b[0]), sub(b[2], b[0])))))
        for (const auto &e : feature_edges)
            for (int axis = 0; axis < 3; ++axis) {
                RationalPoint basis;
                basis[axis] = Q("1");
                if (separated(cross(e, lift(basis, p.inner_squared, p.outer_squared))))
                    return true;
            }
    for (const auto &e : edges)
        for (const auto &g : feature_edges)
            if (separated(cross(e, g)))
                return true;
    return false;
}
FootprintCollisionQuery::FootprintCollisionQuery(const ApproximateFootprint &f) : footprint_(f) {
    detail::QueryTimer timer(detail::QueryPhase::QuerySetup);
    const auto &d2 = f.rotation.shared_radius_squared;
    const auto &t2 = f.translation_radius_squared;
    if (d2.numerator.sign() < 0 || t2.numerator.sign() < 0)
        throw std::runtime_error("negative footprint squared radius");
    a_ = vector_add(f.translation_center, f.rotation.means[0]);
    b_ = vector_add(f.translation_center, f.rotation.means[1]);
    single_ = f.rotation.means[0] == RationalPoint{} && f.rotation.means[1] == RationalPoint{};
    if (!single_)
        capsule_ = !(d2 < feature_distance_squared({{f.translation_center}}, {{a_, b_}}).squared);
    if (!single_ && !capsule_) {
        ice_a_ = ice_cream_geometry(f.translation_center, a_, d2);
        ice_b_ = ice_cream_geometry(f.translation_center, b_, d2);
    }
}
bool FootprintCollisionQuery::separated(const Feature &feature, FootprintQueryTrace *output) {
    if (feature.vertices.empty() || feature.vertices.size() > 3)
        throw std::runtime_error("footprint query expects point, edge or facet");
    FootprintQueryTrace local;
    auto &trace = output ? *output : local;
    trace = {};
    const auto &d2 = footprint_.rotation.shared_radius_squared;
    const auto &t2 = footprint_.translation_radius_squared;
    if (single_) {
        trace.single_ball = true;
        trace.subqueries = 1;
        trace.terminal = "single-ball";
        return detail::profiled(detail::QueryPhase::Ball, [&] {
            return separated_from_ball(feature, {footprint_.translation_center, {d2, t2}});
        });
    }
    if (capsule_) {
        trace.capsule_only = true;
        trace.subqueries = 1;
        trace.terminal = "degenerate-capsule";
        return detail::profiled(detail::QueryPhase::Capsule,
                                [&] { return separated_from_capsule(feature, a_, b_, {d2, t2}); });
    }
    ++trace.subqueries;
    if (!detail::profiled(detail::QueryPhase::IccA, [&] {
            return separated_from_ice_cream(feature, ice_a_, t2, &trace.ice_cream_a);
        })) {
        trace.terminal = "icc-A";
        return false;
    }
    ++trace.subqueries;
    if (!detail::profiled(detail::QueryPhase::IccB, [&] {
            return separated_from_ice_cream(feature, ice_b_, t2, &trace.ice_cream_b);
        })) {
        trace.terminal = "icc-B";
        return false;
    }
    ++trace.subqueries;
    if (!detail::profiled(detail::QueryPhase::Capsule,
                          [&] { return separated_from_capsule(feature, a_, b_, {d2, t2}); })) {
        trace.terminal = "AB-capsule";
        return false;
    }
    if (!pyramid_)
        pyramid_ = detail::profiled(detail::QueryPhase::PyramidBuild,
                                    [&] { return footprint_pyramid(footprint_); });
    trace.pyramid_active = pyramid_->active;
    ++trace.subqueries;
    if (!detail::profiled(detail::QueryPhase::Pyramid,
                          [&] { return separated_from_pyramid(feature, *pyramid_); })) {
        trace.terminal = "pyramid";
        return false;
    }
    trace.terminal = "separated";
    return true;
}
bool separated_from_footprint(const Feature &feature, const ApproximateFootprint &f,
                              FootprintQueryTrace *output) {
    return FootprintCollisionQuery(f).separated(feature, output);
}
} // namespace paper_sss
