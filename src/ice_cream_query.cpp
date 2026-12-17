#include "paper_sss/ice_cream_query.hpp"
#include <stdexcept>
namespace paper_sss {
namespace {
Ratio Q(const char *s) {
    return Ratio(ExactDecimal::parse(s));
}
Ratio neg(const Ratio &x) {
    return Q("0") - x;
}
RationalPoint cross(const RationalPoint &a, const RationalPoint &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
using N = QuadraticNumber;
using P = std::array<N, 3>;
N constant(const Ratio &x, const Ratio &rad) {
    return {x, {}, rad};
}
P lift(const RationalPoint &p, const Ratio &rad) {
    return {constant(p[0], rad), constant(p[1], rad), constant(p[2], rad)};
}
P plus(const P &a, const P &b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
P minus(const P &a, const P &b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
P scale(const P &a, const N &b) {
    return {a[0] * b, a[1] * b, a[2] * b};
}
N dot(const P &a, const P &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
bool unit_interval(const N &x, bool open) {
    auto one = constant(Q("1"), x.radicand);
    return open ? x.sign() > 0 && (one - x).sign() > 0 : x.sign() >= 0 && (one - x).sign() >= 0;
}
struct Roots {
    bool all = false;
    std::vector<N> values;
};
Roots roots(const Ratio &a, const Ratio &b, const Ratio &c) {
    if (!a.numerator.sign()) {
        if (!b.numerator.sign())
            return {!c.numerator.sign(), {}};
        return {false, {N(neg(c) / b)}};
    }
    auto disc = b * b - Q("4") * a * c;
    if (disc.numerator.sign() < 0)
        return {};
    auto denominator = Q("2") * a;
    Roots out;
    out.values.push_back({neg(b) / denominator, Q("1") / denominator, disc});
    if (disc.numerator.sign())
        out.values.push_back({neg(b) / denominator, neg(Q("1")) / denominator, disc});
    return out;
}
struct Cone {
    RationalPoint axis;
    Ratio h2, r2, k;
    Ratio form(const RationalPoint &z) const {
        return k * vector_dot(z, z) - vector_dot(axis, z) * vector_dot(axis, z);
    }
    Ratio bilinear(const RationalPoint &a, const RationalPoint &b) const {
        return k * vector_dot(a, b) - vector_dot(axis, a) * vector_dot(axis, b);
    }
    bool axial(const P &z) const {
        auto axial = dot(z, lift(axis, z[0].radicand));
        return axial.sign() > 0 && (constant(k, axial.radicand) - axial).sign() > 0;
    }
};
bool close_enough(const N &distance, const Ratio &s2) {
    return (distance - constant(s2, distance.radicand)).sign() <= 0;
}
// Conditional traffic-cone query: the apex and entire tangent ball have already separated.
bool point_traffic_clear(const RationalPoint &z, const Cone &c, const Ratio &s2,
                         IceCreamQueryTrace &trace) {
    auto axial = vector_dot(z, c.axis) / c.h2;
    auto w = vector_subtract(z, vector_scale(c.axis, axial));
    auto w2 = vector_dot(w, w);
    if (!w2.numerator.sign()) {
        ++trace.axis_point_cases;
        if (axial.numerator.sign() > 0 && axial < Q("1")) {
            auto distance = vector_dot(z, z) - axial * axial * c.k;
            if (!(s2 < distance))
                return false;
        }
        return true;
    }
    auto base = vector_scale(c.axis, c.k / c.h2);
    auto rad = c.r2 / w2;
    for (int sign : {-1, 1}) {
        ++trace.point_generators;
        P g = plus(lift(base, rad), scale(lift(w, rad), N({}, Q(sign > 0 ? "1" : "-1"), rad)));
        auto zg = dot(lift(z, rad), g), parameter = zg / constant(c.k, rad);
        if (unit_interval(parameter, true)) {
            auto distance = constant(vector_dot(z, z), rad) - zg * zg / constant(c.k, rad);
            if (close_enough(distance, s2))
                return false;
        }
    }
    return true;
}
bool edge_traffic_clear(const RationalPoint &a, const RationalPoint &b, const Cone &c,
                        const Ratio &s2, IceCreamQueryTrace &trace) {
    if (!point_traffic_clear(a, c, s2, trace) || !point_traffic_clear(b, c, s2, trace))
        return false;
    auto e = vector_subtract(b, a);
    auto ee = vector_dot(e, e);
    if (!ee.numerator.sign())
        return true;
    auto crossings = roots(c.form(e), Q("2") * c.bilinear(a, e), c.form(a));
    if (crossings.all) {
        auto aa = vector_dot(a, c.axis), bb = vector_dot(b, c.axis);
        if (std::max(aa, bb).numerator.sign() > 0 && std::min(aa, bb) < c.k)
            return false;
    }
    for (const auto &t : crossings.values) {
        ++trace.edge_crossing_roots;
        if (unit_interval(t, false) &&
            c.axial(plus(lift(a, t.radicand), scale(lift(e, t.radicand), t))))
            return false;
    }
    auto normal =
        vector_subtract(vector_scale(e, c.k), vector_scale(c.axis, vector_dot(c.axis, e)));
    RationalPoint first;
    for (int axis = 0; axis < 3; ++axis) {
        RationalPoint basis;
        basis[axis] = Q("1");
        first = cross(normal, basis);
        if (first != RationalPoint{})
            break;
    }
    if (first == RationalPoint{})
        throw std::runtime_error("nondegenerate cone has no normal section for a nonzero edge");
    auto second = cross(normal, first);
    auto aa = c.form(first), bb = Q("2") * c.bilinear(first, second), cc = c.form(second);
    auto slopes = roots(aa, bb, cc);
    if (slopes.all)
        throw std::runtime_error("a nondegenerate cone cannot contain a plane");
    std::vector<P> generators;
    for (const auto &t : slopes.values)
        generators.push_back(plus(scale(lift(first, t.radicand), t), lift(second, t.radicand)));
    if (!aa.numerator.sign())
        generators.push_back(lift(first, {})); // Projective root at infinity.
    for (auto direction : generators) {
        ++trace.edge_stationary_generators;
        const auto rad = direction[0].radicand;
        auto axis = lift(c.axis, rad), al = lift(a, rad), el = lift(e, rad);
        auto dz = dot(direction, axis);
        if (!dz.sign())
            throw std::runtime_error("nonzero cone generator cannot have zero axial component");
        auto g = scale(direction, constant(c.k, rad) / dz);
        auto eg = dot(el, g), ag = dot(al, g), ae = constant(vector_dot(a, e), rad);
        auto det = constant(ee * c.k, rad) - eg * eg;
        if (!det.sign()) {
            ++trace.parallel_generator_cases;
            auto start = ag / constant(c.k, rad), end = start + eg / constant(c.k, rad);
            auto low = (start - end).sign() < 0 ? start : end,
                 high = (start - end).sign() < 0 ? end : start;
            if (high.sign() > 0 && (constant(Q("1"), rad) - low).sign() > 0) {
                auto distance = constant(vector_dot(a, a), rad) - ag * ag / constant(c.k, rad);
                if (close_enough(distance, s2))
                    return false;
            }
            continue;
        }
        // Minimize |a+t e-s g|² on the two supporting lines, then clip both parameters.
        auto t = (eg * ag - constant(c.k, rad) * ae) / det,
             s = (constant(ee, rad) * ag - eg * ae) / det;
        if (unit_interval(t, false) && unit_interval(s, true)) {
            auto delta = minus(plus(al, scale(el, t)), scale(g, s));
            if (close_enough(dot(delta, delta), s2))
                return false;
        }
    }
    return true;
}
bool traffic_clear(const Feature &feature, const IceCreamGeometry &geometry, const Cone &c,
                   const Ratio &s2, IceCreamQueryTrace &trace) {
    std::vector<RationalPoint> v;
    for (const auto &p : feature.vertices)
        v.push_back(vector_subtract(p, geometry.apex));
    if (v.size() == 1)
        return point_traffic_clear(v[0], c, s2, trace);
    if (!edge_traffic_clear(v[0], v[1], c, s2, trace))
        return false;
    if (v.size() == 2)
        return true;
    if (!edge_traffic_clear(v[1], v[2], c, s2, trace) ||
        !edge_traffic_clear(v[2], v[0], c, s2, trace))
        return false;
    if (cross(vector_subtract(v[1], v[0]), vector_subtract(v[2], v[0])) == RationalPoint{})
        return true;
    ++trace.facet_axis_tests;
    return feature_distance_squared(feature, {{geometry.apex, geometry.base_center}})
               .squared.numerator.sign() > 0;
}
} // namespace
bool separated_from_ice_cream(const Feature &f, const IceCreamGeometry &input, const Ratio &s2,
                              IceCreamQueryTrace *output) {
    auto g = ice_cream_geometry(input.apex, input.ball_center, input.ball_radius_squared);
    IceCreamQueryTrace local;
    auto &trace = output ? *output : local;
    trace = {};
    if (f.vertices.empty() || f.vertices.size() > 3)
        throw std::runtime_error("ice-cream query expects point, edge or facet");
    if (s2.numerator.sign() < 0)
        throw std::runtime_error("negative squared separation threshold");
    if (g.kind == IceCreamKind::Ball) {
        trace.terminal = "ball-degeneracy";
        return separated_from_ball(f, {g.ball_center, {g.ball_radius_squared, s2}});
    }
    if (g.kind == IceCreamKind::Segment) {
        trace.terminal = "segment-degeneracy";
        return separated_from_capsule(f, g.apex, g.ball_center, {s2, {}});
    }
    if (!separated_from_ball(f, {g.apex, {s2, {}}})) {
        trace.terminal = "apex";
        return false;
    }
    if (!separated_from_ball(f, {g.ball_center, {g.ball_radius_squared, s2}})) {
        trace.terminal = "tangent-ball";
        return false;
    }
    Cone c{vector_subtract(g.ball_center, g.apex), g.center_distance_squared, g.base_radius_squared,
           g.center_distance_squared - g.ball_radius_squared};
    if (c.k.numerator.sign() <= 0)
        throw std::runtime_error("invalid nondegenerate ice-cream geometry");
    if (!traffic_clear(f, g, c, s2, trace)) {
        trace.terminal = "traffic-cone-boundary";
        return false;
    }
    auto p = vector_subtract(f.vertices[0], g.apex);
    auto axial = vector_dot(p, c.axis);
    if (axial.numerator.sign() > 0 && axial < c.k && c.form(p).numerator.sign() < 0) {
        trace.terminal = "cone-interior";
        return false;
    }
    trace.terminal = "separated";
    return true;
}
} // namespace paper_sss
