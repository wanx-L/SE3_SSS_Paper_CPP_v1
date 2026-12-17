#include "paper_sss/collision_geometry.hpp"
#include "paper_sss/detail/algebraic_filter.hpp"
#include <stdexcept>
namespace paper_sss {
namespace {
Ratio Q(const char *s) {
    return Ratio(ExactDecimal::parse(s));
}
int sign(const Ratio &r) {
    return r.numerator.sign();
}
void compatible(const QuadraticNumber &x, const QuadraticNumber &y) {
    if (!(x.radicand == y.radicand))
        throw std::runtime_error("incompatible quadratic fields");
}
void validate(const Feature &f) {
    if (f.vertices.empty() || f.vertices.size() > 3)
        throw std::runtime_error("feature must be a point, segment or triangle");
}
DistanceWitness pair(const RationalPoint &a, const RationalPoint &b, const char *branch) {
    return {squared_distance(a, b), a, b, branch};
}
void improve(DistanceWitness &best, const DistanceWitness &candidate) {
    if (candidate.squared < best.squared)
        best = candidate;
}
DistanceWitness point_segment(const RationalPoint &p, const RationalPoint &a,
                              const RationalPoint &b) {
    auto u = vector_subtract(b, a), w = vector_subtract(p, a);
    auto length = vector_dot(u, u);
    if (!sign(length))
        return pair(p, a, "point/degenerate-segment");
    auto numerator = vector_dot(w, u);
    if (sign(numerator) <= 0)
        return pair(p, a, "point/segment-end");
    if (!(numerator < length))
        return pair(p, b, "point/segment-end");
    return pair(p, vector_add(a, vector_scale(u, numerator / length)), "point/segment-interior");
}
bool barycentric_inside(const RationalPoint &p, const RationalPoint &a, const RationalPoint &b,
                        const RationalPoint &c) {
    auto u = vector_subtract(b, a), v = vector_subtract(c, a), w = vector_subtract(p, a);
    auto uu = vector_dot(u, u), uv = vector_dot(u, v), vv = vector_dot(v, v), wu = vector_dot(w, u),
         wv = vector_dot(w, v), det = uu * vv - uv * uv;
    if (!sign(det))
        return false;
    auto x = (wu * vv - wv * uv) / det, y = (wv * uu - wu * uv) / det;
    return sign(x) >= 0 && sign(y) >= 0 && !(Q("1") < x + y);
}
DistanceWitness point_triangle(const RationalPoint &p, const Feature &t) {
    const auto &a = t.vertices[0];
    const auto &b = t.vertices[1];
    const auto &c = t.vertices[2];
    auto best = point_segment(p, a, b);
    improve(best, point_segment(p, b, c));
    improve(best, point_segment(p, c, a));
    auto u = vector_subtract(b, a), v = vector_subtract(c, a), w = vector_subtract(p, a);
    auto uu = vector_dot(u, u), uv = vector_dot(u, v), vv = vector_dot(v, v), wu = vector_dot(w, u),
         wv = vector_dot(w, v), det = uu * vv - uv * uv;
    if (sign(det)) {
        auto x = (wu * vv - wv * uv) / det, y = (wv * uu - wu * uv) / det;
        if (sign(x) >= 0 && sign(y) >= 0 && !(Q("1") < x + y))
            improve(best, pair(p, vector_add(a, vector_add(vector_scale(u, x), vector_scale(v, y))),
                               "point/facet-interior"));
    }
    return best;
}
DistanceWitness point_feature(const RationalPoint &p, const Feature &f) {
    if (f.vertices.size() == 1)
        return pair(p, f.vertices[0], "point/point");
    if (f.vertices.size() == 2)
        return point_segment(p, f.vertices[0], f.vertices[1]);
    return point_triangle(p, f);
}
DistanceWitness segments(const RationalPoint &a, const RationalPoint &b, const RationalPoint &c,
                         const RationalPoint &d) {
    auto best = point_segment(a, c, d);
    improve(best, point_segment(b, c, d));
    auto x = point_segment(c, a, b);
    std::swap(x.first, x.second);
    improve(best, x);
    x = point_segment(d, a, b);
    std::swap(x.first, x.second);
    improve(best, x);
    auto u = vector_subtract(b, a), v = vector_subtract(d, c), w = vector_subtract(a, c);
    auto aa = vector_dot(u, u), bb = vector_dot(u, v), cc = vector_dot(v, v), dd = vector_dot(u, w),
         ee = vector_dot(v, w), det = aa * cc - bb * bb;
    if (sign(det)) {
        auto t = (bb * ee - cc * dd) / det, s = (aa * ee - bb * dd) / det;
        if (sign(t) >= 0 && sign(s) >= 0 && !(Q("1") < t) && !(Q("1") < s))
            improve(best, pair(vector_add(a, vector_scale(u, t)), vector_add(c, vector_scale(v, s)),
                               "edge/edge-interior"));
    }
    return best;
}
std::vector<std::pair<RationalPoint, RationalPoint>> edges(const Feature &f) {
    if (f.vertices.size() == 1)
        return {};
    if (f.vertices.size() == 2)
        return {{f.vertices[0], f.vertices[1]}};
    return {{f.vertices[0], f.vertices[1]},
            {f.vertices[1], f.vertices[2]},
            {f.vertices[2], f.vertices[0]}};
}
void crossing(DistanceWitness &best, const RationalPoint &a, const RationalPoint &b,
              const Feature &t) {
    auto u = vector_subtract(t.vertices[1], t.vertices[0]),
         v = vector_subtract(t.vertices[2], t.vertices[0]);
    RationalPoint n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                    u[0] * v[1] - u[1] * v[0]};
    auto direction = vector_subtract(b, a);
    auto denominator = vector_dot(n, direction);
    if (!sign(denominator))
        return;
    auto parameter = vector_dot(n, vector_subtract(t.vertices[0], a)) / denominator;
    if (sign(parameter) < 0 || Q("1") < parameter)
        return;
    auto p = vector_add(a, vector_scale(direction, parameter));
    if (barycentric_inside(p, t.vertices[0], t.vertices[1], t.vertices[2]))
        improve(best, pair(p, p, "edge/facet-crossing"));
}
} // namespace
QuadraticNumber::QuadraticNumber(Ratio rational, Ratio coefficient, Ratio root)
    : a(std::move(rational)), b(std::move(coefficient)), radicand(std::move(root)) {
    if (paper_sss::sign(radicand) < 0)
        throw std::runtime_error("negative quadratic radicand");
    if (!paper_sss::sign(radicand))
        b = {};
}
int QuadraticNumber::sign() const {
    int sa = paper_sss::sign(a), sb = paper_sss::sign(b);
    if (!sb || !paper_sss::sign(radicand))
        return sa;
    if (!sa)
        return sb;
    if (sa == sb)
        return sa;
    if (auto filtered = detail::quadratic_filtered_sign(a, b, radicand))
        return *filtered;
    int magnitude = paper_sss::sign(a * a - b * b * radicand);
    return magnitude == 0 ? 0 : magnitude > 0 ? sa : sb;
}
QuadraticNumber operator+(const QuadraticNumber &x, const QuadraticNumber &y) {
    compatible(x, y);
    return {x.a + y.a, x.b + y.b, x.radicand};
}
QuadraticNumber operator-(const QuadraticNumber &x, const QuadraticNumber &y) {
    compatible(x, y);
    return {x.a - y.a, x.b - y.b, x.radicand};
}
QuadraticNumber operator*(const QuadraticNumber &x, const QuadraticNumber &y) {
    compatible(x, y);
    return {x.a * y.a + x.b * y.b * x.radicand, x.a * y.b + x.b * y.a, x.radicand};
}
QuadraticNumber operator/(const QuadraticNumber &x, const QuadraticNumber &y) {
    compatible(x, y);
    if (!y.sign())
        throw std::runtime_error("division by zero quadratic number");
    auto norm = y.a * y.a - y.b * y.b * y.radicand;
    if (!paper_sss::sign(
            norm)) { // Square radicand: y has zero conjugate but positive embedding is nonzero, so y=2a.
        auto denominator = y.a * Q("2");
        return {x.a / denominator, x.b / denominator, x.radicand};
    }
    return {(x.a * y.a - x.b * y.b * x.radicand) / norm, (x.b * y.a - x.a * y.b) / norm,
            x.radicand};
}
RationalPoint vector_add(const RationalPoint &a, const RationalPoint &b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
RationalPoint vector_subtract(const RationalPoint &a, const RationalPoint &b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
RationalPoint vector_scale(const RationalPoint &a, const Ratio &s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}
Ratio vector_dot(const RationalPoint &a, const RationalPoint &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
DistanceWitness feature_distance_squared(const Feature &a, const Feature &b) {
    validate(a);
    validate(b);
    auto best = point_feature(a.vertices[0], b);
    for (const auto &p : a.vertices)
        improve(best, point_feature(p, b));
    for (const auto &p : b.vertices) {
        auto candidate = point_feature(p, a);
        std::swap(candidate.first, candidate.second);
        improve(best, candidate);
    }
    auto ae = edges(a), be = edges(b);
    for (const auto &x : ae)
        for (const auto &y : be)
            improve(best, segments(x.first, x.second, y.first, y.second));
    if (b.vertices.size() == 3)
        for (const auto &x : ae)
            crossing(best, x.first, x.second, b);
    if (a.vertices.size() == 3)
        for (const auto &x : be)
            crossing(best, x.first, x.second, a);
    return best;
}
int compare_squared_to_radius(const Ratio &distance, const ExactRadius &r) {
    if (sign(distance) < 0 || sign(r.first_squared) < 0 || sign(r.second_squared) < 0)
        throw std::runtime_error("negative squared distance or radius");
    auto delta = distance - r.first_squared - r.second_squared,
         product = r.first_squared * r.second_squared;
    if (sign(delta) < 0)
        return -1;
    if (!sign(delta))
        return sign(product) ? -1 : 0;
    return sign(delta * delta - product * Q("4"));
}
bool separated_from_ball(const Feature &f, const ExactBall &ball) {
    for (const auto &p : f.vertices)
        if (compare_squared_to_radius(squared_distance(p, ball.center), ball.radius) <= 0)
            return false;
    return compare_squared_to_radius(feature_distance_squared(f, {{ball.center}}).squared,
                                     ball.radius) > 0;
}
bool separated_from_capsule(const Feature &f, const RationalPoint &a, const RationalPoint &b,
                            const ExactRadius &r) {
    return compare_squared_to_radius(feature_distance_squared(f, {{a, b}}).squared, r) > 0;
}
IceCreamGeometry ice_cream_geometry(const RationalPoint &v, const RationalPoint &o,
                                    const Ratio &r2) {
    if (sign(r2) < 0)
        throw std::runtime_error("negative ice-cream ball radius squared");
    IceCreamGeometry out;
    out.apex = v;
    out.ball_center = o;
    out.ball_radius_squared = r2;
    auto h2 = squared_distance(v, o);
    out.center_distance_squared = h2;
    if (!(r2 < h2)) {
        out.base_center = o;
        return out;
    }
    out.kind = sign(r2) ? IceCreamKind::TangentConeAndBall : IceCreamKind::Segment;
    auto fraction = (h2 - r2) / h2;
    out.base_center = vector_add(v, vector_scale(vector_subtract(o, v), fraction));
    out.base_radius_squared = r2 * fraction;
    return out;
}
} // namespace paper_sss
