#include "paper_sss/footprint.hpp"
#include "paper_sss/detail/query_profile.hpp"
#include <algorithm>
#include <sstream>
#include <stdexcept>
namespace paper_sss {
namespace {
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
Ratio Q(const char *s) {
    return Ratio(D(s));
}
void positive_leg(const ExactDecimal &x) {
    if (x.sign() <= 0)
        throw std::runtime_error("footprint requires robot leg > 0");
}
RationalPoint plus(const RationalPoint &a, const RationalPoint &b) {
    RationalPoint out;
    for (int i = 0; i < 3; ++i)
        out[i] = a[i] + b[i];
    return out;
}
Ratio dot(const RationalPoint &a, const RationalPoint &b) {
    Ratio out;
    for (int i = 0; i < 3; ++i)
        out = out + a[i] * b[i];
    return out;
}
DecimalInterval bounds(const Ratio &x, unsigned p) {
    auto b = decimal_quotient_bounds(x.numerator, x.denominator, p);
    return {b.first, b.second};
}
DecimalInterval add(DecimalInterval a, DecimalInterval b) {
    return {a.lo + b.lo, a.hi + b.hi};
}
std::string fraction(const Ratio &x) {
    return "{\"numerator\":\"" + x.numerator.str() + "\",\"denominator\":\"" + x.denominator.str() +
           "\"}";
}
std::string point(const RationalPoint &p) {
    std::string s = "[";
    for (int k = 0; k < 3; ++k) {
        if (k)
            s += ',';
        s += fraction(p[k]);
    }
    return s + "]";
}
std::string interval(DecimalInterval b) {
    return "[" + b.lo.str() + "," + b.hi.str() + "]";
}
} // namespace
RationalPoint rational_point(const Vec3 &p) {
    return {Ratio(p[0]), Ratio(p[1]), Ratio(p[2])};
}
Ratio squared_distance(const RationalPoint &a, const RationalPoint &b) {
    Ratio out;
    for (int k = 0; k < 3; ++k) {
        auto delta = a[k] - b[k];
        out = out + delta * delta;
    }
    return out;
}
std::array<RationalPoint, 3>
exact_robot_triangle(const Vec3 &t, const std::array<ExactDecimal, 4> &q, const ExactDecimal &leg) {
    positive_leg(leg);
    auto matrix = exact_rotation_matrix(q);
    auto origin = rational_point(t);
    std::array<RationalPoint, 3> out{origin, origin, origin};
    for (int k = 0; k < 3; ++k) {
        out[1][k] = origin[k] + Ratio(leg) * matrix[k][0];
        out[2][k] = origin[k] + Ratio(leg) * matrix[k][1];
    }
    return out;
}
// Paper 4.2.1: eight corners, two centroids, one maximum squared radius.
RotationFootprint rotation_footprint(const TemplateNode &node, const ExactDecimal &leg) {
    positive_leg(leg);
    RotationFootprint out;
    if (node.chart == -1) {
        if (node.parent != no_node || !node.box.lo.empty() || !node.box.hi.empty())
            throw std::runtime_error("malformed rotation total root");
        out.whole_rotation_space = true;
        out.shared_radius_squared = Ratio(leg * leg);
        return out;
    }
    if (node.chart < 0 || node.chart > 3 || node.box.lo.size() != 4 || node.box.hi.size() != 4)
        throw std::runtime_error("expected rotational template box");
    for (int k = 0; k < 4; ++k) {
        if (k == node.chart) {
            if (node.box.lo[k] != D("-1") || node.box.hi[k] != D("-1"))
                throw std::runtime_error("chart fixed coordinate must be -1");
        } else if (node.box.lo[k] < D("-1") || D("1") < node.box.hi[k] ||
                   node.box.hi[k] < node.box.lo[k])
            throw std::runtime_error("invalid rotational box interval");
    }
    for (unsigned code = 0; code < 8; ++code) {
        std::array<ExactDecimal, 4> q;
        unsigned bit = 0;
        for (int k = 0; k < 4; ++k)
            q[k] = k == node.chart ? D("-1")
                                   : (code & (1u << bit++) ? node.box.hi[k] : node.box.lo[k]);
        auto robot = exact_robot_triangle({}, q, leg);
        for (int j = 0; j < 2; ++j) {
            out.clusters[j][code] = robot[j + 1];
            for (int k = 0; k < 3; ++k)
                out.means[j][k] = out.means[j][k] + robot[j + 1][k] * Q("0.125");
        }
    }
    for (int j = 0; j < 2; ++j)
        for (const auto &p : out.clusters[j]) {
            auto distance = squared_distance(p, out.means[j]);
            if (out.shared_radius_squared < distance)
                out.shared_radius_squared = std::move(distance);
        }
    return out;
}
DecimalInterval sqrt_ratio_bounds(const Ratio &x, unsigned p) {
    if (x.numerator.sign() < 0)
        throw std::runtime_error("negative square root radicand");
    if (p > 128)
        throw std::runtime_error("footprint precision exceeds 128 decimal places");
    // floor(sqrt(x)*10^p) = isqrt(floor(x*10^(2p))). Decimal long square root.
    auto floor = decimal_quotient_bounds(x.numerator, x.denominator, 2 * p).first;
    auto integer = floor * ExactDecimal::parse("1e" + std::to_string(2 * p));
    auto digits = integer.str();
    auto e = digits.find('e');
    if (e != std::string::npos) {
        int exponent = std::stoi(digits.substr(e + 1));
        if (exponent < 0)
            throw std::runtime_error("internal noninteger square root scale");
        digits = digits.substr(0, e) + std::string(std::size_t(exponent), '0');
    }
    if (digits.size() % 2)
        digits = "0" + digits;
    ExactDecimal root, remainder;
    for (std::size_t i = 0; i < digits.size(); i += 2) {
        remainder = remainder * D("100") + ExactDecimal::parse(digits.substr(i, 2));
        unsigned next = 9;
        while (next && remainder < (root * D("20") + ExactDecimal::parse(std::to_string(next))) *
                                       ExactDecimal::parse(std::to_string(next)))
            --next;
        auto digit = ExactDecimal::parse(std::to_string(next));
        remainder = remainder - (root * D("20") + digit) * digit;
        root = root * D("10") + digit;
    }
    auto unit = ExactDecimal::parse("1e-" + std::to_string(p)), lo = root * unit;
    auto hi = Ratio(lo * lo) == x ? lo : lo + unit;
    return {lo, hi};
}
DecimalInterval radius_bounds(const ExactRadius &r, unsigned p) {
    return add(sqrt_ratio_bounds(r.first_squared, p), sqrt_ratio_bounds(r.second_squared, p));
}
FootprintBuilder::FootprintBuilder(const ProductTree &tree, ExactDecimal leg)
    : tree_(tree), leg_(std::move(leg)) {
    positive_leg(leg_);
}
// Theorem 4.2.1: Ball(Bt) Minkowski-summed with the rotational hull.
ApproximateFootprint FootprintBuilder::build(NodeId id) {
    detail::QueryTimer timer(detail::QueryPhase::FootprintBuild);
    const auto &node = tree_.node(id);
    const auto &t = tree_.translations().node(node.t);
    auto entry = rotation_cache_.find(node.r);
    if (entry == rotation_cache_.end()) {
        auto value = rotation_footprint(tree_.rotations().node(node.r), leg_);
        if (rotation_cache_.size() >= rotation_cache_limit) {
            auto old = rotation_order_.back();
            rotation_order_.pop_back();
            rotation_positions_.erase(old);
            rotation_cache_.erase(old);
        }
        entry = rotation_cache_.emplace(node.r, std::move(value)).first;
        rotation_order_.push_front(node.r);
        rotation_positions_[node.r] = rotation_order_.begin();
    } else
        rotation_order_.splice(rotation_order_.begin(), rotation_order_,
                               rotation_positions_.at(node.r));
    ApproximateFootprint out;
    out.product_node = id;
    out.translation_node = node.t;
    out.rotation_node = node.r;
    out.robot_leg = leg_;
    out.rotation = entry->second;
    ExactDecimal r2;
    for (int k = 0; k < 3; ++k) {
        out.translation_center[k] = Ratio((t.box.lo[k] + t.box.hi[k]) * D("0.5"));
        auto half = (t.box.hi[k] - t.box.lo[k]) * D("0.5");
        r2 = r2 + half * half;
    }
    out.translation_radius_squared = Ratio(r2);
    for (int j = 0; j < 2; ++j)
        out.hull_balls[j] = {plus(out.translation_center, out.rotation.means[j]),
                             {out.rotation.shared_radius_squared, out.translation_radius_squared}};
    out.hull_balls[2] = {out.translation_center, {Q("0"), out.translation_radius_squared}};
    out.single_ball =
        out.rotation.means[0] == RationalPoint{} && out.rotation.means[1] == RationalPoint{};
    // Ball(O,rT) is contained in Ball(mA,d+rT) iff |mA| <= d; exact squared test.
    out.origin_ball_redundant =
        !(out.rotation.shared_radius_squared < squared_distance(out.rotation.means[0], {})) ||
        !(out.rotation.shared_radius_squared < squared_distance(out.rotation.means[1], {}));
    return out;
}
ReducedFootprint FootprintBuilder::build_reduced(NodeId id) {
    std::vector<NodeId> path;
    for (auto current = id; current != no_node; current = tree_.node(current).parent)
        path.push_back(current);
    ReducedFootprint out;
    for (auto i = path.rbegin(); i != path.rend(); ++i)
        out.ancestor_hulls.push_back(build(*i));
    return out;
}
DecimalInterval footprint_support_bounds(const ApproximateFootprint &f, const Vec3 &direction,
                                         unsigned p) {
    auto v = rational_point(direction);
    auto norm2 = dot(v, v);
    DecimalInterval result;
    bool first = true;
    for (const auto &ball : f.hull_balls) {
        auto b =
            add(bounds(dot(ball.center, v), p),
                radius_bounds(
                    {ball.radius.first_squared * norm2, ball.radius.second_squared * norm2}, p));
        if (first) {
            result = b;
            first = false;
        } else {
            result.lo = std::max(result.lo, b.lo);
            result.hi = std::max(result.hi, b.hi);
        }
    }
    return result;
}
std::string footprint_report(const ApproximateFootprint &f) {
    std::ostringstream s;
    s << "{\"method\":\"paper_4.2.1_convex_hull_of_three_balls\",\"raw_hulls_nested_assumed\":"
         "false,\"planner_available\":false,\"collision_available\":false,\"product_node\":"
      << f.product_node << ",\"translation_node\":" << f.translation_node
      << ",\"rotation_node\":" << f.rotation_node << ",\"robot_leg_exact\":\"" << f.robot_leg.str()
      << "\",\"whole_rotation_space\":" << (f.rotation.whole_rotation_space ? "true" : "false")
      << ",\"single_ball\":" << (f.single_ball ? "true" : "false")
      << ",\"origin_ball_redundant\":" << (f.origin_ball_redundant ? "true" : "false")
      << ",\"translation_radius_squared\":" << fraction(f.translation_radius_squared)
      << ",\"shared_rotation_radius_squared\":" << fraction(f.rotation.shared_radius_squared)
      << ",\"hull_balls\":[";
    for (int j = 0; j < 3; ++j) {
        if (j)
            s << ',';
        const auto &b = f.hull_balls[j];
        s << "{\"center\":" << point(b.center)
          << ",\"radius\":{\"kind\":\"sum_of_two_square_roots\",\"first_squared\":"
          << fraction(b.radius.first_squared)
          << ",\"second_squared\":" << fraction(b.radius.second_squared)
          << "},\"radius_bounds_32\":" << interval(radius_bounds(b.radius)) << '}';
    }
    s << "],\"clusters\":[";
    if (!f.rotation.whole_rotation_space)
        for (int j = 0; j < 2; ++j) {
            if (j)
                s << ',';
            s << '[';
            for (int i = 0; i < 8; ++i) {
                if (i)
                    s << ',';
                s << point(f.rotation.clusters[j][i]);
            }
            s << ']';
        }
    s << "]}";
    return s.str();
}
} // namespace paper_sss
