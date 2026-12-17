#include "paper_sss/subdivision.hpp"
#include <algorithm>
#include <set>
#include <stdexcept>
namespace paper_sss {
namespace {
ExactDecimal D(const char *x) {
    return ExactDecimal::parse(x);
}
ExactDecimal absd(const ExactDecimal &x) {
    return x.sign() < 0 ? -x : x;
}
void direction(Direction d, int dim) {
    if (d.axis < 0 || d.axis >= dim || (d.sign != -1 && d.sign != 1))
        throw std::runtime_error("invalid subdivision direction");
}
bool contains(const DecimalBox &a, const DecimalBox &b) {
    for (std::size_t i = 0; i < a.lo.size(); ++i)
        if (b.lo[i] < a.lo[i] || a.hi[i] < b.hi[i])
            return false;
    return true;
}
bool same(const DecimalBox &a, const DecimalBox &b) {
    return a.lo == b.lo && a.hi == b.hi;
}
bool positive_overlap(const ExactDecimal &a, const ExactDecimal &b, const ExactDecimal &c,
                      const ExactDecimal &d) {
    return std::max(a, c) < std::min(b, d);
}
} // namespace
Ratio::Ratio(ExactDecimal n, ExactDecimal d) : numerator(std::move(n)), denominator(std::move(d)) {
    if (denominator.zero())
        throw std::runtime_error("zero exact ratio denominator");
    if (denominator.sign() < 0) {
        numerator = -numerator;
        denominator = -denominator;
    }
    if (numerator.zero())
        denominator = D("1");
    else {
        auto reduced = reduce_decimal_fraction(numerator, denominator);
        numerator = std::move(reduced.first);
        denominator = std::move(reduced.second);
    }
}
Ratio operator+(const Ratio &a, const Ratio &b) {
    return {a.numerator * b.denominator + b.numerator * a.denominator,
            a.denominator * b.denominator};
}
Ratio operator-(const Ratio &a, const Ratio &b) {
    return {a.numerator * b.denominator - b.numerator * a.denominator,
            a.denominator * b.denominator};
}
Ratio operator*(const Ratio &a, const Ratio &b) {
    return {a.numerator * b.numerator, a.denominator * b.denominator};
}
Ratio operator/(const Ratio &a, const Ratio &b) {
    return {a.numerator * b.denominator, a.denominator * b.numerator};
}
bool operator<(const Ratio &a, const Ratio &b) {
    return a.numerator * b.denominator < b.numerator * a.denominator;
}
bool operator==(const Ratio &a, const Ratio &b) {
    return a.numerator * b.denominator == b.numerator * a.denominator;
}
std::vector<AtlasPoint> exact_atlas(const std::array<ExactDecimal, 4> &q) {
    ExactDecimal maximum;
    for (const auto &x : q)
        maximum = std::max(maximum, absd(x));
    if (maximum.zero())
        throw std::runtime_error("zero quaternion");
    std::vector<AtlasPoint> out;
    for (int c = 0; c < 4; ++c)
        if (absd(q[c]) == maximum) {
            AtlasPoint p;
            p.chart = c;
            for (int j = 0; j < 4; ++j)
                p.coordinates[j] = Ratio(-q[j], q[c]);
            out.push_back(std::move(p));
        }
    return out;
}
std::array<std::array<Ratio, 3>, 3> exact_rotation_matrix(const std::array<ExactDecimal, 4> &q) {
    auto n = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (n.zero())
        throw std::runtime_error("zero quaternion");
    const auto &w = q[0];
    const auto &x = q[1];
    const auto &y = q[2];
    const auto &z = q[3];
    auto two = D("2");
    return {{{Ratio(w * w + x * x - y * y - z * z, n), Ratio(two * (x * y - w * z), n),
              Ratio(two * (x * z + w * y), n)},
             {Ratio(two * (x * y + w * z), n), Ratio(w * w - x * x + y * y - z * z, n),
              Ratio(two * (y * z - w * x), n)},
             {Ratio(two * (x * z - w * y), n), Ratio(two * (y * z + w * x), n),
              Ratio(w * w - x * x - y * y + z * z, n)}}};
}
TemplateTree::TemplateTree(const std::array<Vec3, 2> &domain) : rotational_(false) {
    DecimalBox box;
    for (int i = 0; i < 3; ++i) {
        if (!(domain[0][i] < domain[1][i]))
            throw std::runtime_error("nonpositive domain extent");
        box.lo.push_back(domain[0][i]);
        box.hi.push_back(domain[1][i]);
    }
    nodes_.push_back({0, no_node, -2, 0, 0, box, {}});
}
TemplateTree::TemplateTree() : rotational_(true) {
    nodes_.push_back({0, no_node, -1, 0, 0, {}, {}});
}
const detail::ChildRange &TemplateTree::split(NodeId id) {
    auto &n = nodes_.at(id);
    if (!n.leaf())
        return n.children;
    const auto lo = n.box.lo, hi = n.box.hi;
    const int chart = n.chart;
    const unsigned level = n.level;
    const auto first_child = nodes_.size();
    if (rotational_ && id == 0) {
        for (int c = 0; c < 4; ++c) {
            DecimalBox b;
            b.lo.assign(4, D("-1"));
            b.hi.assign(4, D("1"));
            b.hi[c] = D("-1");
            auto i = nodes_.size();
            nodes_.push_back({i, id, c, 0, unsigned(c), b, {}});
            chart_roots_[c] = i;
        }
    } else {
        for (unsigned code = 0; code < 8; ++code) {
            DecimalBox b{lo, hi};
            unsigned bit = 0;
            for (std::size_t axis = 0; axis < lo.size(); ++axis) {
                if (int(axis) == chart)
                    continue;
                auto mid = (lo[axis] + hi[axis]) * D("0.5");
                if (code & (1u << bit))
                    b.lo[axis] = mid;
                else
                    b.hi[axis] = mid;
                ++bit;
            }
            auto i = nodes_.size();
            nodes_.push_back({i, id, chart, level + 1, code, b, {}});
        }
    }
    nodes_[id].children.assign(first_child, unsigned(nodes_.size() - first_child));
    if (rotational_ && id == 0) {
        level_nodes_[0] = 4;
        level_leaves_[0] = 4;
    } else {
        if (level_nodes_.size() <= level + 1) {
            level_nodes_.resize(level + 2);
            level_leaves_.resize(level + 2);
        }
        --level_leaves_[level];
        level_nodes_[level + 1] += 8;
        level_leaves_[level + 1] += 8;
    }
    ++generation_;
    return nodes_[id].children;
}
ExactDecimal TemplateTree::width(NodeId id) const {
    const auto &n = node(id);
    if (rotational_ && id == 0)
        return D("2");
    ExactDecimal w;
    bool first = true;
    for (std::size_t i = 0; i < n.box.lo.size(); ++i)
        if (int(i) != n.chart) {
            auto v = n.box.hi[i] - n.box.lo[i];
            if (first || v < w)
                w = v;
            first = false;
        }
    return w;
}
std::optional<std::pair<int, DecimalBox>> TemplateTree::cousin_address(NodeId id,
                                                                       Direction d) const {
    const auto &n = node(id);
    direction(d, rotational_ ? 4 : 3);
    if (n.chart == -1 || d.axis == n.chart)
        return {};
    auto b = n.box;
    auto delta = (b.hi[d.axis] - b.lo[d.axis]) * D(d.sign > 0 ? "1" : "-1");
    b.lo[d.axis] = b.lo[d.axis] + delta;
    b.hi[d.axis] = b.hi[d.axis] + delta;
    if (!rotational_) {
        if (!contains(node(0).box, b))
            return {};
        return std::make_pair(-2, b);
    }
    if (!(b.lo[d.axis] < D("-1")) && !(D("1") < b.hi[d.axis]))
        return std::make_pair(n.chart, b);
    const auto scale = D(d.sign > 0 ? "-1" : "1");
    b = n.box;
    const auto w = width(id);
    for (int k = 0; k < 4; ++k) {
        if (k == d.axis) {
            b.lo[k] = b.hi[k] = D("-1");
        } else if (k == n.chart) {
            b.lo[k] = d.sign > 0 ? D("1") - w : D("-1");
            b.hi[k] = d.sign > 0 ? D("1") : D("-1") + w;
        } else {
            auto a = n.box.lo[k] * scale, c = n.box.hi[k] * scale;
            b.lo[k] = std::min(a, c);
            b.hi[k] = std::max(a, c);
        }
    }
    return std::make_pair(d.axis, b);
}
NodeId TemplateTree::exact_node(int chart, const DecimalBox &target, unsigned level) const {
    NodeId id = rotational_ ? chart_roots_.at(std::size_t(chart)) : 0;
    if (id == no_node)
        return no_node;
    while (node(id).level < level) {
        NodeId next = no_node;
        for (auto child : node(id).children)
            if (contains(node(child).box, target)) {
                next = child;
                break;
            }
        if (next == no_node)
            return no_node;
        id = next;
    }
    return same(node(id).box, target) ? id : no_node;
}
NodeId TemplateTree::principal(NodeId id, Direction d) const {
    const auto &n = node(id);
    direction(d, rotational_ ? 4 : 3);
    if (id == 0 || d.axis == n.chart)
        return no_node;
    const auto direction_key = 2 * d.axis + (d.sign > 0 ? 1 : 0);
    NodeId cached;
    if (principal_cache_.get(id, direction_key, generation_, cached))
        return cached;
    NodeId answer = no_node;
    auto address = cousin_address(id, d);
    if (address)
        answer = exact_node(address->first, address->second, n.level);
    if (answer == no_node && n.parent != no_node)
        answer = principal(n.parent, d);
    principal_cache_.put(id, direction_key, generation_, answer);
    return answer;
}
Direction TemplateTree::reverse(NodeId id, Direction d) const {
    const auto &n = node(id);
    direction(d, rotational_ ? 4 : 3);
    if (d.axis == n.chart || n.chart == -1)
        throw std::runtime_error("inactive chart direction");
    bool seam =
        rotational_ && (d.sign > 0 ? n.box.hi[d.axis] == D("1") : n.box.lo[d.axis] == D("-1"));
    return seam ? Direction{n.chart, d.sign} : Direction{d.axis, -d.sign};
}
bool TemplateTree::facet_neighbor(NodeId a, NodeId b, Direction d) const {
    const auto &A = node(a);
    const auto &B = node(b);
    direction(d, rotational_ ? 4 : 3);
    if (a == b || A.chart == -1 || B.chart == -1 || d.axis == A.chart)
        return false;
    if (A.chart == B.chart) {
        if ((d.sign > 0 ? A.box.hi[d.axis] : A.box.lo[d.axis]) !=
            (d.sign > 0 ? B.box.lo[d.axis] : B.box.hi[d.axis]))
            return false;
        for (std::size_t k = 0; k < A.box.lo.size(); ++k)
            if (int(k) != A.chart && int(k) != d.axis &&
                !positive_overlap(A.box.lo[k], A.box.hi[k], B.box.lo[k], B.box.hi[k]))
                return false;
        return true;
    }
    if (!rotational_ || B.chart != d.axis)
        return false;
    auto s = D(d.sign > 0 ? "1" : "-1");
    if ((d.sign > 0 ? A.box.hi[d.axis] : A.box.lo[d.axis]) != s ||
        (d.sign > 0 ? B.box.hi[A.chart] : B.box.lo[A.chart]) != s)
        return false;
    for (int k = 0; k < 4; ++k)
        if (k != A.chart && k != B.chart) {
            auto x = A.box.lo[k] * (-s), y = A.box.hi[k] * (-s);
            if (!positive_overlap(std::min(x, y), std::max(x, y), B.box.lo[k], B.box.hi[k]))
                return false;
        }
    return true;
}
bool TemplateTree::overlaps(NodeId a, NodeId b) const {
    const auto &A = node(a);
    const auto &B = node(b);
    if (rotational_ && (a == 0 || b == 0))
        return true;
    if (A.chart != B.chart)
        return false;
    for (std::size_t k = 0; k < A.box.lo.size(); ++k)
        if (int(k) != A.chart &&
            !positive_overlap(A.box.lo[k], A.box.hi[k], B.box.lo[k], B.box.hi[k]))
            return false;
    return true;
}
std::vector<NodeId> TemplateTree::neighbors(NodeId id, Direction d) const {
    std::vector<NodeId> out;
    auto start = principal(id, d);
    if (start == no_node)
        return out;
    std::deque<NodeId> q{start};
    while (!q.empty()) {
        auto i = q.front();
        q.pop_front();
        if (!facet_neighbor(id, i, d))
            continue;
        if (node(i).leaf())
            out.push_back(i);
        else
            for (auto child : node(i).children)
                q.push_back(child);
    }
    return out;
}
std::size_t TemplateTree::cut_size(unsigned depth) const {
    std::size_t count = 0;
    for (unsigned level = 0; level < level_nodes_.size(); ++level) {
        if (level < depth)
            count += level_leaves_[level];
        else if (level == depth)
            count += level_nodes_[level];
    }
    return count;
}
std::vector<NodeId> TemplateTree::leaves() const {
    std::vector<NodeId> out;
    for (const auto &n : nodes_)
        if (n.leaf())
            out.push_back(n.id);
    return out;
}
ProductTree::ProductTree(const std::array<Vec3, 2> &domain) : translations_(domain) {
    auto w = domain[1][0] - domain[0][0];
    for (int k = 1; k < 3; ++k)
        if (domain[1][k] - domain[0][k] != w)
            throw std::runtime_error("paper TR scheme requires a cubic initial translation domain; "
                                     "noncubic preprocessing is not implicit");
    nodes_.push_back({0, 0, 0, no_node, {}});
    materialized_[{0, 0}] = 0;
}
SplitSide ProductTree::tr_rule(NodeId id) const {
    const auto &n = node(id);
    auto t = translations_.width(n.t), r = rotations_.width(n.r), quarter = D("0.25");
    if (quarter < t)
        return SplitSide::Translation;
    if (quarter < r)
        return SplitSide::Rotation;
    return t < r ? SplitSide::Rotation : SplitSide::Translation;
}
const detail::ChildRange &ProductTree::split(NodeId id, SplitSide side) {
    auto &n = nodes_.at(id);
    if (!n.leaf())
        throw std::runtime_error("product node is already split");
    const auto t = n.t, r = n.r;
    auto component = side == SplitSide::Translation ? translations_.split(t) : rotations_.split(r);
    auto first_child = nodes_.size();
    for (auto c : component) {
        auto i = nodes_.size();
        nodes_.push_back({i,
                          side == SplitSide::Translation ? c : t,
                          side == SplitSide::Rotation ? c : r,
                          id,
                          {}});
        materialized_[{nodes_[i].t, nodes_[i].r}] = i;
    }
    nodes_[id].children.assign(first_child, unsigned(component.size()));
    return nodes_[id].children;
}
NodeId ProductTree::principal(NodeId id, Direction d) const {
    direction(d, 7);
    const auto &n = node(id);
    const auto direction_key = 2 * d.axis + (d.sign > 0 ? 1 : 0);
    NodeId cached;
    if (principal_cache_.get(id, direction_key, nodes_.size(), cached))
        return cached;
    auto remember = [&](NodeId value) {
        principal_cache_.put(id, direction_key, nodes_.size(), value);
        return value;
    };
    auto t = n.t, r = n.r;
    if (d.axis < 3)
        t = translations_.principal(t, d);
    else
        r = rotations_.principal(r, {d.axis - 3, d.sign});
    if (t != no_node && r != no_node) {
        auto found = materialized_.find({t, r});
        if (found != materialized_.end() && facet_neighbor(id, found->second, d))
            return remember(found->second);
    }
    return remember(n.parent == no_node ? no_node : principal(n.parent, d));
}
bool ProductTree::facet_neighbor(NodeId a, NodeId b, Direction d) const {
    direction(d, 7);
    const auto &A = node(a);
    const auto &B = node(b);
    if (a == b)
        return false;
    return d.axis < 3 ? (translations_.facet_neighbor(A.t, B.t, d) && rotations_.overlaps(A.r, B.r))
                      : (translations_.overlaps(A.t, B.t) &&
                         rotations_.facet_neighbor(A.r, B.r, {d.axis - 3, d.sign}));
}
std::vector<NodeId> ProductTree::all_neighbors(NodeId id) const {
    std::set<NodeId> out;
    for (int axis = 0; axis < 7; ++axis)
        for (int sign : {-1, 1}) {
            Direction d{axis, sign};
            auto start = principal(id, d);
            if (start == no_node)
                continue;
            std::deque<NodeId> q{start};
            while (!q.empty()) {
                auto i = q.front();
                q.pop_front();
                if (!facet_neighbor(id, i, d))
                    continue;
                if (node(i).leaf())
                    out.insert(i);
                else
                    for (auto c : node(i).children)
                        q.push_back(c);
            }
        }
    return {out.begin(), out.end()};
}
std::vector<NodeId>
ProductTree::overlapping_translation_leaves(const std::array<Vec3, 2> &box) const {
    std::vector<NodeId> out, stack{0};
    while (!stack.empty()) {
        auto id = stack.back();
        stack.pop_back();
        const auto &n = node(id);
        const auto &t = translations_.node(n.t).box;
        bool hit = true;
        for (int k = 0; k < 3; ++k)
            if (!positive_overlap(t.lo[k], t.hi[k], box[0][k], box[1][k])) {
                hit = false;
                break;
            }
        if (!hit)
            continue;
        if (n.leaf())
            out.push_back(id);
        else
            for (auto child : n.children)
                stack.push_back(child);
    }
    return out;
}
std::vector<NodeId> ProductTree::leaves() const {
    std::vector<NodeId> out;
    for (const auto &n : nodes_)
        if (n.leaf())
            out.push_back(n.id);
    return out;
}
} // namespace paper_sss
