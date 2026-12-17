#include "paper_sss/planner.hpp"
#include "paper_sss/detail/computation_control.hpp"
#include "paper_sss/build_config.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <numeric>
namespace paper_sss {
namespace {
struct Measure {
    double &target;
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    ~Measure() {
        target += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }
};
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
std::array<Vec3, 2> domain(const Scene &s) {
    if (!s.domain)
        throw std::runtime_error("planner requires a translation domain");
    return *s.domain;
}
ExactDecimal midpoint(const ExactDecimal &a, const ExactDecimal &b) {
    return (a + b) * D("0.5");
}
CanonicalWaypoint center(const ProductTree &t, NodeId id) {
    CanonicalWaypoint out;
    const auto &n = t.node(id);
    auto &box = t.translations().node(n.t).box;
    for (int k = 0; k < 3; ++k)
        out.translation[k] = midpoint(box.lo[k], box.hi[k]);
    const auto &r = t.rotations().node(n.r);
    out.chart = r.chart < 0 ? 0 : r.chart;
    if (!n.r) {
        out.quaternion = {D("-1"), {}, {}, {}};
    } else
        for (int k = 0; k < 4; ++k)
            out.quaternion[k] = midpoint(r.box.lo[k], r.box.hi[k]);
    return out;
}
std::array<double, 4> unit(const std::array<ExactDecimal, 4> &q) {
    std::array<double, 4> v;
    double length = 0;
    for (int k = 0; k < 4; ++k) {
        v[k] = approximate(q[k]);
        length += v[k] * v[k];
    }
    length = std::sqrt(length);
    for (auto &x : v)
        x /= length;
    return v;
}
bool waypoint_inside(const ProductTree &t, NodeId id, const CanonicalWaypoint &p) {
    const auto &n = t.node(id);
    const auto &box = t.translations().node(n.t).box;
    for (int k = 0; k < 3; ++k)
        if (p.translation[k] < box.lo[k] || box.hi[k] < p.translation[k])
            return false;
    if (!n.r)
        return true;
    const auto &r = t.rotations().node(n.r);
    for (const auto &a : exact_atlas(p.quaternion))
        if (a.chart == r.chart) {
            for (int k = 0; k < 4; ++k)
                if (a.coordinates[k] < Ratio(r.box.lo[k]) || Ratio(r.box.hi[k]) < a.coordinates[k])
                    return false;
            return true;
        }
    return false;
}
std::pair<CanonicalWaypoint, CanonicalWaypoint> portal(const ProductTree &t, NodeId a, NodeId b) {
    const auto &A = t.node(a);
    const auto &B = t.node(b);
    Direction direction;
    bool found = false;
    for (int axis = 0; axis < 7 && !found; ++axis)
        for (int sign : {-1, 1})
            if (t.facet_neighbor(a, b, {axis, sign})) {
                direction = {axis, sign};
                found = true;
                break;
            }
    if (!found)
        throw std::runtime_error("path channel contains nonadjacent FREE cells");
    CanonicalWaypoint x, y;
    const auto &at = t.translations().node(A.t).box;
    const auto &bt = t.translations().node(B.t).box;
    for (int k = 0; k < 3; ++k)
        x.translation[k] = midpoint(std::max(at.lo[k], bt.lo[k]), std::min(at.hi[k], bt.hi[k]));
    y.translation = x.translation;
    const auto &ar = t.rotations().node(A.r);
    const auto &br = t.rotations().node(B.r);
    if (direction.axis < 3) {
        int chart = ar.chart >= 0 ? ar.chart : br.chart >= 0 ? br.chart : 0;
        x.chart = y.chart = chart;
        for (int k = 0; k < 4; ++k) {
            auto lo = k == chart ? D("-1") : D("-1"), hi = k == chart ? D("-1") : D("1");
            if (A.r) {
                lo = std::max(lo, ar.box.lo[k]);
                hi = std::min(hi, ar.box.hi[k]);
            }
            if (B.r) {
                lo = std::max(lo, br.box.lo[k]);
                hi = std::min(hi, br.box.hi[k]);
            }
            x.quaternion[k] = y.quaternion[k] = midpoint(lo, hi);
        }
    } else if (ar.chart == br.chart) {
        x.chart = y.chart = ar.chart;
        for (int k = 0; k < 4; ++k)
            x.quaternion[k] = y.quaternion[k] = midpoint(std::max(ar.box.lo[k], br.box.lo[k]),
                                                         std::min(ar.box.hi[k], br.box.hi[k]));
    } else {
        x.chart = ar.chart;
        y.chart = br.chart;
        int axis = direction.axis - 3;
        auto sign = D(direction.sign > 0 ? "1" : "-1"), scale = -sign;
        for (int k = 0; k < 4; ++k) {
            if (k == ar.chart)
                x.quaternion[k] = D("-1");
            else if (k == axis)
                x.quaternion[k] = sign;
            else {
                auto l = br.box.lo[k] * scale, h = br.box.hi[k] * scale;
                x.quaternion[k] = midpoint(std::max(ar.box.lo[k], std::min(l, h)),
                                           std::min(ar.box.hi[k], std::max(l, h)));
            }
            y.quaternion[k] = x.quaternion[k] * scale;
        }
    }
    return {x, y};
}
} // namespace
SSSPlanner::SSSPlanner(Scene scene, PlanOptions options,
                       std::shared_ptr<const ObstacleGeometry> geometry)
    : scene_(std::move(scene)), tree_(domain(scene_)),
      classifier_(tree_, scene_, std::move(geometry)), options_(options) {
    if (!options_.max_nodes)
        options_.max_nodes = scene_.max_boxes.value_or(400000);
    resize();
}
std::pair<CanonicalWaypoint, CanonicalWaypoint> shared_facet_portal(const ProductTree &t, NodeId a,
                                                                    NodeId b) {
    return portal(t, a, b);
}
void SSSPlanner::resize() {
    auto old = uf_.size(), n = tree_.size();
    uf_.resize(n);
    rank_.resize(n);
    marks_.resize(n, CellMark::Unknown);
    waiting_.resize(n);
    tickets_.resize(n);
    graph_.resize(n);
    translation_own_.resize(tree_.translations().size());
    translation_subtree_.resize(tree_.translations().size());
    for (std::size_t i = old; i < n; ++i) {
        uf_[i] = i;
        account_translation(i, CellMark::Unknown, 1);
    }
}
void SSSPlanner::account_translation(NodeId id, CellMark mark, int delta) {
    auto t = tree_.node(id).t;
    auto index = unsigned(mark);
    auto update = [&](std::uint32_t &count) {
        if (delta < 0) {
            if (!count)
                throw std::runtime_error("translation state count underflow");
            --count;
        } else {
            if (count == std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("translation state count resource limit");
            ++count;
        }
    };
    update(translation_own_[t][index]);
    while (t != no_node) {
        update(translation_subtree_[t][index]);
        t = tree_.translations().node(t).parent;
    }
}
void SSSPlanner::set_mark(NodeId id, CellMark mark) {
    account_translation(id, marks_[id], -1);
    marks_[id] = mark;
    account_translation(id, mark, 1);
}
unsigned SSSPlanner::translation_mask(NodeId id, bool subtree) const {
    const auto &counts = (subtree ? translation_subtree_ : translation_own_).at(id);
    unsigned out = 0;
    for (unsigned i = 0; i < 6; ++i)
        if (counts[i])
            out |= 1u << i;
    return out;
}

NodeId SSSPlanner::find(NodeId id) {
    while (uf_[id] != id) {
        uf_[id] = uf_[uf_[id]];
        id = uf_[id];
    }
    return id;
}
void SSSPlanner::unite(NodeId a, NodeId b) {
    a = find(a);
    b = find(b);
    if (a == b)
        return;
    if (rank_[a] < rank_[b])
        std::swap(a, b);
    uf_[b] = a;
    if (rank_[a] == rank_[b])
        ++rank_[a];
}
bool SSSPlanner::eligible(NodeId id) const {
    if (id >= marks_.size() || marks_[id] != CellMark::Mixed || !tree_.node(id).leaf())
        return false;
    return !(std::min(tree_.translations().width(tree_.node(id).t),
                      tree_.rotations().width(tree_.node(id).r)) < *scene_.epsilon);
}
double SSSPlanner::priority_score(NodeId id) {
    auto heuristic_start = std::chrono::steady_clock::now();
    auto point = center(tree_, id);
    double world = std::max(1e-30, approximate(tree_.translations().width(0))), score = 0;
    for (int k = 0; k < 3; ++k) {
        auto dx =
            (approximate(point.translation[k]) - approximate(scene_.goal->position[k])) / world;
        score += dx * dx;
    }
    const auto &cell = tree_.node(id);
    auto depth = tree_.translations().node(cell.t).level + tree_.rotations().node(cell.r).level +
                 (cell.r ? 1u : 0u);
    score += 8.0 * double(depth / 2);
    auto q = unit(point.quaternion);
    double product = 0;
    for (int k = 0; k < 4; ++k)
        product += q[k] * goal_.display_quaternion[k];
    score += 0.25 * (1.0 - std::min(1.0, std::abs(product)));
    double guidance = 2.0;
    if (id < start_distance_.size() && start_distance_[id] != no_node &&
        goal_distance_[id] != no_node) {
        const auto steps = double(start_distance_[id]) + double(goal_distance_[id]);
        guidance = 2.0 * (1.0 - 1.0 / (1.0 + steps));
    }
    score += guidance;
    result_.diagnostics.heuristic_seconds +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - heuristic_start).count();
    return std::isfinite(score) ? score : 1e200;
}
// 两次多源 BFS：起点分量和终点分量分别作为距离为零的种子。
// 距离只用于排序，路径能否通过仍由 FREE 盒图决定。
void SSSPlanner::refresh_component_distances() {
    const auto count = tree_.size();
    std::vector<std::vector<NodeId>> adjacency(count);
    std::vector<unsigned char> active(count);
    std::deque<NodeId> start_sources, goal_sources;
    start_distance_.assign(count, no_node);
    goal_distance_.assign(count, no_node);
    const auto start_root = find(start_box_);
    const auto goal_root = find(goal_box_);
    const auto leaves = tree_.leaves();
    for (auto id : leaves) {
        detail::computation_checkpoint();
        active[id] = marks_[id] == CellMark::Free || eligible(id);
        if (marks_[id] != CellMark::Free)
            continue;
        const auto component = find(id);
        if (component == start_root) {
            start_distance_[id] = 0;
            start_sources.push_back(id);
        }
        if (component == goal_root) {
            goal_distance_[id] = 0;
            goal_sources.push_back(id);
        }
    }
    for (auto id : leaves) {
        if (!active[id])
            continue;
        detail::computation_checkpoint();
        for (auto neighbor : measured_neighbors(id)) {
            if (neighbor >= id || !active[neighbor])
                continue;
            adjacency[id].push_back(neighbor);
            adjacency[neighbor].push_back(id);
        }
    }
    auto bfs = [&](std::deque<NodeId> &sources, std::vector<NodeId> &distance) {
        while (!sources.empty()) {
            detail::computation_checkpoint();
            const auto id = sources.front();
            sources.pop_front();
            for (auto neighbor : adjacency[id]) {
                if (distance[neighbor] != no_node)
                    continue;
                distance[neighbor] = distance[id] + 1;
                sources.push_back(neighbor);
            }
        }
    };
    bfs(start_sources, start_distance_);
    bfs(goal_sources, goal_distance_);
}

void SSSPlanner::refresh_priorities(decltype(queue_) &heap, bool global) {
    std::vector<Entry> entries;
    while (!heap.empty()) {
        detail::computation_checkpoint();
        auto entry = heap.top();
        heap.pop();
        if (!eligible(entry.id))
            continue;
        if (global && (!waiting_[entry.id] || tickets_[entry.id] != entry.ticket))
            continue;
        entry.score = priority_score(entry.id);
        entries.push_back(entry);
    }
    heap = decltype(queue_)(Worse{}, std::move(entries));
}

void SSSPlanner::enqueue(NodeId id, bool promotion) {
    if (!eligible(id))
        return;
    if (!waiting_[id]) {
        waiting_[id] = 1;
        ++queued_;
        fifo_.push_back(id);
    } else if (!promotion)
        return;
    queue_.push({0, priority_score(id), sequence_++, ++tickets_[id], id});
    compact_queue();
}
void SSSPlanner::compact_queue() {
    if (queue_.size() > 2 * queued_ + 4096) {
        std::vector<Entry> live;
        live.reserve(queued_);
        while (!queue_.empty()) {
            auto entry = queue_.top();
            queue_.pop();
            if (waiting_[entry.id] && entry.ticket == tickets_[entry.id])
                live.push_back(entry);
        }
        queue_ = decltype(queue_)(Worse{}, std::move(live));
    }
    if (fifo_.size() > 2 * queued_ + 4096) {
        std::deque<NodeId> live;
        for (auto id : fifo_)
            if (waiting_[id])
                live.push_back(id);
        fifo_.swap(live);
    }
}
void SSSPlanner::release_search_storage() {
    queue_ = decltype(queue_){};
    std::deque<NodeId>{}.swap(fifo_);
    decltype(graph_){}.swap(graph_);
    decltype(uf_){}.swap(uf_);
    decltype(rank_){}.swap(rank_);
    decltype(waiting_){}.swap(waiting_);
    decltype(tickets_){}.swap(tickets_);
    decltype(bfs_parent_){}.swap(bfs_parent_);
    classifier_.release_cache();
    decltype(start_distance_){}.swap(start_distance_);
    decltype(goal_distance_){}.swap(goal_distance_);
    decltype(point_states_){}.swap(point_states_);
}
NodeId SSSPlanner::pop() {
    ++pops_;
    if (pops_ % 32 == 0) {
        while (!fifo_.empty()) {
            auto id = fifo_.front();
            fifo_.pop_front();
            if (waiting_[id] && eligible(id)) {
                waiting_[id] = 0;
                --queued_;
                return id;
            }
        }
    }
    while (!queue_.empty()) {
        auto entry = queue_.top();
        queue_.pop();
        if (waiting_[entry.id] && entry.ticket == tickets_[entry.id] && eligible(entry.id)) {
            waiting_[entry.id] = 0;
            --queued_;
            return entry.id;
        }
    }
    return no_node;
}
std::vector<NodeId> SSSPlanner::measured_neighbors(NodeId id) {
    Measure timing{result_.diagnostics.neighbor_seconds};
    ++result_.diagnostics.neighbor_queries;
    return tree_.all_neighbors(id);
}
void SSSPlanner::collect_diagnostics() {
    auto &d = result_.diagnostics;
    d.start_free = start_box_ != no_node && marks_[start_box_] == CellMark::Free;
    d.goal_free = goal_box_ != no_node && marks_[goal_box_] == CellMark::Free;
    for (NodeId id = 0; id < tree_.size(); ++id)
        if (tree_.node(id).leaf()) {
            auto mark = unsigned(marks_[id]);
            ++d.leaf_marks[mark];
            const auto &n = tree_.node(id);
            auto t = tree_.translations().node(n.t).level;
            int r = n.r ? int(tree_.rotations().node(n.r).level) : -1;
            ++d.leaf_depths[{t, r}][mark];
            if (marks_[id] == CellMark::Free) {
                if (d.start_free && find(id) == find(start_box_))
                    ++d.start_component_cells;
                if (d.goal_free && find(id) == find(goal_box_))
                    ++d.goal_component_cells;
            }
        }
}
void SSSPlanner::record_classification(NodeId id, double seconds, std::size_t features,
                                       bool completed) {
    auto &slow = result_.diagnostics.slow_cells;
    if (slow.size() == 12 && seconds <= slow.back().seconds)
        return;
    slow.push_back({id, seconds, features, completed});
    std::sort(slow.begin(), slow.end(), [](auto a, auto b) { return a.seconds > b.seconds; });
    if (slow.size() > 12)
        slow.resize(12);
}
// 这一步分类的是完整机器人。若点 O 已经证明整盒碰撞，可跳过 AOB 包络检查。
void SSSPlanner::evaluate(NodeId id) {
    detail::computation_checkpoint();
    if (marks_[id] != CellMark::Unknown)
        return;
    if (options_.use_point_filter && point_state(id) == SoftState::Stuck) {
        ++result_.diagnostics.point_pruned;
        set_mark(id, CellMark::Stuck);
        return;
    }
    const auto &value = [&]() -> const CellClassification & {
        Measure timing{result_.diagnostics.classification_seconds};
        ++result_.diagnostics.classifications;
        auto began = std::chrono::steady_clock::now();
        try {
            const auto &value = classifier_.classify(id);
            record_classification(
                id, std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(),
                value.features_checked, true);
            return value;
        } catch (...) {
            record_classification(
                id, std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(),
                0, false);
            throw;
        }
    }();
    result_.diagnostics.features_checked += value.features_checked;
    switch (value.state) {
    case SoftState::Free:
        set_mark(id, CellMark::Free);
        break;
    case SoftState::Stuck:
        set_mark(id, CellMark::Stuck);
        break;
    case SoftState::Mixed:
        set_mark(id, CellMark::Mixed);
        break;
    default:
        set_mark(id, CellMark::Unresolved);
        result_.status = PlanStatus::NumericUnresolved;
        result_.reason = value.reason;
        return;
    }
    if (marks_[id] == CellMark::Free) {
        for (auto neighbor : measured_neighbors(id)) {
            if (marks_[neighbor] == CellMark::Free) {
                graph_[id].push_back(neighbor);
                graph_[neighbor].push_back(id);
                unite(id, neighbor);
            } else if (marks_[neighbor] == CellMark::Mixed)
                enqueue(neighbor, true);
        }
    } else if (marks_[id] == CellMark::Mixed) {
        if (!eligible(id))
            set_mark(id, CellMark::Small);
        else
            enqueue(id);
    }
}
bool SSSPlanner::expand(NodeId id) {
    return expand(id, nullptr);
}
// AOB 细分只展开 MIXED 叶盒，因此已合并的 FREE 分量不会被这一步拆开。
bool SSSPlanner::expand(NodeId id, std::deque<NodeId> *channel_queue) {
    detail::computation_checkpoint();
    auto side = tree_.tr_rule(id);
    std::size_t children = side == SplitSide::Rotation && !tree_.node(id).r ? 4 : 8;
    if (tree_.size() + children > options_.max_nodes) {
        result_.status = PlanStatus::BudgetExhausted;
        result_.reason = "total materialized SE3 node budget exhausted before expansion";
        return false;
    }
    if (waiting_[id]) {
        waiting_[id] = 0;
        --queued_;
    }
    account_translation(id, marks_[id], -1);
    auto created = tree_.split(id, side);
    resize();
    ++result_.expansions;
    if (side == SplitSide::Translation)
        ++result_.diagnostics.T_splits;
    else
        ++result_.diagnostics.R_splits;
    for (auto child : created) {
        evaluate(child);
        if (result_.status != PlanStatus::Running)
            return false;
        if (channel_queue && eligible(child))
            channel_queue->push_back(child);
    }
    report_progress();
    return true;
}
SoftState SSSPlanner::point_state(NodeId id) {
    const auto translation = tree_.node(id).t;
    if (auto cached = point_states_.find(translation); cached != point_states_.end())
        return cached->second;

    ++result_.diagnostics.point_checks;
    const auto state = classifier_.classify_origin(translation);
    return point_states_.emplace(translation, state).first->second;
}

// 根据当前叶盒重建普通并查集。被细分的父盒不再充当连接两侧的顶点。
// Certified 只接纳 O-FREE，Potential 还接纳可以继续细分的 O-MIXED。
std::vector<NodeId> SSSPlanner::find_o_channel(OriginGraph mode) {
    ++result_.diagnostics.o_uf_rebuilds;
    const auto count = tree_.size();
    std::vector<NodeId> parent(count);
    std::iota(parent.begin(), parent.end(), NodeId{0});
    std::vector<unsigned char> rank(count), active(count);
    auto root = [&](NodeId id) {
        while (parent[id] != id) {
            parent[id] = parent[parent[id]];
            id = parent[id];
        }
        return id;
    };

    for (auto id : tree_.leaves()) {
        detail::computation_checkpoint();
        if (mode == OriginGraph::AfterAob) {
            active[id] = marks_[id] == CellMark::Free ||
                         (eligible(id) && point_state(id) == SoftState::Free);
        } else {
            const auto state = point_state(id);
            active[id] = state == SoftState::Free ||
                         (mode == OriginGraph::Potential && state == SoftState::Mixed &&
                          !(tree_.translations().width(tree_.node(id).t) < *scene_.epsilon));
        }
    }
    for (NodeId id = 0; id < count; ++id) {
        if (!active[id])
            continue;
        detail::computation_checkpoint();
        for (auto neighbor : measured_neighbors(id)) {
            if (neighbor >= id || !active[neighbor])
                continue;
            auto a = root(id), b = root(neighbor);
            if (a == b)
                continue;
            if (rank[a] < rank[b])
                std::swap(a, b);
            parent[b] = a;
            if (rank[a] == rank[b])
                ++rank[a];
        }
    }
    if (!active[start_box_] || !active[goal_box_] || root(start_box_) != root(goal_box_))
        return {};

    // Union-find answers connectivity. BFS recovers an actual chain of neighboring cells.
    std::vector<NodeId> previous(count, no_node);
    std::deque<NodeId> pending{start_box_};
    previous[start_box_] = start_box_;
    while (!pending.empty() && previous[goal_box_] == no_node) {
        detail::computation_checkpoint();
        const auto id = pending.front();
        pending.pop_front();
        for (auto neighbor : measured_neighbors(id)) {
            if (!active[neighbor] || previous[neighbor] != no_node)
                continue;
            previous[neighbor] = id;
            pending.push_back(neighbor);
        }
    }
    if (previous[goal_box_] == no_node)
        throw std::logic_error("O-UF lacks a matching channel");
    std::vector<NodeId> channel;
    for (auto id = goal_box_;; id = previous[id]) {
        channel.push_back(id);
        if (id == start_box_)
            break;
    }
    std::reverse(channel.begin(), channel.end());
    return channel;
}

// 第一阶段只使用点 O 的谓词，旋转空间在这时保持完整。
// 已认证通道可以交给 AOB。候选通道只用来决定下一次细分哪里。
std::vector<NodeId> SSSPlanner::search_origin() {
    result_.diagnostics.stopped_phase = "O_stage";
    while (true) {
        detail::computation_checkpoint();
        start_box_ = locate(start_);
        goal_box_ = locate(goal_);
        if (start_box_ == no_node || goal_box_ == no_node) {
            result_.status = PlanStatus::NumericUnresolved;
            result_.reason = "O-stage could not locate an endpoint in the translation subdivision";
            return {};
        }
        for (auto id : {start_box_, goal_box_}) {
            if (point_state(id) != SoftState::Stuck)
                continue;
            ++result_.diagnostics.point_pruned;
            set_mark(id, CellMark::Stuck);
            result_.status = PlanStatus::EndpointBlocked;
            result_.reason = "O-stage endpoint lies in a certified STUCK box";
            return {};
        }
        auto channel = find_o_channel(OriginGraph::Certified);
        if (!channel.empty()) {
            auto &diagnostics = result_.diagnostics;
            ++diagnostics.o_channels;
            diagnostics.first_o_channel_boxes = channel.size();
            diagnostics.first_o_channel_seconds =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - began_).count();
            return channel;
        }

        // A possible channel may use unresolved leaves. Split its largest MIXED box.
        const auto potential = find_o_channel(OriginGraph::Potential);
        NodeId next = no_node;
        ExactDecimal width;
        for (auto id : potential) {
            if (point_state(id) != SoftState::Mixed)
                continue;
            const auto candidate = tree_.translations().width(tree_.node(id).t);
            if (next == no_node || width < candidate) {
                next = id;
                width = candidate;
            }
        }
        if (next == no_node) {
            result_.status = PlanStatus::NoPathAtResolution;
            result_.reason = "O-stage found no remaining candidate channel at epsilon";
            return {};
        }
        if (tree_.size() + 8 > options_.max_nodes) {
            result_.status = PlanStatus::BudgetExhausted;
            result_.reason = "node budget exhausted during O-stage";
            return {};
        }
        account_translation(next, marks_[next], -1);
        tree_.split(next, SplitSide::Translation);
        resize();
        ++result_.expansions;
        ++result_.diagnostics.T_splits;
        ++result_.diagnostics.initial_o_splits;
        report_progress();
    }
}

// 启用过滤时，必须先完成 O 通道，再初始化完整机器人的两个端点。
bool SSSPlanner::initialize_search() {
    std::vector<NodeId> origin_channel;
    if (options_.use_point_filter) {
        origin_channel = search_origin();
        if (result_.status != PlanStatus::Running)
            return false;
    }
    const char *start_phase =
        options_.use_point_filter ? "AOB_start_initialization" : "start_initialization";
    const char *goal_phase =
        options_.use_point_filter ? "AOB_goal_initialization" : "goal_initialization";
    result_.diagnostics.stopped_phase = start_phase;
    if (options_.use_point_filter)
        report_progress(true);
    {
        Measure timing{result_.diagnostics.start_seconds};
        if (!initialize_endpoint(start_, start_box_, "start"))
            return false;
    }
    result_.diagnostics.stopped_phase = goal_phase;
    {
        Measure timing{result_.diagnostics.goal_seconds};
        if (!initialize_endpoint(goal_, goal_box_, "goal"))
            return false;
    }
    start_box_ = locate(start_);
    goal_box_ = locate(goal_);
    for (NodeId id = 0; id < waiting_.size(); ++id)
        if (waiting_[id])
            enqueue(id, true);
    if (origin_channel.empty())
        return true;

    result_.diagnostics.stopped_phase = "AOB_stage";
    auto pending = std::move(origin_channel);
    std::vector<NodeId> leaves;
    while (!pending.empty()) {
        const auto id = pending.back();
        pending.pop_back();
        const auto &node = tree_.node(id);
        if (node.leaf()) {
            evaluate(id);
            if (result_.status != PlanStatus::Running)
                return false;
            leaves.push_back(id);
        } else {
            pending.insert(pending.end(), node.children.begin(), node.children.end());
        }
    }
    refine_channel(leaves);
    if (result_.status != PlanStatus::Running)
        return false;
    if (find(start_box_) == find(goal_box_))
        return true;

    // The first corridor is exhausted. Make the remaining O-stage leaves available
    // to the existing alternate-channel and global recovery search.
    result_.diagnostics.stopped_phase = "frontier_search";
    for (auto id : tree_.leaves()) {
        evaluate(id);
        if (result_.status != PlanStatus::Running)
            return false;
    }
    return true;
}

// 通道队列的初始成员是通道叶盒。之后只加入这些盒细分产生的孩子。
void SSSPlanner::refine_channel(const std::vector<NodeId> &channel) {
    if (find(start_box_) == find(goal_box_))
        return;
    refresh_component_distances();
    refresh_priorities(queue_, true);
    std::priority_queue<Entry, std::vector<Entry>, Worse> channel_heap;
    std::deque<NodeId> channel_fifo;
    auto add_to_channel = [&](NodeId id) {
        channel_heap.push({0, priority_score(id), sequence_++, 0, id});
        channel_fifo.push_back(id);
    };
    for (auto id : channel)
        if (eligible(id))
            add_to_channel(id);

    std::uint64_t channel_pops = 0;
    while (!channel_heap.empty() && find(start_box_) != find(goal_box_)) {
        NodeId id = no_node;
        if (++channel_pops % 32 == 0) {
            while (!channel_fifo.empty() && !eligible(channel_fifo.front()))
                channel_fifo.pop_front();
            if (!channel_fifo.empty()) {
                id = channel_fifo.front();
                channel_fifo.pop_front();
            }
        }
        if (id == no_node) {
            while (!channel_heap.empty() && !eligible(channel_heap.top().id))
                channel_heap.pop();
            if (channel_heap.empty())
                break;
            id = channel_heap.top().id;
            channel_heap.pop();
        }
        std::deque<NodeId> children;
        if (!expand(id, &children))
            return;
        for (auto child : children)
            add_to_channel(child);
        if (channel_pops % 32 == 0 && find(start_box_) != find(goal_box_)) {
            refresh_component_distances();
            refresh_priorities(queue_, true);
            refresh_priorities(channel_heap, false);
        }
    }
}

// 首条 O 通道尝试结束后，使用剩余叶盒和全局队列寻找其他通道。
void SSSPlanner::search_frontier() {
    auto refresh = [&]() {
        refresh_component_distances();
        refresh_priorities(queue_, true);
    };
    if (find(start_box_) != find(goal_box_))
        refresh();
    unsigned global_splits = 0;
    while (find(start_box_) != find(goal_box_)) {
        detail::computation_checkpoint();
        if (options_.use_point_filter) {
            result_.diagnostics.stopped_phase = "O_stage";
            report_progress();
            const auto channel = find_o_channel();
            if (!channel.empty()) {
                ++result_.diagnostics.o_channels;
                result_.diagnostics.stopped_phase = "AOB_stage";
                report_progress();
                refresh();
                refine_channel(channel);
                if (result_.status != PlanStatus::Running)
                    return;
                if (find(start_box_) == find(goal_box_))
                    return;
                refresh();
            }
        }

        // Advance the global frontier after a failed channel or a disconnected O graph.
        // O-MIXED cells remain eligible: the point envelope may be conservative.
        result_.diagnostics.stopped_phase = "frontier_search";
        const auto id = pop();
        if (id == no_node) {
            result_.status = PlanStatus::NoPathAtResolution;
            result_.reason =
                "MIXED queue exhausted at epsilon; no certified FREE channel at this resolution";
            return;
        }
        if (!expand(id))
            return;
        if (++global_splits % 32 == 0 && find(start_box_) != find(goal_box_))
            refresh();
    }
}

NodeId SSSPlanner::locate(const PoseEnclosure &p) const {
    std::vector<NodeId> stack{0};
    while (!stack.empty()) {
        auto id = stack.back();
        stack.pop_back();
        if (!contains_pose(tree_, id, p))
            continue;
        const auto &n = tree_.node(id);
        if (n.leaf())
            return id;
        for (auto i = n.children.rbegin(); i != n.children.rend(); ++i)
            stack.push_back(*i);
    }
    return no_node;
}
bool SSSPlanner::initialize_endpoint(const PoseEnclosure &p, NodeId &box, const char *name) {
    while (true) {
        detail::computation_checkpoint();
        box = locate(p);
        if (box == no_node) {
            result_.status = PlanStatus::NumericUnresolved;
            result_.reason = std::string(name) +
                             " pose enclosure cannot be placed inside one current closed leaf";
            return false;
        }
        evaluate(box);
        if (result_.status != PlanStatus::Running)
            return false;
        if (marks_[box] == CellMark::Free)
            return true;
        if (marks_[box] == CellMark::Stuck) {
            result_.status = PlanStatus::EndpointBlocked;
            result_.reason = std::string(name) + " is contained in a certified STUCK cell";
            return false;
        }
        if (marks_[box] == CellMark::Small) {
            result_.status = PlanStatus::NoPathAtResolution;
            result_.reason = std::string(name) + " remains MIXED below epsilon (resolution result, "
                                                 "not infinite-precision impossibility)";
            return false;
        }
        if (!expand(box))
            return false;
    }
}
void SSSPlanner::report_progress(bool force) {
    auto now = std::chrono::steady_clock::now();
    if (progress_ && (force || now - last_progress_ >
                                   std::chrono::milliseconds(tree_.size() >= 1000000  ? 2000
                                                             : tree_.size() >= 100000 ? 1000
                                                                                      : 250))) {
        progress_({tree_.size(), queued_, result_.expansions,
                   std::chrono::duration<double>(now - began_).count(), result_.status,
                   result_.diagnostics.stopped_phase});
        last_progress_ = now;
    }
}
const PlanResult &SSSPlanner::run(std::function<void(const PlanProgress &)> progress) {
    if (result_.status != PlanStatus::Ready)
        return result_;
    began_ = last_progress_ = std::chrono::steady_clock::now();
    progress_ = std::move(progress);
    result_.status = PlanStatus::Running;
    detail::ScopedQueryProfile geometry_profile(result_.diagnostics.geometry);
    auto stop = [&]() {
        return cancel_.load() ||
               (options_.max_seconds > 0 &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - began_).count() >=
                    options_.max_seconds);
    };
    detail::ScopedComputationControl control(stop);
    try {
        if (!scene_.planning_input_complete() || !scene_.epsilon || scene_.epsilon->sign() <= 0) {
            result_.status = PlanStatus::InputError;
            result_.reason =
                "complete start, goal, domain, positive epsilon and robot leg are required";
        } else {
            start_ = represent_pose(*scene_.start, 128);
            goal_ = represent_pose(*scene_.goal, 128);
            if (!start_.error.empty() || !goal_.error.empty()) {
                result_.status = PlanStatus::NumericUnresolved;
                result_.reason = "endpoint representation: " + start_.error + " " + goal_.error;
            } else if (initialize_search()) {
                search_frontier();
                if (result_.status == PlanStatus::Running) {
                    result_.diagnostics.stopped_phase = "path_extraction";
                    extract_path();
                    std::string error;
                    if (!validate_path(&error)) {
                        result_.status = PlanStatus::InternalError;
                        result_.reason = error;
                        result_.waypoints.clear();
                        result_.segments.clear();
                    } else {
                        result_.status = PlanStatus::Path;
                        result_.reason = "canonical path certified by FREE-cell channel and exact "
                                         "shared-facet portals";
                    }
                }
            }
        }
    } catch (const detail::ComputationInterrupted &) {
        result_.status = cancel_.load() ? PlanStatus::Cancelled : PlanStatus::TimeBudgetExhausted;
        result_.reason = cancel_.load() ? "cancelled by user"
                                        : "wall-clock budget exhausted; not a NO_PATH result";
    } catch (const std::exception &e) {
        result_.status = PlanStatus::NumericUnresolved;
        result_.reason = e.what();
    }
    collect_diagnostics();
    release_search_storage();
    result_.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - began_).count();
    report_progress(true);
    return result_;
}
// 并查集只回答是否连通。这里用 BFS 还原盒链，再通过共享面连接姿态。
void SSSPlanner::extract_path() {
    bfs_parent_.assign(tree_.size(), no_node);
    std::deque<NodeId> q{start_box_};
    bfs_parent_[start_box_] = start_box_;
    while (!q.empty() && bfs_parent_[goal_box_] == no_node) {
        auto id = q.front();
        q.pop_front();
        for (auto next : graph_[id])
            if (bfs_parent_[next] == no_node) {
                bfs_parent_[next] = id;
                q.push_back(next);
            }
    }
    if (bfs_parent_[goal_box_] == no_node)
        throw std::runtime_error(
            "union-find connectivity lacks a corresponding FREE graph channel");
    std::vector<NodeId> channel;
    for (auto id = goal_box_;; id = bfs_parent_[id]) {
        channel.push_back(id);
        if (id == start_box_)
            break;
    }
    std::reverse(channel.begin(), channel.end());
    result_.channel = channel;
    auto endpoint = [&](const PoseEnclosure &p, NodeId cell, int which) {
        CanonicalWaypoint v;
        v.translation = p.source.position;
        auto chart = tree_.rotations().node(tree_.node(cell).r).chart;
        v.chart = chart < 0 ? p.charts.front().chart : chart;
        v.quaternion = display_homogeneous(p, v.chart);
        v.endpoint = which;
        return v;
    };
    auto append = [&](CanonicalWaypoint point, NodeId cell, bool glue = false,
                      NodeId across = no_node) {
        auto index = result_.waypoints.size();
        result_.waypoints.push_back(std::move(point));
        if (index)
            result_.segments.push_back({index - 1, index, cell, glue, across});
    };
    append(endpoint(start_, start_box_, 0), no_node);
    append(center(tree_, start_box_), start_box_);
    for (std::size_t i = 1; i < channel.size(); ++i) {
        auto pair = portal(tree_, channel[i - 1], channel[i]);
        append(pair.first, channel[i - 1]);
        if (pair.first.chart != pair.second.chart)
            append(pair.second, channel[i - 1], true, channel[i]);
        append(center(tree_, channel[i]), channel[i]);
    }
    append(endpoint(goal_, goal_box_, 1), goal_box_);
}
bool SSSPlanner::validate_path(std::string *error) const {
    auto fail = [&](const char *s) {
        if (error)
            *error = s;
        return false;
    };
    if (result_.waypoints.empty() || result_.channel.empty())
        return fail("empty path certificate");
    auto inside = [&](NodeId cell, const CanonicalWaypoint &p) {
        if (p.endpoint == 0)
            return contains_pose(tree_, cell, start_);
        if (p.endpoint == 1)
            return contains_pose(tree_, cell, goal_);
        return waypoint_inside(tree_, cell, p);
    };
    for (const auto &s : result_.segments) {
        if (s.from >= result_.waypoints.size() || s.to >= result_.waypoints.size() ||
            s.free_cell >= marks_.size() || marks_[s.free_cell] != CellMark::Free)
            return fail("segment lacks a certified FREE cell");
        const auto &a = result_.waypoints[s.from];
        const auto &b = result_.waypoints[s.to];
        if (!inside(s.free_cell, a))
            return fail("segment start is not contained in certified cell");
        if (s.chart_identification) {
            if (s.across_cell >= marks_.size() || marks_[s.across_cell] != CellMark::Free ||
                !inside(s.across_cell, b) || a.translation != b.translation)
                return fail("invalid seam endpoints");
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    if (a.quaternion[i] * b.quaternion[j] != a.quaternion[j] * b.quaternion[i])
                        return fail("seam jump changes rotation");
        } else if (!inside(s.free_cell, b))
            return fail("segment end is not contained in certified cell");
    }
    return true;
}
const char *plan_status_name(PlanStatus s) {
    switch (s) {
    case PlanStatus::Ready:
        return "READY";
    case PlanStatus::Running:
        return "RUNNING";
    case PlanStatus::Path:
        return "PATH";
    case PlanStatus::NoPathAtResolution:
        return "NO_PATH_AT_RESOLUTION";
    case PlanStatus::EndpointBlocked:
        return "ENDPOINT_BLOCKED";
    case PlanStatus::BudgetExhausted:
        return "BOX_BUDGET_EXHAUSTED";
    case PlanStatus::TimeBudgetExhausted:
        return "TIME_BUDGET_EXHAUSTED";
    case PlanStatus::Cancelled:
        return "CANCELLED";
    case PlanStatus::InputError:
        return "INPUT_ERROR";
    case PlanStatus::InternalError:
        return "INTERNAL_ERROR";
    default:
        return "NUMERIC_UNRESOLVED";
    }
}
std::string plan_report(const SSSPlanner &p, bool include_leaves) {
    using J = nlohmann::json;
    const auto &r = p.result();
    J out = {
        {"method", "paper_SSS_TR_exact_soft_predicates"},
        {"status", plan_status_name(r.status)},
        {"reason", r.reason},
        {"total_nodes", p.tree().size()},
        {"expansions", r.expansions},
        {"seconds", r.seconds},
        {"epsilon_exact", p.scene().epsilon ? p.scene().epsilon->str() : "missing"},
        {"heuristic",
         {{"name", "component_graph_distance_depth2_goal_chord_fair32"},
          {"score", "8*floor((Tlevel+Rlevel+(Rroot?0:1))/2) + "
                    "squared_translation_goal_distance/world_width^2 + "
                    "0.25*(1-abs(unit_quaternion_dot_goal)) + 2*(1-1/(1+delta_start+delta_goal))"},
          {"connectivity",
           "Unweighted leaf adjacency distance to each endpoint FREE component; FREE and eligible "
           "MIXED only; missing distances receive penalty 2; refreshed at search entry, channel "
           "boundaries and every 32 expansions per queue"},
          {"tie_break", "insertion order"},
          {"fairness", "every 32nd pop from eligible FIFO"}}},
        {"budget_metric", "total materialized SE3 nodes including internal nodes and root"},
        {"path_certificate_valid", r.status == PlanStatus::Path && p.validate_path()}};
    const auto &d = r.diagnostics;
    out["point_filter"] = {{"enabled", p.options().use_point_filter},
                           {"point_checks", d.point_checks},
                           {"point_pruned", d.point_pruned},
                           {"o_uf_rebuilds", d.o_uf_rebuilds},
                           {"o_channels", d.o_channels},
                           {"first_o_channel_boxes", d.first_o_channel_boxes},
                           {"first_o_channel_seconds", d.first_o_channel_seconds},
                           {"initial_o_splits", d.initial_o_splits}};
    out["diagnostics"] = {
        {"stopped_phase", d.stopped_phase},
        {"classification_seconds", d.classification_seconds},
        {"neighbor_seconds", d.neighbor_seconds},
        {"heuristic_seconds", d.heuristic_seconds},
        {"start_initialization_seconds", d.start_seconds},
        {"goal_initialization_seconds", d.goal_seconds},
        {"classifications", d.classifications},
        {"features_checked", d.features_checked},
        {"neighbor_queries", d.neighbor_queries},
        {"T_splits", d.T_splits},
        {"R_splits", d.R_splits},
        {"start_free", d.start_free},
        {"goal_free", d.goal_free},
        {"start_component_cells", d.start_component_cells},
        {"goal_component_cells", d.goal_component_cells},
        {"leaf_mark_order", {"UNKNOWN", "FREE", "STUCK", "MIXED", "SMALL", "UNRESOLVED"}},
        {"leaf_marks", d.leaf_marks},
        {"leaf_depths", J::array()}};
    for (const auto &entry : d.leaf_depths)
        out["diagnostics"]["leaf_depths"].push_back(
            {{"T_depth", entry.first.first},
             {"R_depth_minus1_means_whole", entry.first.second},
             {"marks", entry.second}});
    out["diagnostics"]["geometry_phase_order"] = {"footprint_build", "query_setup", "ball",
                                                  "capsule",         "icc_A",       "icc_B",
                                                  "pyramid_build",   "pyramid"};
    out["diagnostics"]["geometry_seconds"] = d.geometry.seconds;
    out["diagnostics"]["geometry_calls"] = d.geometry.calls;
    out["diagnostics"]["slow_cells"] = J::array();
    for (auto cell : d.slow_cells) {
        const auto &n = p.tree().node(cell.id);
        const auto &t = p.tree().translations().node(n.t);
        const auto &rotation = p.tree().rotations().node(n.r);
        out["diagnostics"]["slow_cells"].push_back(
            {{"id", cell.id},
             {"seconds", cell.seconds},
             {"features_checked_if_completed", cell.features},
             {"completed", cell.completed},
             {"T_depth", t.level},
             {"R_depth_minus1_means_whole", n.r ? int(rotation.level) : -1}});
    }
    out["channel"] = r.channel;
    out["waypoints"] = J::array();
    for (const auto &v : r.waypoints) {
        J t = J::array(), q = J::array();
        for (const auto &x : v.translation)
            t.push_back(x.str());
        for (const auto &x : v.quaternion)
            q.push_back(x.str());
        out["waypoints"].push_back({{"translation_exact", t},
                                    {"homogeneous_quaternion_exact_or_endpoint_preview", q},
                                    {"chart", v.chart},
                                    {"endpoint_reference", v.endpoint}});
    }
    out["endpoint_semantics"] =
        "endpoint_reference uses the original input orientation; preview quaternion is an enclosed "
        "display value; interiors and portals are exact finite decimals";
    out["segments"] = J::array();
    for (const auto &s : r.segments)
        out["segments"].push_back(
            {{"from", s.from},
             {"to", s.to},
             {"free_cell", s.free_cell},
             {"chart_identification", s.chart_identification},
             {"across_cell", s.across_cell == no_node ? J(nullptr) : J(s.across_cell)}});
    auto pose = [](const std::optional<PoseInput> &p) {
        J x;
        if (!p)
            return x;
        x["orientation_encoding"] = p->encoding == OrientationEncoding::RawQuaternion
                                        ? "RAW_QUATERNION"
                                        : "LEGACY_PHI_THETA_XI_DEGREES";
        x["orientation_exact"] = J::array();
        for (const auto &v : p->orientation)
            x["orientation_exact"].push_back(v.str());
        return x;
    };
    out["original_start"] = pose(p.scene().start);
    out["original_goal"] = pose(p.scene().goal);
    out["scene_input_and_sources"] = J::parse(scene_report(p.scene()));
    out["robot_leg_exact"] = p.scene().robot_leg ? p.scene().robot_leg->str() : "missing";
    out["requested_max_nodes"] = p.scene().max_boxes.value_or(0);
    out["effective_max_nodes"] = p.options().max_nodes;
    out["effective_max_seconds"] = p.options().max_seconds;
    out["build_version"] = PAPER_SSS_VERSION;
    out["compiler"] = PAPER_SSS_COMPILER;
#ifdef NDEBUG
    out["build_configuration"] = "Release";
#else
    out["build_configuration"] = "Debug";
#endif
    out["certificate_cells"] = J::array();
    for (auto id : r.channel) {
        const auto &cell = p.tree().node(id);
        const auto &t = p.tree().translations().node(cell.t);
        const auto &rotation = p.tree().rotations().node(cell.r);
        J tlo = J::array(), thi = J::array(), rlo = J::array(), rhi = J::array();
        for (auto x : t.box.lo)
            tlo.push_back(x.str());
        for (auto x : t.box.hi)
            thi.push_back(x.str());
        for (auto x : rotation.box.lo)
            rlo.push_back(x.str());
        for (auto x : rotation.box.hi)
            rhi.push_back(x.str());
        out["certificate_cells"].push_back({{"id", id},
                                            {"state", "FREE"},
                                            {"translation_min_exact", tlo},
                                            {"translation_max_exact", thi},
                                            {"rotation_chart", rotation.chart},
                                            {"rotation_min_exact", rlo},
                                            {"rotation_max_exact", rhi},
                                            {"all_rotations", cell.r == 0}});
    }
    if (include_leaves) {
        out["leaves"] = J::array();
        for (auto id : p.tree().leaves())
            out["leaves"].push_back({{"id", id},
                                     {"t", p.tree().node(id).t},
                                     {"r", p.tree().node(id).r},
                                     {"mark", int(p.marks()[id])}});
    }
    return out.dump(2);
}
CanonicalWaypoint sample_path(const SSSPlanner &p, double fraction) {
    const auto &r = p.result();
    if (r.status != PlanStatus::Path || r.waypoints.empty())
        throw std::runtime_error("no certified path to play");
    std::vector<const SegmentCertificate *> segments;
    for (const auto &s : r.segments)
        if (!s.chart_identification)
            segments.push_back(&s);
    if (segments.empty())
        return r.waypoints.front();
    double scaled = std::clamp(fraction, 0.0, 1.0) * segments.size();
    auto index = std::min(std::size_t(scaled), segments.size() - 1);
    double local = index + 1 == segments.size() && fraction >= 1 ? 1 : scaled - index;
    std::ostringstream number;
    number.precision(17);
    number << std::fixed << local;
    auto t = ExactDecimal::parse(number.str()), one = D("1");
    const auto &s = *segments[index];
    const auto &a = r.waypoints[s.from];
    const auto &b = r.waypoints[s.to];
    CanonicalWaypoint out;
    out.chart = a.chart;
    for (int k = 0; k < 3; ++k)
        out.translation[k] = a.translation[k] * (one - t) + b.translation[k] * t;
    if (!p.tree().node(s.free_cell).r) {
        ExactDecimal dot;
        for (int k = 0; k < 4; ++k)
            dot = dot + a.quaternion[k] * b.quaternion[k];
        auto sign = dot.sign() < 0 ? D("-1") : D("1");
        for (int k = 0; k < 4; ++k)
            out.quaternion[k] = a.quaternion[k] * (one - t) + b.quaternion[k] * sign * t;
    }

    else
        for (int k = 0; k < 4; ++k)
            out.quaternion[k] = a.quaternion[k] * (one - t) + b.quaternion[k] * t;
    return out;
}
} // namespace paper_sss
