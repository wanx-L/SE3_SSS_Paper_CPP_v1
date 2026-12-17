#pragma once
#include "paper_sss/configuration.hpp"
#include <atomic>
#include <chrono>
#include <functional>
#include <queue>
#include <unordered_map>
#include "paper_sss/detail/query_profile.hpp"
namespace paper_sss {
enum class PlanStatus {
    Ready,
    Running,
    Path,
    NoPathAtResolution,
    EndpointBlocked,
    BudgetExhausted,
    TimeBudgetExhausted,
    Cancelled,
    NumericUnresolved,
    InputError,
    InternalError
};
enum class CellMark { Unknown, Free, Stuck, Mixed, Small, Unresolved };
struct PlanOptions {
    std::uint64_t max_nodes = 0;
    double max_seconds = 0;
    bool use_point_filter = true;
};
struct CanonicalWaypoint {
    Vec3 translation;
    std::array<ExactDecimal, 4> quaternion;
    int chart = 0;
    int endpoint = -1;
};
struct SegmentCertificate {
    std::size_t from = 0, to = 0;
    NodeId free_cell = no_node;
    bool chart_identification = false;
    NodeId across_cell = no_node;
};
struct SearchDiagnostics {
    struct SlowCell {
        NodeId id;
        double seconds;
        std::size_t features;
        bool completed;
    };
    detail::QueryProfile geometry;
    std::vector<SlowCell> slow_cells;
    std::string stopped_phase = "not_started";
    double classification_seconds = 0, neighbor_seconds = 0, heuristic_seconds = 0,
           start_seconds = 0, goal_seconds = 0;
    std::uint64_t classifications = 0, features_checked = 0, neighbor_queries = 0, T_splits = 0,
                  R_splits = 0;
    std::uint64_t point_checks = 0, point_pruned = 0, o_uf_rebuilds = 0, o_channels = 0,
                  first_o_channel_boxes = 0, initial_o_splits = 0;
    double first_o_channel_seconds = 0;
    std::array<std::uint64_t, 6> leaf_marks{};
    bool start_free = false, goal_free = false;
    std::size_t start_component_cells = 0, goal_component_cells = 0;
    std::map<std::pair<unsigned, int>, std::array<std::uint64_t, 6>> leaf_depths;
};
struct PlanResult {
    PlanStatus status = PlanStatus::Ready;
    std::string reason;
    std::vector<NodeId> channel;
    std::vector<CanonicalWaypoint> waypoints;
    std::vector<SegmentCertificate> segments;
    std::uint64_t expansions = 0;
    double seconds = 0;
    SearchDiagnostics diagnostics;
};
struct PlanProgress {
    std::size_t nodes = 0, queued = 0;
    std::uint64_t expansions = 0;
    double seconds = 0;
    PlanStatus status = PlanStatus::Running;
    std::string phase;
};
class SSSPlanner {
    Scene scene_;
    ProductTree tree_;
    SoftClassifier classifier_;
    PlanOptions options_;
    PoseEnclosure start_, goal_;
    std::vector<CellMark> marks_;
    std::vector<NodeId> uf_, bfs_parent_;
    std::vector<unsigned char> rank_, waiting_;
    std::vector<std::uint64_t> tickets_;
    std::vector<std::vector<NodeId>> graph_;
    std::vector<std::array<std::uint32_t, 6>> translation_own_, translation_subtree_;
    void account_translation(NodeId, CellMark, int);
    void set_mark(NodeId, CellMark);
    struct Entry {
        int frontier;
        double score;
        std::uint64_t age, ticket;
        NodeId id;
    };
    struct Worse {
        bool operator()(const Entry &a, const Entry &b) const {
            return a.frontier != b.frontier ? a.frontier > b.frontier
                   : a.score != b.score     ? a.score > b.score
                                            : a.age > b.age;
        }
    };
    std::priority_queue<Entry, std::vector<Entry>, Worse> queue_;
    std::deque<NodeId> fifo_;
    NodeId start_box_ = no_node, goal_box_ = no_node;
    std::size_t queued_ = 0;
    std::uint64_t sequence_ = 0, pops_ = 0;
    PlanResult result_;
    std::atomic_bool cancel_{false};
    std::chrono::steady_clock::time_point began_, last_progress_;
    std::function<void(const PlanProgress &)> progress_;
    void resize();
    NodeId find(NodeId);
    void unite(NodeId, NodeId);
    bool eligible(NodeId) const;
    std::vector<NodeId> start_distance_, goal_distance_;
    double priority_score(NodeId);
    void refresh_component_distances();
    void refresh_priorities(decltype(queue_) &heap, bool global);
    void enqueue(NodeId, bool promotion = false);
    void compact_queue();
    void release_search_storage();
    void collect_diagnostics();
    void record_classification(NodeId, double, std::size_t, bool);
    std::vector<NodeId> measured_neighbors(NodeId);
    NodeId pop();
    void evaluate(NodeId);
    std::unordered_map<NodeId, SoftState> point_states_;
    SoftState point_state(NodeId);
    enum class OriginGraph { AfterAob, Certified, Potential };
    std::vector<NodeId> find_o_channel(OriginGraph mode = OriginGraph::AfterAob);
    std::vector<NodeId> search_origin();
    void refine_channel(const std::vector<NodeId> &);
    bool initialize_search();
    void search_frontier();
    bool expand(NodeId);
    bool expand(NodeId, std::deque<NodeId> *channel_queue);
    NodeId locate(const PoseEnclosure &) const;
    bool initialize_endpoint(const PoseEnclosure &, NodeId &, const char *);
    void report_progress(bool force = false);
    void extract_path();

  public:
    SSSPlanner(Scene, PlanOptions = {}, std::shared_ptr<const ObstacleGeometry> geometry = {});
    const PlanResult &run(std::function<void(const PlanProgress &)> progress = {});
    void cancel() {
        cancel_ = true;
    }
    const ProductTree &tree() const {
        return tree_;
    }
    const Scene &scene() const {
        return scene_;
    }
    const std::vector<CellMark> &marks() const {
        return marks_;
    }
    const PoseEnclosure &start() const {
        return start_;
    }
    const PoseEnclosure &goal() const {
        return goal_;
    }
    const PlanResult &result() const {
        return result_;
    }
    const PlanOptions &options() const {
        return options_;
    }
    unsigned translation_mask(NodeId, bool subtree) const;
    SoftState displayed_origin(NodeId translation) const {
        return classifier_.cached_origin(translation);
    }
    bool validate_path(std::string *error = nullptr) const;
};
const char *plan_status_name(PlanStatus);
std::string plan_report(const SSSPlanner &, bool include_leaves = false);
CanonicalWaypoint sample_path(const SSSPlanner &, double fraction);
std::pair<CanonicalWaypoint, CanonicalWaypoint> shared_facet_portal(const ProductTree &, NodeId,
                                                                    NodeId);
} // namespace paper_sss
