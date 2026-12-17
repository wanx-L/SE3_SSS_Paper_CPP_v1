#include "paper_sss/soft_predicate.hpp"
#include <nlohmann/json.hpp>
#include <numeric>
#include "paper_sss/detail/computation_control.hpp"
#include <stdexcept>
namespace paper_sss {
namespace {
ExactDecimal leg(const Scene &s) {
    if (!s.robot_leg)
        throw std::runtime_error("soft classifier requires robot leg");
    return *s.robot_leg;
}
} // namespace
SoftClassifier::SoftClassifier(const ProductTree &t, const Scene &s,
                               std::shared_ptr<const ObstacleGeometry> geometry)
    : tree_(t), footprints_(t, leg(s)),
      obstacles_(geometry ? std::move(geometry) : std::make_shared<ObstacleGeometry>(s)) {}
// O 是无体积的参考点。box 表示它可能出现的所有平移位置。
SoftState classify_origin_box(const DecimalBox &box, const ObstacleGeometry &obstacles) {
    if (obstacles.contains_box(box))
        return SoftState::Stuck;
    RationalPoint lo, hi, center;
    for (int axis = 0; axis < 3; ++axis) {
        lo[axis] = Ratio(box.lo[axis]);
        hi[axis] = Ratio(box.hi[axis]);
        center[axis] = Ratio((box.lo[axis] + box.hi[axis]) * ExactDecimal::parse("0.5"));
    }
    bool intersects_boundary = false;
    for (const auto &feature : obstacles.features()) {
        detail::computation_checkpoint();
        const auto &vertices = feature.geometry.vertices;
        bool disjoint = false;
        for (int axis = 0; axis < 3 && !disjoint; ++axis) {
            bool below = true, above = true;
            for (const auto &v : vertices) {
                below &= v[axis] < lo[axis];
                above &= hi[axis] < v[axis];
            }
            disjoint = below || above;
        }
        if (disjoint)
            continue;

        // Clip the closed obstacle feature against the six exact box halfspaces.
        auto polygon = vertices;
        for (int axis = 0; axis < 3 && !polygon.empty(); ++axis) {
            for (bool upper : {false, true}) {
                if (polygon.empty())
                    break;
                const auto &bound = upper ? hi[axis] : lo[axis];
                auto inside = [&](const RationalPoint &p) {
                    return upper ? !(bound < p[axis]) : !(p[axis] < bound);
                };
                std::vector<RationalPoint> clipped;
                auto previous = polygon.back();
                for (const auto &current : polygon) {
                    if (inside(previous) != inside(current)) {
                        const auto t = (bound - previous[axis]) / (current[axis] - previous[axis]);
                        clipped.push_back(vector_add(
                            previous, vector_scale(vector_subtract(current, previous), t)));
                    }
                    if (inside(current))
                        clipped.push_back(current);
                    previous = current;
                }
                polygon = std::move(clipped);
            }
        }
        if (!polygon.empty()) {
            intersects_boundary = true;
            break;
        }
    }
    if (intersects_boundary)
        return SoftState::Mixed;
    const auto location = obstacles.locate(center);
    if (location == PointLocation::Inside)
        return SoftState::Stuck;
    return location == PointLocation::Outside ? SoftState::Free : SoftState::Mixed;
}

SoftState SoftClassifier::classify_origin(NodeId translation) {
    if (auto it = origin_cache_.find(translation); it != origin_cache_.end())
        return it->second;
    return origin_cache_
        .emplace(translation,
                 classify_origin_box(tree_.translations().node(translation).box, *obstacles_))
        .first->second;
}

SoftState SoftClassifier::cached_origin(NodeId translation) const {
    auto it = origin_cache_.find(translation);
    return it == origin_cache_.end() ? SoftState::Unresolved : it->second;
}

// 先继承祖先的整盒结论，再尝试点 O 的碰撞证明，最后才计算完整三角形包络。
const CellClassification &SoftClassifier::classify(NodeId id) {
    if (auto existing = cache_.find(id))
        return *existing;
    CellClassification result;
    result.node = id;
    const auto &node = tree_.node(id);
    std::vector<std::size_t> input;
    if (node.parent != no_node) {
        const auto &parent = classify(node.parent);
        if (parent.state == SoftState::Free || parent.state == SoftState::Stuck) {
            result.state = parent.state;
            result.inherited_pure_state = true;
            result.reason = "pure ancestor: actual footprint inclusion";
            return cache_.insert(id, std::move(result));
        }
        input = parent.retained_features;
    } else {
        input.resize(obstacles_->features().size());
        std::iota(input.begin(), input.end(), std::size_t(0));
    }
    try {
        if (obstacles_->solid_count() && classify_origin(node.t) == SoftState::Stuck) {
            result.state = SoftState::Stuck;
            result.reason = "entire origin box inside a closed obstacle";
            return cache_.insert(id, std::move(result));
        }
        auto footprint = footprints_.build(id);
        FootprintCollisionQuery query(footprint);
        for (auto index : input) {
            ++result.features_checked;
            if (!query.separated(obstacles_->features().at(index).geometry))
                result.retained_features.push_back(index);
        }
        if (!result.retained_features.empty()) {
            result.state = SoftState::Mixed;
            result.reason = "retained conservative boundary-feature superset is nonempty";
        } else {
            auto location = obstacles_->locate(footprint.translation_center);
            if (location == PointLocation::Boundary) {
                result.state = SoftState::Unresolved;
                result.reason =
                    "invariant failure: anchor on an input surface with empty retained features";
                result.retained_features = input;
            } else {
                result.state =
                    location == PointLocation::Inside ? SoftState::Stuck : SoftState::Free;
                result.reason = "no retained boundary features; exact anchor containment";
            }
        }
    } catch (const std::runtime_error &e) {
        result.state = SoftState::Unresolved;
        result.error_reason = std::make_shared<const std::string>(e.what());
        result.reason = *result.error_reason;
        result.retained_features = input;
    }
    return cache_.insert(id, std::move(result));
}
ExactPoseCollision exact_pose_collision(const ObstacleGeometry &obstacles, const Vec3 &translation,
                                        const std::array<ExactDecimal, 4> &quaternion,
                                        const ExactDecimal &robot_leg) {
    auto robot = exact_robot_triangle(translation, quaternion, robot_leg);
    Feature triangle{{robot[0], robot[1], robot[2]}};
    ExactPoseCollision out;
    auto location = obstacles.locate(robot[0]);
    if (location == PointLocation::Inside) {
        out.colliding = true;
        out.reason = "robot origin is inside solid or on input surface";
        return out;
    }
    for (const auto &feature : obstacles.features()) {
        ++out.features_checked;
        if (!feature_distance_squared(triangle, feature.geometry).squared.numerator.sign()) {
            out.colliding = true;
            out.reason = feature.source;
            out.source = feature.source;
            return out;
        }
    }
    out.reason = "exact filled robot triangle is disjoint from obstacle boundary and origin is "
                 "outside solids";
    return out;
}
const char *soft_state_name(SoftState state) {
    switch (state) {
    case SoftState::Free:
        return "FREE";
    case SoftState::Stuck:
        return "STUCK";
    case SoftState::Mixed:
        return "MIXED";
    default:
        return "UNRESOLVED";
    }
}
std::string classification_report(const CellClassification &c, const SoftClassifier &classifier) {
    nlohmann::json report = {
        {"method", "paper_5.3.3_four_queries_and_D.3_boundary_reduction"},
        {"planner_available", false},
        {"cell_classification_available", true},
        {"node", c.node},
        {"state", soft_state_name(c.state)},
        {"features_checked_here", c.features_checked},
        {"retained_feature_count", c.retained_features.size()},
        {"input_feature_count", classifier.obstacles().features().size()},
        {"closed_solid_count", classifier.obstacles().solid_count()},
        {"inherited_pure_state", c.inherited_pure_state},
        {"cached_cells", classifier.cached_cells()},
        {"reason", c.reason},
        {"feature_set_semantics",
         "conservative_superset_for_ancestor_intersection;not_exact_common_intersection"},
        {"obstacle_semantics", "closed_mesh_even_odd_union;open_mesh_and_named_features_surface"}};
    report["retained_sources"] = nlohmann::json::array();
    for (auto index : c.retained_features)
        report["retained_sources"].push_back(classifier.obstacles().features().at(index).source);
    return report.dump();
}
} // namespace paper_sss
