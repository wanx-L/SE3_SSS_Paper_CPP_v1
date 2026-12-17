#pragma once
#include "paper_sss/obstacle_geometry.hpp"
#include <memory>
#include <string_view>
#include "paper_sss/pyramid_query.hpp"
namespace paper_sss {
enum class SoftState { Free, Stuck, Mixed, Unresolved };
SoftState classify_origin_box(const DecimalBox &, const ObstacleGeometry &);
struct CellClassification {
    NodeId node = no_node;
    SoftState state = SoftState::Unresolved;
    std::vector<std::size_t> retained_features;
    std::size_t features_checked = 0;
    bool inherited_pure_state = false;
    std::string_view reason;
    std::shared_ptr<const std::string> error_reason;
};
class SoftClassifier {
    const ProductTree &tree_;
    FootprintBuilder footprints_;
    std::shared_ptr<const ObstacleGeometry> obstacles_;
    detail::PagedCache<CellClassification> cache_;
    std::map<NodeId, SoftState> origin_cache_;

  public:
    SoftClassifier(const ProductTree &, const Scene &,
                   std::shared_ptr<const ObstacleGeometry> geometry = {});
    const CellClassification &classify(NodeId);
    SoftState classify_origin(NodeId translation);
    SoftState cached_origin(NodeId translation) const;
    const ObstacleGeometry &obstacles() const {
        return *obstacles_;
    }
    std::size_t cached_cells() const {
        return cache_.size();
    }
    std::size_t cache_storage_bytes() const {
        return cache_.bytes();
    }
    void release_cache() {
        cache_ = decltype(cache_){};
        footprints_.release_cache();
    }
};
struct ExactPoseCollision {
    bool colliding = false;
    std::size_t features_checked = 0;
    std::string reason, source;
};
// Exact finite-decimal homogeneous quaternion only; legacy angle enclosures are not exact poses.
ExactPoseCollision exact_pose_collision(const ObstacleGeometry &, const Vec3 &,
                                        const std::array<ExactDecimal, 4> &quaternion,
                                        const ExactDecimal &robot_leg);
const char *soft_state_name(SoftState);
std::string classification_report(const CellClassification &, const SoftClassifier &);
} // namespace paper_sss
