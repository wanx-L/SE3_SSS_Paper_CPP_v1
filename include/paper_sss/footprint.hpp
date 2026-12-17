#pragma once
#include "paper_sss/rotation_bounds.hpp"
#include <list>
namespace paper_sss {
using RationalPoint = std::array<Ratio, 3>;
struct ExactRadius {
    // Nonnegative value sqrt(first_squared) + sqrt(second_squared).
    Ratio first_squared, second_squared;
};
struct ExactBall {
    RationalPoint center;
    ExactRadius radius;
};
struct RotationFootprint {
    bool whole_rotation_space = false;
    std::array<std::array<RationalPoint, 8>, 2> clusters{};
    std::array<RationalPoint, 2> means{};
    Ratio shared_radius_squared;
};
struct ApproximateFootprint {
    NodeId product_node = no_node, translation_node = no_node, rotation_node = no_node;
    ExactDecimal robot_leg;
    RotationFootprint rotation;
    RationalPoint translation_center;
    Ratio translation_radius_squared;
    std::array<ExactBall, 3> hull_balls; // A, B, O; always retained, even if redundant.
    bool single_ball = false;            // Proven equal centers of A/B/O; A and B radii dominate O.
    bool origin_ball_redundant = false; // Proven containment in A or B (sufficient, not necessary).
};
// Appendix E.1: the represented set is the INTERSECTION of these ancestor hulls.
// This is a symbolic set expression, not a computed mesh or a collision result.
struct ReducedFootprint {
    std::vector<ApproximateFootprint> ancestor_hulls;
};
RationalPoint rational_point(const Vec3 &);
Ratio squared_distance(const RationalPoint &, const RationalPoint &);
std::array<RationalPoint, 3> exact_robot_triangle(const Vec3 &translation,
                                                  const std::array<ExactDecimal, 4> &quaternion,
                                                  const ExactDecimal &robot_leg);
RotationFootprint rotation_footprint(const TemplateNode &, const ExactDecimal &robot_leg);
DecimalInterval sqrt_ratio_bounds(const Ratio &, unsigned precision = 32);
DecimalInterval radius_bounds(const ExactRadius &, unsigned precision = 32);
DecimalInterval footprint_support_bounds(const ApproximateFootprint &, const Vec3 &direction,
                                         unsigned precision = 32);
// Builder lifetime must be shorter than its tree. Immutable template node IDs allow R-cache reuse.
class FootprintBuilder {
    const ProductTree &tree_;
    ExactDecimal leg_;
    std::map<NodeId, RotationFootprint> rotation_cache_;
    std::list<NodeId> rotation_order_;
    std::map<NodeId, std::list<NodeId>::iterator> rotation_positions_;

  public:
    FootprintBuilder(const ProductTree &, ExactDecimal robot_leg);
    ApproximateFootprint build(NodeId);
    ReducedFootprint build_reduced(NodeId);
    std::size_t cached_rotations() const {
        return rotation_cache_.size();
    }
    static constexpr std::size_t rotation_cache_limit = 1024;
    void release_cache() {
        rotation_cache_.clear();
        rotation_positions_.clear();
        rotation_order_.clear();
    }
};
std::string footprint_report(const ApproximateFootprint &);
} // namespace paper_sss
