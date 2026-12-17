#pragma once
#include "paper_sss/collision_geometry.hpp"
namespace paper_sss {
enum class PointLocation { Outside, Inside, Boundary };
struct ObstacleFeature {
    Feature geometry;
    std::string source;
};
// Explicit semantics: union of closed meshes, even-odd filling inside each mesh.
// Open meshes and standalone named features are zero-thickness surface obstacles.
class ObstacleGeometry {
    std::vector<std::vector<Feature>> solids_;
    std::vector<ObstacleFeature> features_;
    std::vector<Feature> boundary_surfaces_;
    std::vector<DecimalBox> solid_boxes_;

  public:
    explicit ObstacleGeometry(const Scene &);
    const std::vector<ObstacleFeature> &features() const {
        return features_;
    }
    std::size_t solid_count() const {
        return solids_.size();
    }
    bool contains_box(const DecimalBox &) const;
    PointLocation locate(const RationalPoint &) const;
};
} // namespace paper_sss
