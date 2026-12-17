#pragma once
#include "paper_sss/scene.hpp"
#include <deque>
#include <limits>
#include <optional>
#include <map>
#include <unordered_map>
#include "paper_sss/detail/tree_storage.hpp"
namespace paper_sss {
using NodeId = std::size_t;
constexpr NodeId no_node = std::numeric_limits<NodeId>::max();
struct Direction {
    int axis = 0, sign = 1;
};
struct DecimalBox {
    std::vector<ExactDecimal> lo, hi;
};
struct Ratio {
    ExactDecimal numerator, denominator;
    Ratio(ExactDecimal n = {}, ExactDecimal d = ExactDecimal::parse("1"));
    friend Ratio operator+(const Ratio &, const Ratio &);
    friend Ratio operator-(const Ratio &, const Ratio &);
    friend Ratio operator*(const Ratio &, const Ratio &);
    friend Ratio operator/(const Ratio &, const Ratio &);
    friend bool operator<(const Ratio &, const Ratio &);
    friend bool operator==(const Ratio &, const Ratio &);
};
struct AtlasPoint {
    int chart;
    std::array<Ratio, 4> coordinates;
};
std::vector<AtlasPoint> exact_atlas(const std::array<ExactDecimal, 4> &homogeneous_quaternion);
std::array<std::array<Ratio, 3>, 3>
exact_rotation_matrix(const std::array<ExactDecimal, 4> &homogeneous_quaternion);
struct TemplateNode {
    NodeId id, parent = no_node;
    int chart = -2;
    unsigned level = 0, child_code = 0;
    DecimalBox box;
    detail::ChildRange children;
    bool leaf() const {
        return children.empty();
    }
};
// chart=-2 translation; chart=-1 the SO3 whole root; charts 0..3 fix their coordinate to -1.
class TemplateTree {
    detail::StableBlocks<TemplateNode> nodes_;
    bool rotational_;
    std::array<NodeId, 4> chart_roots_{no_node, no_node, no_node, no_node};
    mutable detail::PrincipalCache principal_cache_;
    std::vector<std::size_t> level_nodes_{1}, level_leaves_{1};
    std::size_t generation_ = 0;
    std::optional<std::pair<int, DecimalBox>> cousin_address(NodeId, Direction) const;
    NodeId exact_node(int, const DecimalBox &, unsigned) const;

  public:
    explicit TemplateTree(const std::array<Vec3, 2> &domain);
    TemplateTree();
    const TemplateNode &node(NodeId i) const {
        return nodes_.at(i);
    }
    std::size_t size() const {
        return nodes_.size();
    }
    bool rotational() const {
        return rotational_;
    }
    const detail::ChildRange &split(NodeId);
    unsigned maximum_depth() const {
        return unsigned(level_nodes_.size() - 1);
    }
    std::size_t cut_size(unsigned depth) const;
    std::size_t principal_cache_bytes() const {
        return principal_cache_.bytes();
    }
    NodeId principal(NodeId, Direction) const;
    Direction reverse(NodeId, Direction) const;
    bool facet_neighbor(NodeId, NodeId, Direction) const;
    bool overlaps(NodeId, NodeId) const; // Full-dimensional overlap, not merely boundary contact.
    std::vector<NodeId> neighbors(NodeId, Direction) const;
    std::vector<NodeId> leaves() const;
    ExactDecimal width(NodeId) const;
};
enum class SplitSide { Translation, Rotation };
struct ProductNode {
    NodeId id, t, r, parent = no_node;
    detail::ChildRange children;
    bool leaf() const {
        return children.empty();
    }
};
class ProductTree {
    TemplateTree translations_, rotations_;
    detail::StableBlocks<ProductNode> nodes_;
    std::unordered_map<std::pair<NodeId, NodeId>, NodeId, detail::NodePairHash> materialized_;
    mutable detail::PrincipalCache principal_cache_;

  public:
    explicit ProductTree(const std::array<Vec3, 2> &domain);
    const ProductNode &node(NodeId i) const {
        return nodes_.at(i);
    }
    const TemplateTree &translations() const {
        return translations_;
    }
    const TemplateTree &rotations() const {
        return rotations_;
    }
    std::size_t size() const {
        return nodes_.size();
    }
    SplitSide tr_rule(NodeId) const;
    const detail::ChildRange &split(NodeId, SplitSide);
    std::vector<NodeId> overlapping_translation_leaves(const std::array<Vec3, 2> &) const;
    std::size_t principal_cache_bytes() const {
        return principal_cache_.bytes() + translations_.principal_cache_bytes() +
               rotations_.principal_cache_bytes();
    }
    NodeId principal(NodeId, Direction) const;
    bool facet_neighbor(NodeId, NodeId, Direction) const;
    std::vector<NodeId> all_neighbors(NodeId) const;
    std::vector<NodeId> leaves() const;
};
} // namespace paper_sss
