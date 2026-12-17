#pragma once
#include "paper_sss/collision_geometry.hpp"
namespace paper_sss {
struct IceCreamQueryTrace {
    std::size_t point_generators = 0, edge_crossing_roots = 0, edge_stationary_generators = 0;
    std::size_t parallel_generator_cases = 0, axis_point_cases = 0, facet_axis_tests = 0;
    std::string terminal;
};
// Exact Sep(feature, icc(v,o,sqrt(radius_squared))) > sqrt(threshold_squared).
// Production order follows Lemma 5.3.2 and Appendix D.3; all features are closed.
bool separated_from_ice_cream(const Feature &, const IceCreamGeometry &,
                              const Ratio &threshold_squared, IceCreamQueryTrace *trace = nullptr);
} // namespace paper_sss
