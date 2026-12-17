#pragma once
#include "paper_sss/soft_predicate.hpp"
namespace paper_sss {
struct ChartEnclosure {
    int chart = 0;
    std::array<DecimalInterval, 4> h;
};
struct PoseEnclosure {
    PoseInput source;
    std::vector<ChartEnclosure> charts;
    std::array<double, 4> display_quaternion{1, 0, 0, 0};
    std::string error;
};
PoseEnclosure represent_pose(const PoseInput &, unsigned precision = 64);
bool contains_pose(const ProductTree &, NodeId, const PoseEnclosure &);
const ChartEnclosure *pose_chart(const PoseEnclosure &, int chart);
std::array<ExactDecimal, 4> display_homogeneous(const PoseEnclosure &, int chart);
double approximate(const ExactDecimal &);
} // namespace paper_sss
