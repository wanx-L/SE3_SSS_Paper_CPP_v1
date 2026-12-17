#pragma once
#include "paper_sss/subdivision.hpp"
namespace paper_sss {
struct DecimalInterval {
    ExactDecimal lo, hi;
};
struct RotationBounds {
    unsigned precision;
    std::array<DecimalInterval, 4> quaternion;
    std::vector<int> possible_charts; // Conservative candidates; NOT certified chart membership.
    std::vector<int> certified_charts;
    bool chart_membership_resolved = false;
};
// Legacy convention is Rx(theta) Rz(phi) Rx(xi), in degrees, NOT XYZ Euler.
// Outward rounding and bounded Taylor remainders; no epsilon-based decisions.
std::string rotation_bounds_report(const PoseInput &, unsigned precision = 32);
RotationBounds enclose_rotation(const PoseInput &, unsigned precision = 32);
} // namespace paper_sss
