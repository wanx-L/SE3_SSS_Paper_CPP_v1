#pragma once
#include "paper_sss/ice_cream_query.hpp"
namespace paper_sss {
// a+b sqrt(outer_squared), where a,b belong to one shared rational quadratic field.
struct BiquadraticNumber {
    QuadraticNumber a, b;
    Ratio outer_squared;
    BiquadraticNumber(QuadraticNumber rational_part = {}, QuadraticNumber radical_part = {},
                      Ratio outer = {});
    int sign() const;
    friend BiquadraticNumber operator+(const BiquadraticNumber &, const BiquadraticNumber &);
    friend BiquadraticNumber operator-(const BiquadraticNumber &, const BiquadraticNumber &);
    friend BiquadraticNumber operator*(const BiquadraticNumber &, const BiquadraticNumber &);
};
using BiquadraticPoint = std::array<BiquadraticNumber, 3>;
struct PyramidGeometry {
    bool active = false;
    Ratio inner_squared, outer_squared;
    std::array<BiquadraticPoint, 6> vertices;
};
// Appendix D.1.3: the three parallel tangent segments, expressed in translated coordinates.
PyramidGeometry footprint_pyramid(const ApproximateFootprint &);
bool separated_from_pyramid(const Feature &, const PyramidGeometry &);
struct FootprintQueryTrace {
    bool single_ball = false, capsule_only = false, pyramid_active = false;
    unsigned subqueries = 0;
    std::string terminal;
    IceCreamQueryTrace ice_cream_a, ice_cream_b;
};
class FootprintCollisionQuery {
    ApproximateFootprint footprint_;
    RationalPoint a_, b_;
    IceCreamGeometry ice_a_, ice_b_;
    bool single_ = false, capsule_ = false;
    std::optional<PyramidGeometry> pyramid_;

  public:
    explicit FootprintCollisionQuery(const ApproximateFootprint &);
    bool separated(const Feature &, FootprintQueryTrace *trace = nullptr);
};
// Theorem 5.3.3: two icc queries, an AB capsule query, and the Pyramid query.
bool separated_from_footprint(const Feature &, const ApproximateFootprint &,
                              FootprintQueryTrace *trace = nullptr);
} // namespace paper_sss
