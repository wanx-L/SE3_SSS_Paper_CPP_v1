#pragma once
#include "paper_sss/footprint.hpp"
namespace paper_sss {
// a + b sqrt(radicand), with rational a,b and nonnegative rational radicand.
// Operations require the same field; exact sign also handles square radicands.
struct QuadraticNumber {
    Ratio a, b, radicand;
    QuadraticNumber(Ratio rational = {}, Ratio radical_coefficient = {}, Ratio root_squared = {});
    int sign() const;
    friend QuadraticNumber operator+(const QuadraticNumber &, const QuadraticNumber &);
    friend QuadraticNumber operator-(const QuadraticNumber &, const QuadraticNumber &);
    friend QuadraticNumber operator*(const QuadraticNumber &, const QuadraticNumber &);
    friend QuadraticNumber operator/(const QuadraticNumber &, const QuadraticNumber &);
};
struct Feature {
    std::vector<RationalPoint> vertices;
}; // Closed point, segment, triangle (1..3).
struct DistanceWitness {
    Ratio squared;
    RationalPoint first, second;
    std::string branch;
};
RationalPoint vector_add(const RationalPoint &, const RationalPoint &);
RationalPoint vector_subtract(const RationalPoint &, const RationalPoint &);
RationalPoint vector_scale(const RationalPoint &, const Ratio &);
Ratio vector_dot(const RationalPoint &, const RationalPoint &);
DistanceWitness feature_distance_squared(const Feature &, const Feature &);
// -1,0,+1 compares sqrt(squared_distance) with sqrt(a)+sqrt(b).
int compare_squared_to_radius(const Ratio &, const ExactRadius &);
bool separated_from_ball(const Feature &, const ExactBall &);
bool separated_from_capsule(const Feature &, const RationalPoint &, const RationalPoint &,
                            const ExactRadius &);
enum class IceCreamKind { Ball, Segment, TangentConeAndBall };
struct IceCreamGeometry {
    IceCreamKind kind = IceCreamKind::Ball;
    RationalPoint apex, ball_center, base_center;
    Ratio ball_radius_squared, base_radius_squared, center_distance_squared;
};
// Definition-based repair of Lemma 5.3.1, explicitly recorded in the work log.
IceCreamGeometry ice_cream_geometry(const RationalPoint &apex, const RationalPoint &center,
                                    const Ratio &radius_squared);
} // namespace paper_sss
