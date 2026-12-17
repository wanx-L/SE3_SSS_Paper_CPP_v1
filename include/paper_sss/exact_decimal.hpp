#pragma once
#include <string>
#include <string_view>
#include <cstdint>
#include <utility>
namespace paper_sss {
// Exact finite-decimal ring. No division, square roots, trigonometry or floating tolerance.
class ExactDecimal {
    bool negative_ = false;
    std::string digits_ = "0";
    int scale_ = 0;
    void normalize();

  public:
    ExactDecimal() = default;
    static ExactDecimal parse(std::string_view text);
    std::string str() const;
    bool zero() const noexcept {
        return digits_ == "0";
    }
    int sign() const noexcept {
        return zero() ? 0 : negative_ ? -1 : 1;
    }
    std::uint64_t unsigned_integer() const;
    friend ExactDecimal operator+(const ExactDecimal &, const ExactDecimal &);
    friend ExactDecimal operator-(const ExactDecimal &, const ExactDecimal &);
    friend ExactDecimal operator-(ExactDecimal);
    friend ExactDecimal operator*(const ExactDecimal &, const ExactDecimal &);
    friend bool operator==(const ExactDecimal &, const ExactDecimal &);
    friend bool operator<(const ExactDecimal &, const ExactDecimal &);
};
// Exact optional reduction of a finite-decimal fraction; retains resource-safe form.
std::pair<ExactDecimal, ExactDecimal> reduce_decimal_fraction(const ExactDecimal &,
                                                              const ExactDecimal &);
// Outward-rounded a/b on the decimal grid 10^-places; throws on zero divisor.
std::pair<ExactDecimal, ExactDecimal>
decimal_quotient_bounds(const ExactDecimal &, const ExactDecimal &, unsigned places);
inline bool operator!=(const ExactDecimal &a, const ExactDecimal &b) {
    return !(a == b);
}
inline bool operator>(const ExactDecimal &a, const ExactDecimal &b) {
    return b < a;
}
inline bool operator<=(const ExactDecimal &a, const ExactDecimal &b) {
    return !(b < a);
}
} // namespace paper_sss
