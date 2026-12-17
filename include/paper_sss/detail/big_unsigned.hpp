#pragma once
#include <algorithm>
#include "paper_sss/detail/computation_control.hpp"
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
namespace paper_sss {
namespace detail {
// Positive integer arithmetic, radix 10^9. No float, external DLL, or changed precision.
class BigUnsigned {
    static constexpr std::uint64_t base = 1000000000ULL;
    std::vector<std::uint32_t> v_{0};
    void trim() {
        while (v_.size() > 1 && !v_.back())
            v_.pop_back();
    }

  public:
    BigUnsigned() = default;
    explicit BigUnsigned(const std::string &s) {
        v_.clear();
        for (std::size_t end = s.size(); end;) {
            auto begin = end > 9 ? end - 9 : 0;
            std::uint32_t x = 0;
            for (auto i = begin; i < end; ++i)
                x = x * 10 + unsigned(s[i] - '0');
            v_.push_back(x);
            end = begin;
        }
        if (v_.empty())
            v_.push_back(0);
        trim();
    }
    bool zero() const {
        return v_.size() == 1 && !v_[0];
    }
    int compare(const BigUnsigned &b) const {
        if (v_.size() != b.v_.size())
            return v_.size() < b.v_.size() ? -1 : 1;
        for (std::size_t i = v_.size(); i-- > 0;)
            if (v_[i] != b.v_[i])
                return v_[i] < b.v_[i] ? -1 : 1;
        return 0;
    }
    std::string str() const {
        std::ostringstream s;
        s << v_.back();
        for (std::size_t i = v_.size() - 1; i-- > 0;)
            s << std::setw(9) << std::setfill('0') << v_[i];
        return s.str();
    }
    BigUnsigned times(std::uint32_t b) const {
        BigUnsigned out;
        out.v_.assign(v_.size() + 1, 0);
        std::uint64_t carry = 0;
        for (std::size_t i = 0; i < v_.size(); ++i) {
            auto x = std::uint64_t(v_[i]) * b + carry;
            out.v_[i] = std::uint32_t(x % base);
            carry = x / base;
        }
        out.v_.back() = std::uint32_t(carry);
        out.trim();
        return out;
    }
    BigUnsigned multiply(const BigUnsigned &b) const {
        BigUnsigned out;
        out.v_.assign(v_.size() + b.v_.size() + 1, 0);
        for (std::size_t i = 0; i < v_.size(); ++i) {
            std::uint64_t carry = 0;
            for (std::size_t j = 0; j < b.v_.size() || carry; ++j) {
                auto x = std::uint64_t(out.v_[i + j]) + carry +
                         (j < b.v_.size() ? std::uint64_t(v_[i]) * b.v_[j] : 0);
                out.v_[i + j] = std::uint32_t(x % base);
                carry = x / base;
            }
        }
        out.trim();
        return out;
    }
    void subtract(const BigUnsigned &b) {
        if (compare(b) < 0)
            throw std::runtime_error("negative unsigned subtraction");
        std::int64_t borrow = 0;
        for (std::size_t i = 0; i < v_.size(); ++i) {
            auto x = std::int64_t(v_[i]) - borrow - (i < b.v_.size() ? b.v_[i] : 0);
            borrow = x < 0;
            if (borrow)
                x += std::int64_t(base);
            v_[i] = std::uint32_t(x);
        }
        trim();
    }
    BigUnsigned divide_small(std::uint32_t b) const {
        BigUnsigned out = *this;
        std::uint64_t rem = 0;
        for (std::size_t i = v_.size(); i-- > 0;) {
            auto x = rem * base + v_[i];
            out.v_[i] = std::uint32_t(x / b);
            rem = x % b;
        }
        out.trim();
        return out;
    }
    std::pair<BigUnsigned, BigUnsigned> divmod(const BigUnsigned &b) const {
        if (b.zero())
            throw std::runtime_error("zero unsigned divisor");
        if (compare(b) < 0)
            return {BigUnsigned(), *this};
        auto norm = std::uint32_t(base / (std::uint64_t(b.v_.back()) + 1));
        auto a = times(norm), den = b.times(norm);
        BigUnsigned quotient, remainder;
        quotient.v_.assign(a.v_.size(), 0);
        for (std::size_t i = a.v_.size(); i-- > 0;) {
            remainder.v_.insert(remainder.v_.begin(), a.v_[i]);
            remainder.trim();
            auto n = den.v_.size();
            std::uint64_t top = remainder.v_.size() > n ? remainder.v_[n] : 0;
            top = top * base + (remainder.v_.size() >= n ? remainder.v_[n - 1] : 0);
            auto estimate = std::uint32_t(std::min(base - 1, top / den.v_.back()));
            auto product = den.times(estimate);
            while (product.compare(remainder) > 0) {
                --estimate;
                product.subtract(den);
            }
            remainder.subtract(product);
            quotient.v_[i] = estimate;
        }
        quotient.trim();
        return {quotient, remainder.divide_small(norm)};
    }
    static BigUnsigned gcd(BigUnsigned a, BigUnsigned b) {
        while (!b.zero()) {
            computation_checkpoint();
            auto r = a.divmod(b).second;
            a = std::move(b);
            b = std::move(r);
        }
        return a;
    }
};
} // namespace detail
} // namespace paper_sss
