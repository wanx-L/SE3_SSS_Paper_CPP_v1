#include "paper_sss/exact_decimal.hpp"
#include "paper_sss/detail/big_unsigned.hpp"
#include <algorithm>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <vector>
#include <numeric>
namespace paper_sss {
namespace {
constexpr int max_digits = 16384, max_exponent = 4096;
std::string trim(std::string x) {
    const auto i = x.find_first_not_of('0');
    return i == std::string::npos ? "0" : x.substr(i);
}
int magnitude(const std::string &a, const std::string &b) {
    if (a.size() != b.size())
        return a.size() < b.size() ? -1 : 1;
    return a == b ? 0 : a < b ? -1 : 1;
}
std::string add_digits(std::string a, std::string b) {
    std::string out;
    int carry = 0;
    std::size_t i = a.size(), j = b.size();
    while (i || j || carry) {
        int n = carry + (i ? a[--i] - '0' : 0) + (j ? b[--j] - '0' : 0);
        out.push_back(char('0' + n % 10));
        carry = n / 10;
    }
    std::reverse(out.begin(), out.end());
    return out;
}
std::string sub_digits(const std::string &a, const std::string &b) {
    std::string out;
    int borrow = 0;
    std::size_t i = a.size(), j = b.size();
    while (i) {
        int n = a[--i] - '0' - borrow - (j ? b[--j] - '0' : 0);
        borrow = n < 0;
        if (borrow)
            n += 10;
        out.push_back(char('0' + n));
    }
    std::reverse(out.begin(), out.end());
    return trim(out);
}
void size_check(std::size_t n) {
    if (n > max_digits)
        throw std::runtime_error(
            "exact-decimal resource limit: more than 16384 coefficient digits");
}
} // namespace
void ExactDecimal::normalize() {
    digits_ = trim(digits_);
    if (zero()) {
        negative_ = false;
        scale_ = 0;
        return;
    }
    while (digits_.size() > 1 && digits_.back() == '0') {
        digits_.pop_back();
        --scale_;
    }
    if (scale_ < -max_exponent || scale_ > max_exponent)
        throw std::runtime_error("exact-decimal exponent resource limit (+/-4096)");
    size_check(digits_.size());
}
ExactDecimal ExactDecimal::parse(std::string_view t) {
    if (t.empty() || t.size() > 20000)
        throw std::runtime_error("empty or oversized decimal token");
    ExactDecimal out;
    std::size_t p = 0;
    if (t[p] == '+' || t[p] == '-') {
        out.negative_ = t[p] == '-';
        if (++p == t.size())
            throw std::runtime_error("decimal sign without digits");
    }
    std::string digits;
    int fraction = 0;
    bool dot = false, seen = false;
    while (p < t.size() && t[p] != 'e' && t[p] != 'E') {
        char c = t[p++];
        if (c == '.' && !dot) {
            dot = true;
            continue;
        }
        if (c < '0' || c > '9')
            throw std::runtime_error("invalid decimal token: " + std::string(t));
        seen = true;
        digits.push_back(c);
        if (dot)
            ++fraction;
    }
    if (!seen)
        throw std::runtime_error("decimal has no digits");
    int exponent = 0;
    if (p < t.size()) {
        ++p;
        bool minus = false;
        if (p < t.size() && (t[p] == '+' || t[p] == '-'))
            minus = t[p++] == '-';
        if (p == t.size())
            throw std::runtime_error("missing exponent");
        for (; p < t.size(); ++p) {
            if (t[p] < '0' || t[p] > '9' || exponent > max_exponent)
                throw std::runtime_error("invalid or excessive exponent");
            exponent = exponent * 10 + t[p] - '0';
        }
        if (exponent > max_exponent)
            throw std::runtime_error("exponent exceeds 4096");
        if (minus)
            exponent = -exponent;
    }
    out.digits_ = std::move(digits);
    out.scale_ = fraction - exponent;
    out.normalize();
    return out;
}
std::string ExactDecimal::str() const {
    if (zero())
        return "0";
    std::string out = negative_ ? "-" : "";
    out += digits_;
    if (scale_ != 0)
        out += "e" + std::to_string(-scale_);
    return out;
}
ExactDecimal operator-(ExactDecimal a) {
    if (!a.zero())
        a.negative_ = !a.negative_;
    return a;
}
ExactDecimal operator+(const ExactDecimal &a, const ExactDecimal &b) {
    ExactDecimal out;
    out.scale_ = std::max(a.scale_, b.scale_);
    std::string x = a.digits_, y = b.digits_;
    size_check(x.size() + std::size_t(out.scale_ - a.scale_));
    size_check(y.size() + std::size_t(out.scale_ - b.scale_));
    x.append(std::size_t(out.scale_ - a.scale_), '0');
    y.append(std::size_t(out.scale_ - b.scale_), '0');
    if (a.negative_ == b.negative_) {
        out.digits_ = add_digits(x, y);
        out.negative_ = a.negative_;
    } else {
        int c = magnitude(trim(x), trim(y));
        out.digits_ = c >= 0 ? sub_digits(x, y) : sub_digits(y, x);
        out.negative_ = c >= 0 ? a.negative_ : b.negative_;
    }
    out.normalize();
    return out;
}
ExactDecimal operator-(const ExactDecimal &a, const ExactDecimal &b) {
    return a + (-b);
}
ExactDecimal operator*(const ExactDecimal &a, const ExactDecimal &b) {
    if (a.zero() || b.zero())
        return {};
    size_check(a.digits_.size() + b.digits_.size());
    ExactDecimal out;
    out.digits_ = detail::BigUnsigned(a.digits_).multiply(detail::BigUnsigned(b.digits_)).str();
    out.scale_ = a.scale_ + b.scale_;
    out.negative_ = a.negative_ != b.negative_;
    out.normalize();
    return out;
}

bool operator==(const ExactDecimal &a, const ExactDecimal &b) {
    return a.negative_ == b.negative_ && a.scale_ == b.scale_ && a.digits_ == b.digits_;
}
bool operator<(const ExactDecimal &a, const ExactDecimal &b) {
    return (a - b).sign() < 0;
}
std::uint64_t ExactDecimal::unsigned_integer() const {
    if (negative_ || scale_ > 0)
        throw std::runtime_error("expected unsigned integer");
    std::string x = digits_;
    if (x.size() + std::size_t(-scale_) > 20)
        throw std::runtime_error("unsigned integer overflow");
    x.append(std::size_t(-scale_), '0');
    std::uint64_t n = 0;
    for (char c : x) {
        unsigned d = unsigned(c - '0');
        if (n > (std::numeric_limits<std::uint64_t>::max() - d) / 10)
            throw std::runtime_error("unsigned integer overflow");
        n = n * 10 + d;
    }
    return n;
}
std::pair<ExactDecimal, ExactDecimal>
decimal_quotient_bounds(const ExactDecimal &a, const ExactDecimal &b, unsigned places) {
    if (b.zero())
        throw std::runtime_error("zero decimal divisor");
    if (places > 512)
        throw std::runtime_error("decimal division precision exceeds 512 places");
    auto parts = [](const ExactDecimal &x) {
        auto s = (x.sign() < 0 ? -x : x).str();
        auto e = s.find('e');
        int power = e == std::string::npos ? 0 : std::stoi(s.substr(e + 1));
        return std::make_pair(s.substr(0, e), power);
    };
    auto x = parts(a), y = parts(b);
    int shift = x.second - y.second + int(places);
    if (shift >= 0)
        x.first.append(std::size_t(shift), '0');
    else
        y.first.append(std::size_t(-shift), '0');
    size_check(x.first.size());
    size_check(y.first.size());
    auto division = detail::BigUnsigned(x.first).divmod(detail::BigUnsigned(y.first));
    auto quot = division.first.str(), rem = division.second.str();
    auto low = ExactDecimal::parse(quot + "e-" + std::to_string(places));
    auto high = rem == "0" ? low : low + ExactDecimal::parse("1e-" + std::to_string(places));
    if (a.sign() * b.sign() < 0)
        return {-high, -low};
    return {low, high};
}

std::pair<ExactDecimal, ExactDecimal> reduce_decimal_fraction(const ExactDecimal &n,
                                                              const ExactDecimal &d) {
    if (d.sign() <= 0)
        throw std::runtime_error("fraction reduction expects positive denominator");
    if (n.zero())
        return {{}, ExactDecimal::parse("1")};
    auto parts = [](const ExactDecimal &v) {
        auto s = (v.sign() < 0 ? -v : v).str();
        auto e = s.find('e');
        return std::make_pair(s.substr(0, e),
                              e == std::string::npos ? 0 : std::stoi(s.substr(e + 1)));
    };
    auto a = parts(n), b = parts(d);
    int shift = a.second - b.second;
    if (std::abs(shift) > 4096 || a.first.size() + std::size_t(std::max(shift, 0)) > 16384 ||
        b.first.size() + std::size_t(std::max(-shift, 0)) > 16384)
        return {n, d};
    if (shift >= 0)
        a.first.append(std::size_t(shift), '0');
    else
        b.first.append(std::size_t(-shift), '0');
    // Native integer GCD is still exact and avoids string Euclid overhead for common mesh coordinates.
    if (a.first.size() <= 18 && b.first.size() <= 18) {
        auto ni = std::stoull(a.first), di = std::stoull(b.first), g = std::gcd(ni, di);
        return {ExactDecimal::parse((n.sign() < 0 ? "-" : "") + std::to_string(ni / g)),
                ExactDecimal::parse(std::to_string(di / g))};
    }
    auto x = detail::BigUnsigned(a.first), y = detail::BigUnsigned(b.first);
    auto g = detail::BigUnsigned::gcd(x, y);
    auto num = x.divmod(g).first.str(), den = y.divmod(g).first.str();
    try {
        auto nr = ExactDecimal::parse((n.sign() < 0 ? "-" : "") + num),
             dr = ExactDecimal::parse(den);
        return {nr, dr};
    } catch (const std::runtime_error &) {
        return {n, d};
    } // Reduction is optional; the original exact value stays valid.
}

} // namespace paper_sss
