#pragma once
#include <array>
#include <chrono>
#include <cstdint>
namespace paper_sss {
namespace detail {
enum class QueryPhase {
    FootprintBuild,
    QuerySetup,
    Ball,
    Capsule,
    IccA,
    IccB,
    PyramidBuild,
    Pyramid,
    Count
};
struct QueryProfile {
    std::array<double, 8> seconds{};
    std::array<std::uint64_t, 8> calls{};
};
inline thread_local QueryProfile *query_profile = nullptr;
class ScopedQueryProfile {
    QueryProfile *previous_;

  public:
    explicit ScopedQueryProfile(QueryProfile &profile) : previous_(query_profile) {
        query_profile = &profile;
    }
    ~ScopedQueryProfile() {
        query_profile = previous_;
    }
};
class QueryTimer {
    QueryProfile *sink_ = query_profile;
    unsigned phase_;
    std::chrono::steady_clock::time_point start_;

  public:
    explicit QueryTimer(QueryPhase phase) : phase_(unsigned(phase)) {
        if (sink_) {
            start_ = std::chrono::steady_clock::now();
            ++sink_->calls[phase_];
        }
    }
    ~QueryTimer() {
        if (sink_)
            sink_->seconds[phase_] +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
    }
};
template <class F> decltype(auto) profiled(QueryPhase phase, F &&function) {
    QueryTimer timer(phase);
    return function();
}
} // namespace detail
} // namespace paper_sss
