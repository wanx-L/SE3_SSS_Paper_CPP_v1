#pragma once
#include <exception>
#include <functional>
namespace paper_sss {
namespace detail {
struct ComputationInterrupted : std::exception {
    const char *what() const noexcept override {
        return "computation interrupted by cancellation or time budget";
    }
};
inline thread_local std::function<bool()> interrupt_requested;
inline void computation_checkpoint() {
    if (interrupt_requested && interrupt_requested())
        throw ComputationInterrupted();
}
struct ScopedComputationControl {
    std::function<bool()> previous;
    explicit ScopedComputationControl(std::function<bool()> f)
        : previous(std::move(interrupt_requested)) {
        interrupt_requested = std::move(f);
    }
    ~ScopedComputationControl() {
        interrupt_requested = std::move(previous);
    }
};
} // namespace detail
} // namespace paper_sss
