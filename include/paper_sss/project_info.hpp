#pragma once
#include <array>
#include <string_view>
namespace paper_sss {
enum class ModuleState {
    ScaffoldReady,
    InputReady,
    TopologyReady,
    FootprintReady,
    PredicateReady,
    PlannerReady,
    ViewerReady,
    IntegrationReady,
    InProgress,
    NotImplemented
};
struct ModuleInfo {
    int number;
    std::string_view name;
    ModuleState state;
};
const std::array<ModuleInfo, 8> &modules() noexcept;
std::string_view state_name(ModuleState state) noexcept;
void print_status();
void print_dependencies();
} // namespace paper_sss
