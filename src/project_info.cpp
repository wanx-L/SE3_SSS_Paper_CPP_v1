#include "paper_sss/project_info.hpp"
#include "paper_sss/build_config.hpp"
#include <Eigen/Core>
#include <iostream>
static_assert(__cplusplus >= 201703L, "C++17 or newer is required");
namespace paper_sss {
const std::array<ModuleInfo, 8> &modules() noexcept {
    static constexpr std::array<ModuleInfo, 8> registry{
        {{1, "Build and implementation contract", ModuleState::ScaffoldReady},
         {2, "Input and base geometry", ModuleState::InputReady},
         {3, "SE3 atlas and subdivision topology", ModuleState::TopologyReady},
         {4, "Paper approximate footprint", ModuleState::FootprintReady},
         {5, "Paper collision soft predicates", ModuleState::PredicateReady},
         {6, "Paper SSS search and path extraction", ModuleState::PlannerReady},
         {7, "Native interactive visualization", ModuleState::ViewerReady},
         {8, "Integrated reproducibility experiments", ModuleState::IntegrationReady}}};
    return registry;
}
std::string_view state_name(ModuleState state) noexcept {
    if (state == ModuleState::ScaffoldReady)
        return "SCAFFOLD_READY";
    if (state == ModuleState::InputReady)
        return "INPUT_READY";
    if (state == ModuleState::TopologyReady)
        return "TOPOLOGY_READY";
    if (state == ModuleState::FootprintReady)
        return "FOOTPRINT_READY";
    if (state == ModuleState::PredicateReady)
        return "PREDICATE_READY";
    if (state == ModuleState::PlannerReady)
        return "PLANNER_READY";
    if (state == ModuleState::ViewerReady)
        return "VIEWER_READY";
    if (state == ModuleState::IntegrationReady)
        return "INTEGRATION_READY";
    if (state == ModuleState::InProgress)
        return "IN_PROGRESS";
    return "NOT_IMPLEMENTED";
}
void print_status() {
    std::cout << "SE3 SSS Paper C++ " << PAPER_SSS_VERSION << "\n";
    for (const auto &module : modules())
        std::cout << module.number << ". " << module.name << ": " << state_name(module.state)
                  << "\n";
    std::cout << "Planner: PLANNER_READY\nCollision predicates: PREDICATE_READY (resource limits "
                 "report UNRESOLVED)\n"
                 "PATH requires exact FREE-channel certificate; resolution, time and node-budget "
                 "stops are distinct.\n";
}
void print_dependencies() {
    std::cout << "Compiler: " << PAPER_SSS_COMPILER << "\nC++ standard: " << __cplusplus
              << "\nEigen: " << EIGEN_WORLD_VERSION << '.' << EIGEN_MAJOR_VERSION << '.'
              << EIGEN_MINOR_VERSION << "\nNative viewer dependencies: "
              << "Win32 + system OpenGL/GLU on Windows (libigl optional legacy validation: "
              << (PAPER_SSS_VIEWER_DEPS_FOUND ? "configured" : "not requested") << ")\n";
}
} // namespace paper_sss
