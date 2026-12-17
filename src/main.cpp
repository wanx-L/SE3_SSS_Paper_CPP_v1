#include "paper_sss/project_info.hpp"
#include "paper_sss/scene.hpp"
#include "paper_sss/rotation_bounds.hpp"
#include "paper_sss/footprint.hpp"
#include "paper_sss/obstacle_geometry.hpp"
#include "paper_sss/soft_predicate.hpp"
#include "paper_sss/planner.hpp"
#include <fstream>
#include <set>
#include <cmath>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <string>
#include <vector>
namespace {
int run(const std::vector<std::string> &args) {
    try {
        if (args.size() == 1 || (args.size() == 2 && args[1] == "--status")) {
            paper_sss::print_status();
            return 0;
        }
        if (args.size() == 2 && args[1] == "--check-dependencies") {
            paper_sss::print_dependencies();
            return 0;
        }
        if (args.size() == 2 && args[1] == "--help") {
            std::cout
                << "Usage: paper_sss --status | --check-dependencies | --inspect-input FILE "
                   "[--epsilon DECIMAL] [--max-boxes INTEGER] | --inspect-rotation FILE | "
                   "--inspect-footprint FILE [--cell T0,R2,R5,...] | --inspect-obstacles FILE | "
                   "--classify-cell FILE [--cell T0,R2,R5,...] | --plan FILE [--epsilon DECIMAL] "
                   "[--max-boxes N] [--max-seconds S] [--point-filter on|off] [--output "
                   "FILE]\nModule 4: --inspect-footprint FILE [--cell T0,R2,R5,...] reports exact "
                   "hull balls; --inspect-rotation FILE encloses endpoint rotations. Cell "
                   "classification is available via --classify-cell; planning is available via "
                   "--plan; paper_sss_viewer.exe opens the native GUI.\n";
            return 0;
        }
        if (args.size() >= 3 && (args[1] == "--plan" || args[1] == "--scene")) {
            paper_sss::InputOptions input;
            paper_sss::PlanOptions options;
            std::string output;
            std::set<std::string> seen;
            for (std::size_t i = 3; i < args.size(); ++i) {
                auto key = args[i];
                if (!seen.insert(key).second || i + 1 == args.size())
                    throw std::runtime_error("duplicate option or missing value");
                auto value = args[++i];
                if (key == "--epsilon")
                    input.epsilon = value;
                else if (key == "--max-boxes")
                    input.max_boxes = value;
                else if (key == "--output")
                    output = value;
                else if (key == "--point-filter") {
                    if (value != "on" && value != "off")
                        throw std::runtime_error("point-filter must be on or off");
                    options.use_point_filter = value == "on";
                } else if (key == "--max-seconds") {
                    std::size_t used = 0;
                    options.max_seconds = std::stod(value, &used);
                    if (used != value.size() || !std::isfinite(options.max_seconds) ||
                        options.max_seconds < 0)
                        throw std::runtime_error("max-seconds must be finite and nonnegative");
                } else
                    throw std::runtime_error("unknown plan option: " + key);
            }
            auto scene = paper_sss::load_input(std::filesystem::u8path(args[2]), input);
            paper_sss::SSSPlanner planner(std::move(scene), options);
            const auto &result = planner.run();
            auto report = paper_sss::plan_report(planner);
            std::cout << report << '\n';
            if (!output.empty()) {
                std::ofstream file(std::filesystem::u8path(output), std::ios::binary);
                if (!file)
                    throw std::runtime_error("cannot write plan report");
                file << report << '\n';
            }
            if (result.status == paper_sss::PlanStatus::Path)
                return 0;
            if (result.status == paper_sss::PlanStatus::NoPathAtResolution)
                return 4;
            if (result.status == paper_sss::PlanStatus::EndpointBlocked)
                return 5;
            if (result.status == paper_sss::PlanStatus::NumericUnresolved)
                return 3;
            if (result.status == paper_sss::PlanStatus::Cancelled)
                return 7;
            return 6;
        }
        if (args.size() == 3 && args[1] == "--inspect-obstacles") {
            auto scene = paper_sss::load_input(std::filesystem::u8path(args[2]));
            paper_sss::ObstacleGeometry geometry(scene);
            auto location = [&](const std::optional<paper_sss::PoseInput> &pose) {
                if (!pose)
                    return std::string("UNAVAILABLE");
                auto value = geometry.locate(paper_sss::rational_point(pose->position));
                return std::string(value == paper_sss::PointLocation::Boundary ? "ON_INPUT_SURFACE"
                                   : value == paper_sss::PointLocation::Inside
                                       ? "INSIDE_CLOSED_MESH_UNION"
                                       : "OUTSIDE");
            };
            std::cout
                << "{\"complete_collision_available\":false,\"semantics\":\"closed_mesh_even_odd_"
                   "union;open_mesh_and_named_features_surface\",\"input_boundary_features\":"
                << geometry.features().size() << ",\"closed_solids\":" << geometry.solid_count()
                << ",\"start_translation_location\":\"" << location(scene.start)
                << "\",\"goal_translation_location\":\"" << location(scene.goal) << "\"}\n";
            return 0;
        }
        if (args.size() >= 3 &&
            (args[1] == "--inspect-footprint" || args[1] == "--classify-cell")) {
            if (args.size() != 3 && (args.size() != 5 || args[3] != "--cell"))
                throw std::runtime_error("usage: --inspect-footprint FILE [--cell T0,R2,R5,...]");
            auto scene = paper_sss::load_input(std::filesystem::u8path(args[2]));
            if (!scene.domain || !scene.robot_leg)
                throw std::runtime_error("footprint inspection requires domain and robot leg");
            paper_sss::ProductTree tree(*scene.domain);
            paper_sss::NodeId id = 0;
            if (args.size() == 5) {
                if (args[4].empty() || args[4].back() == ',')
                    throw std::runtime_error("empty cell path step");
                std::istringstream path(args[4]);
                std::string step;
                while (std::getline(path, step, ',')) {
                    if (step.size() != 2 || (step[0] != 'T' && step[0] != 'R') || step[1] < '0' ||
                        step[1] > '7')
                        throw std::runtime_error(
                            "cell step requires T0..T7 or R0..R7 (first R: 0..3)");
                    auto side = step[0] == 'T' ? paper_sss::SplitSide::Translation
                                               : paper_sss::SplitSide::Rotation;
                    const auto &children = tree.split(id, side);
                    auto index = std::size_t(step[1] - '0');
                    if (index >= children.size())
                        throw std::runtime_error("rotation root has only four chart children");
                    id = children[index];
                }
            }
            if (args[1] == "--classify-cell") {
                paper_sss::SoftClassifier classifier(tree, scene);
                const auto &result = classifier.classify(id);
                std::cout << paper_sss::classification_report(result, classifier) << '\n';
                return result.state == paper_sss::SoftState::Unresolved ? 3 : 0;
            }
            paper_sss::FootprintBuilder builder(tree, *scene.robot_leg);
            std::cout << paper_sss::footprint_report(builder.build(id)) << '\n';
            return 0;
        }
        if (args.size() == 3 && args[1] == "--inspect-rotation") {
            auto scene = paper_sss::load_input(std::filesystem::u8path(args[2]));
            std::cout << "{\"chart_order\":[\"w\",\"x\",\"y\",\"z\"],\"start\":"
                      << (scene.start ? paper_sss::rotation_bounds_report(*scene.start) : "null")
                      << ",\"goal\":"
                      << (scene.goal ? paper_sss::rotation_bounds_report(*scene.goal) : "null")
                      << "}\n";
            return 0;
        }
        if (args.size() >= 3 && args[1] == "--inspect-input") {
            paper_sss::InputOptions options;
            for (std::size_t i = 3; i < args.size(); ++i) {
                if (i + 1 == args.size())
                    throw std::runtime_error("missing option value");
                auto key = args[i], value = args[++i];
                if (key == "--epsilon") {
                    if (options.epsilon)
                        throw std::runtime_error("duplicate epsilon override");
                    options.epsilon = value;
                } else if (key == "--max-boxes") {
                    if (options.max_boxes)
                        throw std::runtime_error("duplicate max-boxes override");
                    options.max_boxes = value;
                } else
                    throw std::runtime_error("unknown inspection option: " + key);
            }
            auto scene = paper_sss::load_input(std::filesystem::u8path(args[2]), options);
            std::cout << paper_sss::scene_report(scene) << '\n';
            return 0;
        }
        throw std::runtime_error("unsupported option; see --help");
    } catch (const std::exception &e) {
        std::cerr << "INPUT_OR_COMMAND_ERROR: " << e.what() << '\n';
        return 2;
    }
}
} // namespace
#ifdef _WIN32
int wmain(int argc, wchar_t **argv) {
    std::vector<std::string> args;
    for (int i = 0; i < argc; ++i)
        args.push_back(std::filesystem::path(argv[i]).u8string());
    return run(args);
}
#else
int main(int argc, char **argv) {
    return run(std::vector<std::string>(argv, argv + argc));
}
#endif
