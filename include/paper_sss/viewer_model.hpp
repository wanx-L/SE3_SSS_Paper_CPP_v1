#pragma once
#include "paper_sss/planner.hpp"
namespace paper_sss {
struct DisplayBox {
    NodeId id = 0;
    unsigned depth = 0;
    int chart = -2;
    CellMark mark = CellMark::Unknown;
    std::array<double, 3> lo{}, hi{};
    std::array<std::uint64_t, 3> translation_path{};
    unsigned translation_child(unsigned level) const {
        auto bit = 3 * level, word = bit / 64, shift = bit % 64;
        auto v = translation_path[word] >> shift;
        if (shift > 61)
            v |= translation_path[word + 1] << (64 - shift);
        return unsigned(v & 7);
    }
    void set_translation_child(unsigned level, unsigned code) {
        auto bit = 3 * level, word = bit / 64, shift = bit % 64;
        translation_path[word] &= ~(std::uint64_t(7) << shift);
        translation_path[word] |= std::uint64_t(code & 7) << shift;
        if (shift > 61) {
            auto n = shift - 61;
            translation_path[word + 1] =
                (translation_path[word + 1] & ~((std::uint64_t(1) << n) - 1)) |
                ((code & 7) >> (64 - shift));
        }
    }
};
struct TranslationSnapshot {
    std::vector<DisplayBox> boxes;
    std::size_t eligible = 0;
    unsigned actual_depth = 0;
    bool limited = false;
};
TranslationSnapshot translation_snapshot(const TemplateTree &, unsigned max_depth,
                                         std::size_t limit, const SSSPlanner *planner = nullptr);
std::array<std::vector<DisplayBox>, 4> rotation_slice(const SSSPlanner &,
                                                      const std::array<Vec3, 2> &translation,
                                                      unsigned max_depth, std::size_t limit);
std::array<std::vector<DisplayBox>, 4> rotation_slice(const ProductTree &,
                                                      const std::vector<CellMark> &,
                                                      const std::array<Vec3, 2> &translation,
                                                      unsigned max_depth, std::size_t limit);
std::array<Vec3, 2> translation_box_from_path(const std::array<Vec3, 2> &, const DisplayBox &);
void complete_preview_scene(Scene &);
void validate_scene_parameters(const Scene &);
std::string scene_document(const Scene &);
std::vector<ExactDecimal> parse_components(const std::string &);
} // namespace paper_sss
