#include "paper_sss/viewer_model.hpp"
#include <nlohmann/json.hpp>
#include <sstream>
#include <set>
namespace paper_sss {
namespace {
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
std::string vec(const Vec3 &v) {
    return "[" + v[0].str() + "," + v[1].str() + "," + v[2].str() + "]";
}
unsigned mask(CellMark m) {
    switch (m) {
    case CellMark::Free:
        return 1;
    case CellMark::Stuck:
        return 2;
    case CellMark::Mixed:
        return 4;
    case CellMark::Small:
        return 8;
    case CellMark::Unresolved:
        return 32;
    default:
        return 16;
    }
}
CellMark mark(unsigned m) {
    if (m & 1)
        return CellMark::Free;
    if (m == 2)
        return CellMark::Stuck;
    if (m & 32)
        return CellMark::Unresolved;
    if (m & 4)
        return CellMark::Mixed;
    if (m & 8)
        return CellMark::Small;
    return CellMark::Unknown;
}
} // namespace
TranslationSnapshot translation_snapshot(const TemplateTree &t, unsigned depth, std::size_t limit,
                                         const SSSPlanner *planner) {
    TranslationSnapshot out;
    out.actual_depth = t.maximum_depth();
    out.eligible = t.cut_size(depth);
    out.limited = out.eligible > limit;
    out.boxes.reserve(std::min(limit, out.eligible));
    auto state_mask = [&](NodeId id, bool subtree) {
        if (!planner)
            return 0u;
        auto raw = planner->translation_mask(id, subtree);
        unsigned out = 0;
        for (unsigned i = 0; i < 6; ++i)
            if (raw & (1u << i))
                out |= mask(CellMark(i));
        return out;
    };
    struct Visit {
        NodeId id;
        unsigned inherited;
    };
    std::vector<Visit> stack{{0, 0}};
    while (!stack.empty() && out.boxes.size() < limit) {
        auto visit = stack.back();
        stack.pop_back();
        const auto &n = t.node(visit.id);
        auto inherited = visit.inherited | state_mask(n.id, false);
        if (n.leaf() || n.level >= depth) {
            DisplayBox box;
            box.id = n.id;
            box.depth = n.level;
            box.mark = mark(inherited | state_mask(n.id, true));
            for (int k = 0; k < 3; ++k) {
                box.lo[k] = approximate(n.box.lo[k]);
                box.hi[k] = approximate(n.box.hi[k]);
            }
            auto current = n.id;
            while (t.node(current).parent != no_node) {
                const auto &item = t.node(current);
                if (item.level <= 64)
                    box.set_translation_child(item.level - 1, item.child_code);
                current = item.parent;
            }
            out.boxes.push_back(box);
        } else
            for (auto i = n.children.rbegin(); i != n.children.rend(); ++i)
                stack.push_back({*i, inherited});
    }
    return out;
}
std::array<Vec3, 2> translation_box_from_path(const std::array<Vec3, 2> &domain,
                                              const DisplayBox &b) {
    auto box = domain;
    for (unsigned level = 0; level < std::min(b.depth, 64u); ++level)
        for (int k = 0; k < 3; ++k) {
            auto mid = (box[0][k] + box[1][k]) * D("0.5");
            if (b.translation_child(level) & (1u << k))
                box[0][k] = mid;
            else
                box[1][k] = mid;
        }
    return box;
}
std::array<std::vector<DisplayBox>, 4> rotation_slice(const SSSPlanner &p,
                                                      const std::array<Vec3, 2> &translation,
                                                      unsigned depth, std::size_t limit) {
    return rotation_slice(p.tree(), p.marks(), translation, depth, limit);
}
std::array<std::vector<DisplayBox>, 4> rotation_slice(const ProductTree &tree,
                                                      const std::vector<CellMark> &marks,
                                                      const std::array<Vec3, 2> &translation,
                                                      unsigned depth, std::size_t limit) {
    std::array<std::vector<DisplayBox>, 4> out;
    const auto &rotations = tree.rotations();
    auto candidates = tree.overlapping_translation_leaves(translation);
    std::unordered_map<NodeId, unsigned> own, subtree;
    for (auto cell : candidates)
        own[tree.node(cell).r] |= mask(marks[cell]);
    for (auto entry : own) {
        auto id = entry.first;
        while (id != no_node) {
            subtree[id] |= entry.second;
            id = rotations.node(id).parent;
        }
    }
    auto aggregate = [](unsigned state) {
        return state == 1   ? CellMark::Free
               : state == 2 ? CellMark::Stuck
               : state & 32 ? CellMark::Unresolved
               : state & 16 ? CellMark::Unknown
               : state == 8 ? CellMark::Small
                            : CellMark::Mixed;
    };
    if (rotations.size() == 1) {
        for (int chart = 0; chart < 4 && std::size_t(chart) < limit; ++chart) {
            DisplayBox box;
            box.id = NodeId(chart + 1);
            box.chart = chart;
            box.lo = {-1, -1, -1};
            box.hi = {1, 1, 1};
            box.mark = aggregate(subtree[0]);
            out[chart].push_back(box);
        }
        return out;
    }
    struct Visit {
        NodeId id;
        unsigned inherited;
    };
    std::vector<Visit> stack;
    for (auto id : rotations.node(0).children)
        stack.push_back({id, own[0]});
    std::size_t count = 0;
    while (!stack.empty() && count < limit) {
        auto visit = stack.back();
        stack.pop_back();
        const auto &n = rotations.node(visit.id);
        auto inherited = visit.inherited | own[n.id];
        bool deeper = false;
        for (auto child : n.children)
            if (subtree.count(child)) {
                deeper = true;
                break;
            }
        if (deeper && !n.leaf() && n.level < depth) {
            for (auto child : n.children)
                stack.push_back({child, inherited});
            continue;
        }
        ++count;
        DisplayBox box;
        box.id = n.id;
        box.chart = n.chart;
        box.depth = n.level;
        box.mark = aggregate(inherited | subtree[n.id]);
        int axis = 0;
        for (int k = 0; k < 4; ++k)
            if (k != n.chart) {
                box.lo[axis] = approximate(n.box.lo[k]);
                box.hi[axis++] = approximate(n.box.hi[k]);
            }
        out[n.chart].push_back(box);
    }
    return out;
}
void complete_preview_scene(Scene &s) {
    if (!s.domain) {
        Vec3 lo{}, hi{};
        bool first = true;
        for (const auto &m : s.meshes)
            for (const auto &p : m.vertices) {
                if (first) {
                    lo = hi = p;
                    first = false;
                } else
                    for (int k = 0; k < 3; ++k) {
                        lo[k] = std::min(lo[k], p[k]);
                        hi[k] = std::max(hi[k], p[k]);
                    }
            }
        for (const auto &p : s.points) {
            if (first) {
                lo = hi = p.position;
                first = false;
            } else
                for (int k = 0; k < 3; ++k) {
                    lo[k] = std::min(lo[k], p.position[k]);
                    hi[k] = std::max(hi[k], p.position[k]);
                }
        }
        auto span = D("2");
        for (int k = 0; k < 3; ++k)
            span = std::max(span, hi[k] - lo[k]);
        span = span * D("1.5");
        std::array<Vec3, 2> domain;
        for (int k = 0; k < 3; ++k) {
            auto c = (lo[k] + hi[k]) * D("0.5");
            domain[0][k] = c - span * D("0.5");
            domain[1][k] = c + span * D("0.5");
        }
        s.domain = domain;
        s.warnings.push_back(
            "Viewer preview defaults created for geometry-only input; edit before planning");
    }
    auto width = (*s.domain)[1][0] - (*s.domain)[0][0];
    if (!s.robot_leg)
        s.robot_leg = width * D("0.05");
    if (!s.epsilon)
        s.epsilon = width * D("0.0125");
    if (!s.max_boxes)
        s.max_boxes = 2000000;
    if (!s.start) {
        PoseInput p;
        p.encoding = OrientationEncoding::RawQuaternion;
        for (int k = 0; k < 3; ++k)
            p.position[k] = (*s.domain)[0][k] + width * D("0.15");
        p.orientation = {D("1"), D("0"), D("0"), D("0")};
        s.start = p;
    }
    if (!s.goal) {
        PoseInput p;
        p.encoding = OrientationEncoding::RawQuaternion;
        for (int k = 0; k < 3; ++k)
            p.position[k] = (*s.domain)[1][k] - width * D("0.15");
        p.orientation = {D("1"), D("0"), D("0"), D("0")};
        s.goal = p;
    }
}
void validate_scene_parameters(const Scene &s) {
    if (!s.planning_input_complete())
        throw std::runtime_error(
            "complete domain, endpoints, epsilon, robot leg and node budget required");
    if (s.epsilon->sign() <= 0 || s.robot_leg->sign() <= 0 || *s.max_boxes < 4)
        throw std::runtime_error("epsilon and leg must be positive; box budget >=4");
    for (int k = 0; k < 3; ++k) {
        if (!((*s.domain)[0][k] < (*s.domain)[1][k]))
            throw std::runtime_error("invalid domain");
        if ((*s.domain)[1][k] - (*s.domain)[0][k] != (*s.domain)[1][0] - (*s.domain)[0][0])
            throw std::runtime_error("paper TR initial domain must be a cube");
    }
    for (const auto *p : {&s.start, &s.goal}) {
        for (int k = 0; k < 3; ++k)
            if ((**p).position[k] < (*s.domain)[0][k] || (*s.domain)[1][k] < (**p).position[k])
                throw std::runtime_error("endpoint outside domain");
        const auto &pose = **p;
        if (pose.orientation.size() !=
            (pose.encoding == OrientationEncoding::RawQuaternion ? 4u : 3u))
            throw std::runtime_error(
                "orientation requires 4 quaternion values or 3 phi/theta/xi degree values");
        if (pose.encoding == OrientationEncoding::RawQuaternion) {
            bool any = false;
            for (auto x : pose.orientation)
                any = any || !x.zero();
            if (!any)
                throw std::runtime_error("zero quaternion");
        }
    }
}
std::vector<ExactDecimal> parse_components(const std::string &text) {
    std::string normalized = text;
    for (auto &c : normalized)
        if (c == ',' || c == ';')
            c = ' ';
    std::istringstream input(normalized);
    std::vector<ExactDecimal> out;
    std::string token;
    while (input >> token)
        out.push_back(ExactDecimal::parse(token));
    return out;
}
std::string scene_document(const Scene &s) {
    validate_scene_parameters(s);
    using J = nlohmann::json;
    std::ostringstream out;
    out << "{\n\"domain\":[";
    for (int k = 0; k < 3; ++k) {
        if (k)
            out << ',';
        out << '[' << (*s.domain)[0][k].str() << ',' << (*s.domain)[1][k].str() << ']';
    }
    out << "],\n";
    for (const auto &entry : {std::make_pair("start", &s.start), std::make_pair("goal", &s.goal)}) {
        const auto &p = **entry.second;
        out << J(entry.first).dump() << ":{\"t\":" << vec(p.position) << ','
            << J(p.encoding == OrientationEncoding::RawQuaternion ? "q" : "angles_deg").dump()
            << ":[";
        for (std::size_t k = 0; k < p.orientation.size(); ++k) {
            if (k)
                out << ',';
            out << p.orientation[k].str();
        }
        out << "]},\n";
    }
    out << "\"epsilon\":" << s.epsilon->str() << ",\"robot_leg\":" << s.robot_leg->str()
        << ",\"max_boxes\":" << *s.max_boxes << ",\n\"meshes\":[";
    for (std::size_t i = 0; i < s.meshes.size(); ++i) {
        if (i)
            out << ',';
        const auto &m = s.meshes[i];
        out << "{\"name\":" << J(m.name).dump() << ",\"vertices\":[";
        for (std::size_t j = 0; j < m.vertices.size(); ++j) {
            if (j)
                out << ',';
            out << vec(m.vertices[j]);
        }
        out << "],\"faces\":[";
        for (std::size_t j = 0; j < m.triangles.size(); ++j) {
            if (j)
                out << ',';
            auto t = m.triangles[j];
            out << '[' << t[0] << ',' << t[1] << ',' << t[2] << ']';
        }
        out << "]}";
    }
    out << "],\n\"features\":{\"corner\":[";
    for (std::size_t i = 0; i < s.points.size(); ++i) {
        if (i)
            out << ',';
        out << "{\"name\":" << J(s.points[i].name).dump()
            << ",\"position\":" << vec(s.points[i].position) << '}';
    }
    out << "],\"edge\":[";
    for (std::size_t i = 0; i < s.edges.size(); ++i) {
        if (i)
            out << ',';
        const auto &e = s.edges[i];
        out << "{\"name\":" << J(e.name).dump() << ",\"p1\":" << J(e.p1).dump()
            << ",\"p2\":" << J(e.p2).dump() << '}';
    }
    out << "],\"face\":[";
    for (std::size_t i = 0; i < s.faces.size(); ++i) {
        if (i)
            out << ',';
        const auto &f = s.faces[i];
        out << "{\"name\":" << J(f.name).dump() << ",\"p1\":" << J(f.points[0]).dump()
            << ",\"p2\":" << J(f.points[1]).dump() << ",\"p3\":" << J(f.points[2]).dump() << '}';
    }
    out << "]}}\n";
    return out.str();
}
} // namespace paper_sss
