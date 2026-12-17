#include "paper_sss/scene.hpp"
#include "nlohmann/json.hpp"
#include <fstream>
#include <sstream>
#include <regex>
#include <set>
#include <stdexcept>
#include <limits>
#include <iomanip>
#include <cctype>
namespace paper_sss {
namespace {
using J = nlohmann::json;
const std::string S = "S:", N = "N:";
std::string bytes(const std::filesystem::path &p, Scene &s) {
    std::ifstream in(p, std::ios::binary);
    if (!in)
        throw std::runtime_error("cannot open JSON: " + p.u8string());
    in.seekg(0, std::ios::end);
    auto n = in.tellg();
    if (n < 0 || n > 64 * 1024 * 1024)
        throw std::runtime_error("JSON exceeds 64 MiB resource limit");
    in.seekg(0);
    std::string b(std::size_t(n), '\0');
    if (n && !in.read(b.data(), n))
        throw std::runtime_error("cannot read complete JSON");
    s.sources.push_back({std::filesystem::absolute(p).lexically_normal(), b});
    return b;
}
// Tag all string tokens and numeric tokens BEFORE the JSON parser sees a number.
// Original strings get S:, numeric lexemes N:. The two input types cannot collide.
J exact_json(std::string raw, Scene &s) {
    if (raw.size() >= 3 && raw.substr(0, 3) == "\xef\xbb\xbf")
        raw.erase(0, 3);
    std::string tagged;
    bool comments = false;
    const std::regex number("-?(0|[1-9][0-9]*)(\\.[0-9]+)?([eE][+-]?[0-9]+)?");
    for (std::size_t i = 0; i < raw.size();) {
        char c = raw[i];
        if (c == '"') {
            auto start = i++;
            bool escaped = false, closed = false;
            while (i < raw.size()) {
                char x = raw[i++];
                if (escaped) {
                    escaped = false;
                    continue;
                }
                if (x == '\\') {
                    escaped = true;
                    continue;
                }
                if (x == '"') {
                    closed = true;
                    break;
                }
            }
            if (!closed)
                throw std::runtime_error("unterminated JSON string");
            auto decoded = J::parse(raw.substr(start, i - start)).get<std::string>();
            tagged += J(S + decoded).dump();
        } else if (c == '/' && i + 1 < raw.size() && raw[i + 1] == '/') {
            comments = true;
            while (i < raw.size() && raw[i] != '\n') {
                tagged += ' ';
                ++i;
            }
        } else if (c == '-' || (c >= '0' && c <= '9')) {
            auto begin = i++;
            while (i < raw.size() &&
                   ((raw[i] >= '0' && raw[i] <= '9') || raw[i] == '.' || raw[i] == 'e' ||
                    raw[i] == 'E' || raw[i] == '+' || raw[i] == '-'))
                ++i;
            auto token = raw.substr(begin, i - begin);
            if (!std::regex_match(token, number))
                throw std::runtime_error("invalid JSON numeric token: " + token);
            ExactDecimal::parse(token);
            tagged += J(N + token).dump();
        } else {
            tagged += c;
            ++i;
        }
    }
    std::map<int, std::set<std::string>> keys;
    auto callback = [&](int depth, J::parse_event_t event, J &value) {
        if (depth > 128)
            throw std::runtime_error("JSON nesting exceeds 128");
        if (event == J::parse_event_t::object_start)
            keys[depth + 1].clear();
        if (event == J::parse_event_t::key && !keys[depth].insert(value.get<std::string>()).second)
            throw std::runtime_error("duplicate JSON object key");
        if (event == J::parse_event_t::object_end)
            keys.erase(depth + 1);
        return true;
    };
    J result = J::parse(tagged, callback);
    if (comments)
        s.warnings.push_back("JSON // comments accepted and original bytes retained");
    return result;
}
const J &at(const J &j, const std::string &key) {
    return j.at(S + key);
}
bool has(const J &j, const std::string &key) {
    return j.is_object() && j.contains(S + key);
}
std::string text(const J &j) {
    if (!j.is_string())
        throw std::runtime_error("expected string");
    auto x = j.get<std::string>();
    if (x.rfind(S, 0) != 0)
        throw std::runtime_error("expected string, found number");
    return x.substr(2);
}
ExactDecimal num(const J &j) {
    if (!j.is_string())
        throw std::runtime_error("expected numeric value");
    auto x = j.get<std::string>();
    if (x.rfind(N, 0) != 0)
        throw std::runtime_error("expected JSON number, found string");
    return ExactDecimal::parse(x.substr(2));
}
std::size_t index(const J &j) {
    auto n = num(j).unsigned_integer();
    if (n > 2000000)
        throw std::runtime_error("index exceeds resource limit");
    return std::size_t(n);
}
Vec3 vec(const J &j) {
    if (!j.is_array() || j.size() != 3)
        throw std::runtime_error("expected three numeric components");
    return {num(j[0]), num(j[1]), num(j[2])};
}
void trace(Scene &s, const std::string &field, const std::string &value,
           const std::string &source) {
    s.parameters.push_back({field, value, source});
}
std::filesystem::path model_path(const std::filesystem::path &base, const std::string &name,
                                 const std::string &ext) {
    auto p = std::filesystem::u8path(name);
    if (p.extension().empty())
        p += ext;
    return p.is_absolute() ? p : base / p;
}
void environment(const J &j, const std::filesystem::path &input, Scene &s) {
    if (!j.is_object())
        throw std::runtime_error("environment must be an object");
    std::map<std::string, Vec3> points;
    std::set<std::string> feature_names;
    auto name = [&](const J &entry) {
        auto n = text(at(entry, "name"));
        if (n.empty() || !feature_names.insert(n).second)
            throw std::runtime_error("empty or duplicate environment feature name: " + n);
        return n;
    };
    auto entries = [&](const std::string &key) -> J {
        if (!has(j, key))
            return J::array();
        const auto &a = at(j, key);
        if (!a.is_array())
            throw std::runtime_error("environment " + key + " must be array");
        return a;
    };
    for (const auto &p : entries("corner")) {
        auto n = name(p);
        auto v = vec(at(p, "position"));
        points.emplace(n, v);
        s.points.push_back({n, v});
    }
    for (const auto &e : entries("edge")) {
        auto n = name(e), a = text(at(e, "p1")), b = text(at(e, "p2"));
        if (!points.count(a) || !points.count(b))
            throw std::runtime_error("edge references unknown point");
        if (points[a] == points[b])
            throw std::runtime_error("exactly zero-length edge");
        s.edges.push_back({n, a, b});
    }
    for (const auto &f : entries("face")) {
        auto n = name(f);
        std::array<std::string, 3> names{text(at(f, "p1")), text(at(f, "p2")), text(at(f, "p3"))};
        for (const auto &x : names)
            if (!points.count(x))
                throw std::runtime_error("face references unknown point");
        auto normal = cross(subtract(points[names[1]], points[names[0]]),
                            subtract(points[names[2]], points[names[0]]));
        if (normal[0].zero() && normal[1].zero() && normal[2].zero())
            throw std::runtime_error("exactly zero-area named face");
        s.faces.push_back({n, names});
    }
    for (const auto &m : entries("mesh")) {
        auto n = text(m);
        if (n.empty()) {
            s.warnings.push_back("empty mesh reference skipped (legacy convention)");
            continue;
        }
        s.meshes.push_back(read_off(model_path(input / "Model", n, ".off"), s.sources, s.warnings));
    }
    for (const auto &m : entries("cuboid")) {
        auto n = text(m);
        if (n.empty()) {
            s.warnings.push_back("empty CUBE reference skipped (legacy convention)");
            continue;
        }
        s.meshes.push_back(read_cube(model_path(input / "Model", n, ".cube"), s.sources));
    }
    // Display metadata are preserved in source bytes. They do not affect geometry.
}
void validate_scene(Scene &s) {
    auto zero = ExactDecimal{};
    if (s.epsilon && s.epsilon->sign() <= 0)
        throw std::runtime_error("epsilon must be positive");
    if (s.robot_leg && s.robot_leg->sign() <= 0)
        throw std::runtime_error("robot_leg must be positive");
    if (s.max_boxes && *s.max_boxes < 4)
        throw std::runtime_error("max_boxes must be integer >=4");
    if (s.domain) {
        for (int i = 0; i < 3; ++i)
            if (!((*s.domain)[0][i] < (*s.domain)[1][i]))
                throw std::runtime_error("domain interval must increase");
        for (const auto *p : {&s.start, &s.goal})
            if (*p)
                for (int i = 0; i < 3; ++i)
                    if ((**p).position[i] < (*s.domain)[0][i] ||
                        (*s.domain)[1][i] < (**p).position[i])
                        throw std::runtime_error("endpoint outside translation domain");
    }
    for (const auto *p : {&s.start, &s.goal})
        if (*p) {
            const auto &v = (**p).orientation;
            if ((**p).encoding == OrientationEncoding::RawQuaternion) {
                if (v.size() != 4)
                    throw std::runtime_error("quaternion requires four components");
                bool nonzero = false;
                for (const auto &x : v)
                    nonzero |= !x.zero();
                if (!nonzero)
                    throw std::runtime_error("zero quaternion");
            } else if (v.size() != 3)
                throw std::runtime_error("legacy angles require three degree values");
        }
    (void)zero;
}
std::string orientation_name(OrientationEncoding e) {
    return e == OrientationEncoding::LegacyDegrees ? "LEGACY_PHI_THETA_XI_DEGREES_UNCONVERTED"
                                                   : "RAW_QUATERNION_WXYZ_UNNORMALIZED";
}
} // namespace
bool Scene::planning_input_complete() const {
    return domain && start && goal && epsilon && robot_leg && max_boxes;
}
Scene load_input(const std::filesystem::path &given, const InputOptions &options) {
    auto path = std::filesystem::absolute(given).lexically_normal();
    Scene s;
    auto extension = path.extension().u8string();
    for (auto &c : extension)
        c = char(std::tolower(static_cast<unsigned char>(c)));
    if (extension == ".off")
        s.meshes.push_back(read_off(path, s.sources, s.warnings));
    else if (extension == ".cube")
        s.meshes.push_back(read_cube(path, s.sources));
    else if (extension == ".json") {
        J d = exact_json(bytes(path, s), s);
        if (!d.is_object())
            throw std::runtime_error("scene JSON must be object");
        auto source = path.u8string();
        if (has(d, "startOx")) {
            for (auto prefix : {std::string("start"), std::string("goal")}) {
                PoseInput p;
                p.position = {num(at(d, prefix + "Ox")), num(at(d, prefix + "Oy")),
                              num(at(d, prefix + "Oz"))};
                for (const auto &suffix : {"Aphi", "Atheta", "Btheta"})
                    p.orientation.push_back(num(at(d, prefix + suffix)));
                if (prefix == "start")
                    s.start = p;
                else
                    s.goal = p;
            }
            auto range = num(at(d, "envrange"));
            if (range.sign() <= 0)
                throw std::runtime_error("envrange must be positive");
            s.domain = std::array<Vec3, 2>{Vec3{-range, -range, -range}, Vec3{range, range, range}};
            s.epsilon = num(at(d, "epsilon"));
            trace(s, "epsilon", s.epsilon->str(), source + ":epsilon");
            s.robot_leg = num(at(d, "edgeL"));
            trace(s, "robot_leg", s.robot_leg->str(), source + ":edgeL");
            s.max_boxes = num(at(d, "ExpandLimit")).unsigned_integer();
            trace(s, "max_boxes", std::to_string(*s.max_boxes), source + ":ExpandLimit");
            if (has(d, "Qtype")) {
                s.requested_heuristic = text(at(d, "Qtype"));
                s.warnings.push_back("Qtype retained as metadata; SSS uses documented "
                                     "frontier_depth2_goal_chord_fair32 heuristic");
            }
            const auto &env = at(d, "obstacle");
            if (env.is_string()) {
                auto file = path.parent_path() / "Environment" /
                            std::filesystem::u8path(text(env) + ".json");
                environment(exact_json(bytes(file, s), s), path.parent_path(), s);
            } else
                environment(env, path.parent_path(), s);
        } else if (has(d, "domain")) {
            const auto &a = at(d, "domain");
            if (!a.is_array() || a.size() != 3)
                throw std::runtime_error("domain must have 3 intervals");
            std::array<Vec3, 2> dom;
            for (int i = 0; i < 3; ++i) {
                if (!a[i].is_array() || a[i].size() != 2)
                    throw std::runtime_error("domain interval must have 2 bounds");
                dom[0][i] = num(a[i][0]);
                dom[1][i] = num(a[i][1]);
            }
            s.domain = dom;
            for (auto key : {std::string("start"), std::string("goal")}) {
                const auto &j = at(d, key);
                PoseInput p;
                p.position = vec(at(j, "t"));
                if (has(j, "q") && has(j, "angles_deg"))
                    throw std::runtime_error("pose cannot contain both q and angles_deg");
                p.encoding = has(j, "q") ? OrientationEncoding::RawQuaternion
                                         : OrientationEncoding::LegacyDegrees;
                const auto &q = at(j, has(j, "q") ? "q" : "angles_deg");
                if (!q.is_array())
                    throw std::runtime_error("pose orientation must be array");
                for (const auto &x : q)
                    p.orientation.push_back(num(x));
                if (key == "start")
                    s.start = p;
                else
                    s.goal = p;
            }
            s.epsilon = num(at(d, "epsilon"));
            trace(s, "epsilon", s.epsilon->str(), source + ":epsilon");
            s.robot_leg = num(at(d, "robot_leg"));
            trace(s, "robot_leg", s.robot_leg->str(), source + ":robot_leg");
            s.max_boxes = num(at(d, "max_boxes")).unsigned_integer();
            trace(s, "max_boxes", std::to_string(*s.max_boxes), source + ":max_boxes");
            if (has(d, "meshes")) {
                const auto &all = at(d, "meshes");
                if (!all.is_array())
                    throw std::runtime_error("meshes must be array");
                for (const auto &m : all) {
                    Mesh mesh;
                    mesh.name = text(at(m, "name"));
                    if (!at(m, "vertices").is_array() || !at(m, "faces").is_array())
                        throw std::runtime_error("mesh vertices and faces must be arrays");
                    if (at(m, "vertices").size() > 2000000 || at(m, "faces").size() > 2000000)
                        throw std::runtime_error("JSON mesh count resource limit");
                    for (const auto &v : at(m, "vertices"))
                        mesh.vertices.push_back(vec(v));
                    for (const auto &f : at(m, "faces")) {
                        if (!f.is_array() || f.size() != 3)
                            throw std::runtime_error("face must have 3 indices");
                        mesh.triangles.push_back({index(f[0]), index(f[1]), index(f[2])});
                    }
                    validate_topology(mesh);
                    s.meshes.push_back(std::move(mesh));
                }
            }
            if (has(d, "features"))
                environment(at(d, "features"), path.parent_path(), s);
        } else if (has(d, "mesh") || has(d, "cuboid") || has(d, "corner") || has(d, "edge") ||
                   has(d, "face")) {
            auto input = path.parent_path();
            if (input.filename() == "Environment")
                input = input.parent_path();
            environment(d, input, s);
            s.warnings.push_back(
                "standalone environment: planning parameters are absent, no defaults invented");
        } else
            throw std::runtime_error("unrecognized scene JSON schema");
    } else
        throw std::runtime_error("supported input extensions: .json .off .cube");
    if (options.epsilon) {
        s.epsilon = ExactDecimal::parse(*options.epsilon);
        trace(s, "epsilon", s.epsilon->str(), "command-line --epsilon");
    }
    if (options.max_boxes) {
        s.max_boxes = ExactDecimal::parse(*options.max_boxes).unsigned_integer();
        trace(s, "max_boxes", std::to_string(*s.max_boxes), "command-line --max-boxes");
    }
    validate_scene(s);
    const auto origin = path.u8string();
    if (s.domain)
        for (int i = 0; i < 3; ++i) {
            trace(s, "domain.min[" + std::to_string(i) + "]", (*s.domain)[0][i].str(), origin);
            trace(s, "domain.max[" + std::to_string(i) + "]", (*s.domain)[1][i].str(), origin);
        }
    for (const auto &entry : {std::make_pair("start", &s.start), std::make_pair("goal", &s.goal)})
        if (*entry.second) {
            const auto &p = **entry.second;
            for (int i = 0; i < 3; ++i)
                trace(s, std::string(entry.first) + ".position[" + std::to_string(i) + "]",
                      p.position[i].str(), origin);
            for (std::size_t i = 0; i < p.orientation.size(); ++i)
                trace(s, std::string(entry.first) + ".orientation[" + std::to_string(i) + "]",
                      p.orientation[i].str(), origin);
        }
    return s;
}
std::string scene_report(const Scene &s) {
    J out;
    out["module"] = 2;
    out["operation"] = "input_inspection_only_not_a_plan_run";
    out["build_supports_SSS"] = true;
    out["planner_available"] = false;
    out["collision_available"] = false;
    out["planning_input_complete"] = s.planning_input_complete();
    out["numeric_policy"] = "exact finite decimals; orientation conversion deferred";
    if (s.epsilon)
        out["epsilon_exact"] = s.epsilon->str();
    if (s.robot_leg)
        out["robot_leg_exact"] = s.robot_leg->str();
    if (s.max_boxes)
        out["max_boxes"] = *s.max_boxes;
    out["requested_heuristic_metadata"] = s.requested_heuristic;
    out["heuristic_implemented"] = false;
    auto vector = [](const Vec3 &v) { return J::array({v[0].str(), v[1].str(), v[2].str()}); };
    if (s.domain)
        out["domain_exact"] = J::array({vector((*s.domain)[0]), vector((*s.domain)[1])});
    auto report_pose = [&](const char *key, const std::optional<PoseInput> &p) {
        if (!p)
            return;
        out[key]["position_exact"] = vector(p->position);
        out[key]["orientation_encoding"] = orientation_name(p->encoding);
        for (const auto &x : p->orientation)
            out[key]["orientation_exact"].push_back(x.str());
    };
    report_pose("start", s.start);
    report_pose("goal", s.goal);
    out["meshes"] = J::array();
    for (const auto &m : s.meshes) {
        const auto &t = m.topology;
        out["meshes"].push_back(
            {{"name", m.name},
             {"vertices", m.vertices.size()},
             {"triangles", m.triangles.size()},
             {"edges", t.edges},
             {"boundary_edges", t.boundary_edges},
             {"components", t.components},
             {"reoriented_faces", t.reoriented_faces},
             {"input_orientation_consistent", t.input_orientation_consistent},
             {"diagnostic_orientation_changes", t.diagnostic_orientation_changes},
             {"input_faces_preserved", true},
             {"solid_semantics_verified", false},
             {"unused_vertices", t.unused_vertices},
             {"closed", t.closed},
             {"self_intersections_checked", false}});
    }
    out["named_points"] = s.points.size();
    out["named_edges"] = s.edges.size();
    out["named_faces"] = s.faces.size();
    out["warnings"] = s.warnings;
    out["sources"] = J::array();
    for (const auto &source : s.sources) {
        std::uint64_t hash = 14695981039346656037ull;
        for (unsigned char x : source.bytes) {
            hash ^= x;
            hash *= 1099511628211ull;
        }
        std::ostringstream h;
        h << std::hex << std::setw(16) << std::setfill('0') << hash;
        out["sources"].push_back({{"path", source.path.u8string()},
                                  {"bytes", source.bytes.size()},
                                  {"fnv1a64_noncryptographic", h.str()}});
    }
    out["parameter_trace"] = J::array();
    for (const auto &p : s.parameters)
        out["parameter_trace"].push_back(
            {{"field", p.field}, {"exact_value", p.value}, {"source", p.source}});
    return out.dump(2);
}
} // namespace paper_sss
