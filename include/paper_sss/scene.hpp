#pragma once
#include "paper_sss/exact_decimal.hpp"
#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>
namespace paper_sss {
using Vec3 = std::array<ExactDecimal, 3>;
using Triangle = std::array<std::size_t, 3>;
struct Topology {
    std::size_t edges = 0, boundary_edges = 0, components = 0, reoriented_faces = 0,
                unused_vertices = 0;
    bool closed = false;
    bool input_orientation_consistent = true;
    std::size_t diagnostic_orientation_changes = 0;
    bool self_intersections_checked = false;
};
struct MeshEdge {
    std::array<std::size_t, 2> vertices;
    std::vector<std::size_t> faces;
};
struct Mesh {
    std::string name;
    std::vector<Vec3> vertices;
    std::vector<Triangle> triangles;
    std::vector<MeshEdge> edges;
    std::vector<std::vector<std::size_t>> vertex_faces;
    Topology topology;
};
struct NamedPoint {
    std::string name;
    Vec3 position;
};
struct NamedEdge {
    std::string name, p1, p2;
};
struct NamedFace {
    std::string name;
    std::array<std::string, 3> points;
};
enum class OrientationEncoding { LegacyDegrees, RawQuaternion };
struct PoseInput {
    Vec3 position{};
    OrientationEncoding encoding = OrientationEncoding::LegacyDegrees;
    std::vector<ExactDecimal> orientation;
};
struct SourceRecord {
    std::filesystem::path path;
    std::string bytes;
};
struct ParameterTrace {
    std::string field, value, source;
};
struct InputOptions {
    std::optional<std::string> epsilon, max_boxes;
};
struct Scene {
    std::optional<std::array<Vec3, 2>> domain;
    std::optional<PoseInput> start, goal;
    std::optional<ExactDecimal> epsilon, robot_leg;
    std::optional<std::uint64_t> max_boxes;
    std::string
        requested_heuristic; // Input metadata only; no policy is implemented or silently selected.
    std::vector<Mesh> meshes;
    std::vector<NamedPoint> points;
    std::vector<NamedEdge> edges;
    std::vector<NamedFace> faces;
    std::vector<SourceRecord> sources;
    std::vector<ParameterTrace> parameters;
    std::vector<std::string> warnings;
    bool planning_input_complete() const;
};
Vec3 subtract(const Vec3 &, const Vec3 &);
Vec3 cross(const Vec3 &, const Vec3 &);
ExactDecimal dot(const Vec3 &, const Vec3 &);
Topology validate_topology(Mesh &mesh);
Mesh read_off(const std::filesystem::path &, std::vector<SourceRecord> &,
              std::vector<std::string> &);
Mesh read_cube(const std::filesystem::path &, std::vector<SourceRecord> &);
Scene load_input(const std::filesystem::path &, const InputOptions & = {});
std::string scene_report(const Scene &);
} // namespace paper_sss
