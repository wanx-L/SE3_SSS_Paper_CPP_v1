#include "paper_sss/obstacle_geometry.hpp"
#include "paper_sss/detail/computation_control.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
namespace paper_sss {
namespace {
Ratio Q(const char *s) {
    return Ratio(ExactDecimal::parse(s));
}
int sign(const Ratio &r) {
    return r.numerator.sign();
}
RationalPoint cross(const RationalPoint &a, const RationalPoint &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

// Division-free closed segment/triangle intersection, used only to certify mesh embedding.
ExactDecimal orient2(const Vec3 &a, const Vec3 &b, const Vec3 &c, int i, int j) {
    return (b[i] - a[i]) * (c[j] - a[j]) - (b[j] - a[j]) * (c[i] - a[i]);
}
bool in_triangle_plane(const Vec3 &p, const std::array<Vec3, 3> &t, int i, int j) {
    int area = orient2(t[0], t[1], t[2], i, j).sign();
    for (int k = 0; k < 3; ++k)
        if (area * orient2(t[k], t[(k + 1) % 3], p, i, j).sign() < 0)
            return false;
    return true;
}
bool segments2(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d, int i, int j) {
    for (int k : {i, j})
        if (std::max(a[k], b[k]) < std::min(c[k], d[k]) ||
            std::max(c[k], d[k]) < std::min(a[k], b[k]))
            return false;
    return orient2(a, b, c, i, j).sign() * orient2(a, b, d, i, j).sign() <= 0 &&
           orient2(c, d, a, i, j).sign() * orient2(c, d, b, i, j).sign() <= 0;
}
bool segment_triangle_intersects(const Vec3 &a, const Vec3 &b, const std::array<Vec3, 3> &t) {
    auto normal =
        paper_sss::cross(paper_sss::subtract(t[1], t[0]), paper_sss::subtract(t[2], t[0]));
    int drop = 0;
    while (drop < 3 && normal[drop].zero())
        ++drop;
    if (drop == 3)
        throw std::runtime_error("degenerate triangle in embedding predicate");
    int i = (drop + 1) % 3, j = (drop + 2) % 3;
    auto da = paper_sss::dot(normal, paper_sss::subtract(a, t[0])),
         db = paper_sss::dot(normal, paper_sss::subtract(b, t[0]));
    if (da.sign() && da.sign() == db.sign())
        return false;
    if (da.zero() && db.zero()) {
        if (in_triangle_plane(a, t, i, j) || in_triangle_plane(b, t, i, j))
            return true;
        for (int k = 0; k < 3; ++k)
            if (segments2(a, b, t[k], t[(k + 1) % 3], i, j))
                return true;
        return false;
    }
    if (da.zero())
        return in_triangle_plane(a, t, i, j);
    if (db.zero())
        return in_triangle_plane(b, t, i, j);
    int denominator = (db - da).sign(), area = orient2(t[0], t[1], t[2], i, j).sign();
    for (int k = 0; k < 3; ++k) {
        auto value = orient2(t[k], t[(k + 1) % 3], a, i, j) * db -
                     orient2(t[k], t[(k + 1) % 3], b, i, j) * da;
        if (value.sign() * denominator * area < 0)
            return false;
    }
    return true;
}
void certify_embedding(const Mesh &mesh, const std::vector<Feature> &triangles) {
    for (std::size_t i = 0; i < triangles.size(); ++i)
        for (std::size_t j = i + 1; j < triangles.size(); ++j) {
            if (j % 256 == 0)
                detail::computation_checkpoint();
            const auto &a = mesh.triangles[i];
            const auto &b = mesh.triangles[j];
            std::vector<std::size_t> shared;
            for (auto x : a)
                if (std::find(b.begin(), b.end(), x) != b.end())
                    shared.push_back(x);
            // Exact oriented-plane certificate: if the other triangle lies strictly to one side,
            // apart from the shared indexed face, there can be no additional self-intersection.
            auto plane_certificate = [&](const Triangle &first, const Triangle &second) {
                const auto &origin = mesh.vertices[first[0]];
                auto normal =
                    paper_sss::cross(paper_sss::subtract(mesh.vertices[first[1]], origin),
                                     paper_sss::subtract(mesh.vertices[first[2]], origin));
                int side = 0;
                for (auto index : second) {
                    auto value =
                        paper_sss::dot(normal, paper_sss::subtract(mesh.vertices[index], origin))
                            .sign();
                    if (!value) {
                        if (std::find(shared.begin(), shared.end(), index) == shared.end())
                            return false;
                    } else {
                        if (side && side != value)
                            return false;
                        side = value;
                    }
                }
                return side != 0;
            };
            if (plane_certificate(a, b) || plane_certificate(b, a))
                continue;
            bool disjoint = false;
            for (int axis = 0; axis < 3; ++axis) {
                auto amin = triangles[i].vertices[0][axis], amax = amin,
                     bmin = triangles[j].vertices[0][axis], bmax = bmin;
                for (int k = 1; k < 3; ++k) {
                    const auto &av = triangles[i].vertices[k][axis];
                    const auto &bv = triangles[j].vertices[k][axis];
                    if (av < amin)
                        amin = av;
                    if (amax < av)
                        amax = av;
                    if (bv < bmin)
                        bmin = bv;
                    if (bmax < bv)
                        bmax = bv;
                }
                if (amax < bmin || bmax < amin) {
                    disjoint = true;
                    break;
                }
            }
            if (disjoint)
                continue; // Exact interval separation certificate only; contacts still use geometry.
            bool invalid = false;
            if (shared.empty()) {
                std::array<Vec3, 3> at{mesh.vertices[a[0]], mesh.vertices[a[1]],
                                       mesh.vertices[a[2]]},
                    bt{mesh.vertices[b[0]], mesh.vertices[b[1]], mesh.vertices[b[2]]};
                for (int k = 0; k < 3; ++k)
                    invalid = invalid || segment_triangle_intersects(at[k], at[(k + 1) % 3], bt) ||
                              segment_triangle_intersects(bt[k], bt[(k + 1) % 3], at);
            } else if (shared.size() == 1) {
                std::vector<Vec3> ae, be;
                for (auto index : a)
                    if (index != shared[0])
                        ae.push_back(mesh.vertices[index]);
                for (auto index : b)
                    if (index != shared[0])
                        be.push_back(mesh.vertices[index]);
                std::array<Vec3, 3> at{mesh.vertices[a[0]], mesh.vertices[a[1]],
                                       mesh.vertices[a[2]]},
                    bt{mesh.vertices[b[0]], mesh.vertices[b[1]], mesh.vertices[b[2]]};
                invalid = segment_triangle_intersects(ae[0], ae[1], bt) ||
                          segment_triangle_intersects(be[0], be[1], at);
            } else if (shared.size() == 2) {
                auto origin = mesh.vertices[shared[0]],
                     u = paper_sss::subtract(mesh.vertices[shared[1]], origin);
                Vec3 av, bv;
                for (auto index : a)
                    if (index != shared[0] && index != shared[1])
                        av = paper_sss::subtract(mesh.vertices[index], origin);
                for (auto index : b)
                    if (index != shared[0] && index != shared[1])
                        bv = paper_sss::subtract(mesh.vertices[index], origin);
                auto na = paper_sss::cross(u, av);
                if (paper_sss::dot(na, bv).zero())
                    invalid = paper_sss::dot(na, paper_sss::cross(u, bv)).sign() >= 0;
            } else
                invalid = true;
            if (invalid)
                throw std::runtime_error(
                    "mesh self-intersection or unsupported self-touch: " + mesh.name + " faces " +
                    std::to_string(i) + "," + std::to_string(j));
        }
}
bool on_feature(const RationalPoint &p, const Feature &f) {
    if (f.vertices.size() == 1)
        return p == f.vertices[0];
    auto on_segment = [&](const RationalPoint &a, const RationalPoint &b) {
        auto u = vector_subtract(b, a), w = vector_subtract(p, a);
        if (cross(u, w) != RationalPoint{})
            return false;
        auto projection = vector_dot(u, w), length = vector_dot(u, u);
        return sign(projection) >= 0 && !(length < projection) && (!sign(length) ? p == a : true);
    };
    if (f.vertices.size() == 2)
        return on_segment(f.vertices[0], f.vertices[1]);
    auto u = vector_subtract(f.vertices[1], f.vertices[0]),
         v = vector_subtract(f.vertices[2], f.vertices[0]), n = cross(u, v);
    if (n == RationalPoint{})
        return on_segment(f.vertices[0], f.vertices[1]) ||
               on_segment(f.vertices[1], f.vertices[2]) || on_segment(f.vertices[2], f.vertices[0]);
    if (sign(vector_dot(n, vector_subtract(p, f.vertices[0]))))
        return false;
    for (int k = 0; k < 3; ++k)
        if (sign(vector_dot(cross(vector_subtract(f.vertices[(k + 1) % 3], f.vertices[k]),
                                  vector_subtract(p, f.vertices[k])),
                            n)) < 0)
            return false;
    return true;
}
PointLocation locate_solid(const std::vector<Feature> &triangles, const RationalPoint &p) {
    // Division-free determinant ray test. The caller has ruled out input-surface points.
    for (std::size_t attempt = 1; attempt <= 8 * triangles.size() + 1; ++attempt) {
        detail::computation_checkpoint();
        auto k = Ratio(ExactDecimal::parse(std::to_string(attempt)));
        RationalPoint direction{Q("1"), k, k * k};
        bool retry = false;
        std::size_t crossings = 0;
        for (const auto &t : triangles) {
            auto e1 = vector_subtract(t.vertices[1], t.vertices[0]),
                 e2 = vector_subtract(t.vertices[2], t.vertices[0]), h = cross(direction, e2),
                 w = vector_subtract(p, t.vertices[0]);
            auto determinant = vector_dot(e1, h);
            if (!sign(determinant)) {
                retry = true;
                break;
            }
            auto un = vector_dot(w, h);
            auto q = cross(w, e1);
            auto vn = vector_dot(direction, q), tn = vector_dot(e2, q);
            if (sign(determinant) < 0) {
                determinant = Q("0") - determinant;
                un = Q("0") - un;
                vn = Q("0") - vn;
                tn = Q("0") - tn;
            }
            if (sign(tn) <= 0 || sign(un) < 0 || sign(vn) < 0 || determinant < un + vn)
                continue;
            if (!sign(un) || !sign(vn) || un + vn == determinant) {
                retry = true;
                break;
            }
            ++crossings;
        }
        if (!retry)
            return crossings % 2 ? PointLocation::Inside : PointLocation::Outside;
    }
    throw std::runtime_error("exact ray degeneracy avoidance exhausted; no containment conclusion");
}

} // namespace
ObstacleGeometry::ObstacleGeometry(const Scene &scene) {
    for (const auto &mesh : scene.meshes) {
        std::vector<Feature> triangles;
        std::set<std::size_t> used;
        std::set<std::pair<std::size_t, std::size_t>> edges;
        for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
            const auto &t = mesh.triangles[i];
            Feature f;
            for (auto index : t) {
                if (index >= mesh.vertices.size())
                    throw std::runtime_error("mesh index out of range");
                f.vertices.push_back(rational_point(mesh.vertices[index]));
                used.insert(index);
            }
            auto n = cross(vector_subtract(f.vertices[1], f.vertices[0]),
                           vector_subtract(f.vertices[2], f.vertices[0]));
            if (!sign(vector_dot(n, n)))
                throw std::runtime_error("degenerate mesh facet");
            triangles.push_back(f);
            boundary_surfaces_.push_back(f);
            features_.push_back({f, mesh.name + ":face:" + std::to_string(i)});
            for (int j = 0; j < 3; ++j)
                edges.insert(std::minmax(t[j], t[(j + 1) % 3]));
        }
        certify_embedding(mesh, triangles);
        for (auto i : used)
            features_.push_back(
                {{{rational_point(mesh.vertices[i])}}, mesh.name + ":vertex:" + std::to_string(i)});
        for (auto e : edges)
            features_.push_back(
                {{{rational_point(mesh.vertices[e.first]),
                   rational_point(mesh.vertices[e.second])}},
                 mesh.name + ":edge:" + std::to_string(e.first) + "," + std::to_string(e.second)});
        // Independently count edge incidences; do not trust an uninitialized Topology flag.
        std::map<std::pair<std::size_t, std::size_t>, unsigned> incidence;
        for (auto t : mesh.triangles)
            for (int j = 0; j < 3; ++j)
                ++incidence[std::minmax(t[j], t[(j + 1) % 3])];
        bool closed = !triangles.empty();
        for (auto e : incidence) {
            if (e.second > 2)
                throw std::runtime_error("non-manifold mesh edge");
            closed = closed && e.second == 2;
        }
        if (closed) {
            DecimalBox box;
            const auto &first = mesh.vertices[*used.begin()];
            box.lo.assign(first.begin(), first.end());
            box.hi = box.lo;
            for (auto i : used)
                for (int axis = 0; axis < 3; ++axis) {
                    box.lo[axis] = std::min(box.lo[axis], mesh.vertices[i][axis]);
                    box.hi[axis] = std::max(box.hi[axis], mesh.vertices[i][axis]);
                }
            // A nondegenerate embedded closed surface on the six faces fills the cuboid boundary.
            bool cuboid = true;
            for (int axis = 0; axis < 3; ++axis)
                cuboid &= box.lo[axis] < box.hi[axis];
            for (const auto &triangle : triangles) {
                bool on_face = false;
                for (int axis = 0; axis < 3; ++axis)
                    for (const auto *limit : {&box.lo, &box.hi}) {
                        const Ratio bound((*limit)[axis]);
                        on_face |= triangle.vertices[0][axis] == bound &&
                                   triangle.vertices[1][axis] == bound &&
                                   triangle.vertices[2][axis] == bound;
                    }
                cuboid &= on_face;
            }
            if (cuboid)
                solid_boxes_.push_back(std::move(box));
            solids_.push_back(std::move(triangles));
        }
    }
    std::map<std::string, RationalPoint> points;
    for (const auto &p : scene.points) {
        auto value = rational_point(p.position);
        points.emplace(p.name, value);
        features_.push_back({{{value}}, "point:" + p.name});
        boundary_surfaces_.push_back({{value}});
    }
    for (const auto &e : scene.edges) {
        Feature value{{points.at(e.p1), points.at(e.p2)}};
        features_.push_back({value, "edge:" + e.name});
        boundary_surfaces_.push_back(value);
    }
    for (const auto &f : scene.faces) {
        Feature value{{points.at(f.points[0]), points.at(f.points[1]), points.at(f.points[2])}};
        features_.push_back({value, "face:" + f.name});
        boundary_surfaces_.push_back(value);
    }
}
bool ObstacleGeometry::contains_box(const DecimalBox &query) const {
    for (const auto &solid : solid_boxes_) {
        bool contained = true;
        for (int axis = 0; axis < 3; ++axis)
            contained &= !(query.lo[axis] < solid.lo[axis]) && !(solid.hi[axis] < query.hi[axis]);
        if (contained)
            return true;
    }
    return false;
}
PointLocation ObstacleGeometry::locate(const RationalPoint &p) const {
    for (const auto &f : boundary_surfaces_)
        if (on_feature(p, f))
            return PointLocation::Boundary;
    for (const auto &solid : solids_)
        if (locate_solid(solid, p) == PointLocation::Inside)
            return PointLocation::Inside;
    return PointLocation::Outside;
}
} // namespace paper_sss
