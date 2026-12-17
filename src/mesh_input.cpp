#include "paper_sss/scene.hpp"
#include <algorithm>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <queue>
namespace paper_sss {
Vec3 subtract(const Vec3 &a, const Vec3 &b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec3 cross(const Vec3 &a, const Vec3 &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
ExactDecimal dot(const Vec3 &a, const Vec3 &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
Topology validate_topology(Mesh &m) {
    const auto original_triangles = m.triangles;
    if (m.vertices.empty() || m.triangles.empty())
        throw std::runtime_error("mesh needs vertices and triangles: " + m.name);
    struct Use {
        std::size_t face, a, b;
    };
    using Edge = std::pair<std::size_t, std::size_t>;
    std::map<Edge, std::vector<Use>> uses;
    std::set<Triangle> unique;
    std::vector<std::vector<std::size_t>> incident(m.vertices.size());
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        const auto f = m.triangles[i];
        for (auto v : f)
            if (v >= m.vertices.size())
                throw std::runtime_error("face index outside vertex array: " + m.name);
        auto normal = cross(subtract(m.vertices[f[1]], m.vertices[f[0]]),
                            subtract(m.vertices[f[2]], m.vertices[f[0]]));
        if (normal[0].zero() && normal[1].zero() && normal[2].zero())
            throw std::runtime_error("exactly zero-area triangle: " + m.name);
        auto sorted = f;
        std::sort(sorted.begin(), sorted.end());
        if (!unique.insert(sorted).second)
            throw std::runtime_error("duplicate triangle: " + m.name);
        for (std::size_t j = 0; j < 3; ++j) {
            auto a = f[j], b = f[(j + 1) % 3];
            uses[std::minmax(a, b)].push_back({i, a, b});
            incident[a].push_back(i);
        }
    }
    Topology out;
    out.edges = uses.size();
    std::vector<std::vector<std::pair<std::size_t, bool>>> adj(m.triangles.size());
    for (const auto &entry : uses) {
        const auto &u = entry.second;
        if (u.size() > 2)
            throw std::runtime_error("nonmanifold edge: " + m.name);
        if (u.size() == 1)
            ++out.boundary_edges;
        else {
            bool same = u[0].a == u[1].a;
            adj[u[0].face].push_back({u[1].face, same});
            adj[u[1].face].push_back({u[0].face, same});
        }
    }
    // Every vertex link must form one cycle (interior) or one path (boundary).
    for (std::size_t v = 0; v < incident.size(); ++v) {
        if (incident[v].empty()) {
            ++out.unused_vertices;
            continue;
        }
        std::map<std::size_t, std::vector<std::size_t>> link;
        for (auto i : incident[v]) {
            const auto &f = m.triangles[i];
            std::vector<std::size_t> other;
            for (auto x : f)
                if (x != v)
                    other.push_back(x);
            link[other[0]].push_back(other[1]);
            link[other[1]].push_back(other[0]);
        }
        std::size_t ends = 0;
        for (const auto &e : link) {
            if (e.second.size() == 1)
                ++ends;
            else if (e.second.size() != 2)
                throw std::runtime_error("nonmanifold vertex degree: " + m.name);
        }
        if (ends != 0 && ends != 2)
            throw std::runtime_error("invalid vertex boundary: " + m.name);
        std::set<std::size_t> visited;
        std::queue<std::size_t> q;
        q.push(link.begin()->first);
        visited.insert(link.begin()->first);
        while (!q.empty()) {
            auto a = q.front();
            q.pop();
            for (auto b : link[a])
                if (visited.insert(b).second)
                    q.push(b);
        }
        if (visited.size() != link.size())
            throw std::runtime_error("disconnected vertex fan: " + m.name);
    }
    std::vector<int> flipped(m.triangles.size(), -1);
    std::vector<std::vector<std::size_t>> components;
    for (std::size_t root = 0; root < flipped.size(); ++root) {
        if (flipped[root] >= 0)
            continue;
        ++out.components;
        components.emplace_back();
        std::queue<std::size_t> q;
        q.push(root);
        flipped[root] = 0;
        while (!q.empty()) {
            auto i = q.front();
            q.pop();
            components.back().push_back(i);
            for (auto [j, same] : adj[i]) {
                int want = flipped[i] ^ (same ? 1 : 0);
                if (flipped[j] >= 0 && flipped[j] != want)
                    throw std::runtime_error("nonorientable surface: " + m.name);
                if (flipped[j] < 0) {
                    flipped[j] = want;
                    q.push(j);
                }
            }
        }
    }
    out.input_orientation_consistent =
        std::all_of(flipped.begin(), flipped.end(), [](int f) { return f == 0; });
    for (std::size_t i = 0; i < flipped.size(); ++i)
        if (flipped[i])
            std::swap(m.triangles[i][1], m.triangles[i][2]);
    for (const auto &component : components) {
        bool closed = true;
        ExactDecimal volume;
        for (auto i : component) {
            auto f = m.triangles[i];
            for (std::size_t j = 0; j < 3; ++j)
                if (uses[std::minmax(f[j], f[(j + 1) % 3])].size() != 2)
                    closed = false;
            volume = volume + dot(m.vertices[f[0]], cross(m.vertices[f[1]], m.vertices[f[2]]));
        }
        if (closed) {
            if (volume.zero())
                throw std::runtime_error("closed component has zero signed volume: " + m.name);
            if (volume.sign() < 0)
                for (auto i : component) {
                    std::swap(m.triangles[i][1], m.triangles[i][2]);
                    flipped[i] ^= 1;
                }
        }
    }
    m.edges.clear();
    for (const auto &e : uses) {
        MeshEdge edge;
        edge.vertices = {e.first.first, e.first.second};
        for (const auto &u : e.second)
            edge.faces.push_back(u.face);
        m.edges.push_back(std::move(edge));
    }
    m.vertex_faces = incident;
    out.diagnostic_orientation_changes = std::size_t(std::count(flipped.begin(), flipped.end(), 1));
    // Normalized orientation above exists only for internal topology/volume diagnostics.
    // Never rewrite the oriented surface supplied by the user.
    m.triangles = original_triangles;
    out.reoriented_faces = 0;
    out.closed = out.boundary_edges == 0;
    return m.topology = out;
}
namespace {
std::string read_bytes(const std::filesystem::path &p, std::vector<SourceRecord> &sources) {
    std::ifstream f(p, std::ios::binary);
    if (!f)
        throw std::runtime_error("cannot open input: " + p.u8string());
    f.seekg(0, std::ios::end);
    auto n = f.tellg();
    if (n < 0 || n > 64 * 1024 * 1024)
        throw std::runtime_error("input exceeds 64 MiB resource limit");
    f.seekg(0);
    std::string bytes(std::size_t(n), '\0');
    if (n && !f.read(bytes.data(), n))
        throw std::runtime_error("cannot read complete input");
    sources.push_back({std::filesystem::absolute(p).lexically_normal(), bytes});
    if (bytes.size() >= 3 && bytes.substr(0, 3) == "\xef\xbb\xbf")
        bytes.erase(0, 3);
    return bytes;
}
std::vector<std::string> tokens(const std::string &s) {
    std::vector<std::string> out;
    std::istringstream lines(s);
    std::string line;
    while (std::getline(lines, line)) {
        line = line.substr(0, line.find('#'));
        std::istringstream row(line);
        std::string t;
        while (row >> t)
            out.push_back(t);
    }
    return out;
}
struct Cursor {
    std::vector<std::string> t;
    std::size_t i = 0;
    std::string next() {
        if (i == t.size())
            throw std::runtime_error("truncated mesh input");
        return t[i++];
    }
    std::size_t count() {
        auto n = ExactDecimal::parse(next()).unsigned_integer();
        if (n > 2000000)
            throw std::runtime_error("mesh count resource limit");
        return std::size_t(n);
    }
    Vec3 vec() {
        return {ExactDecimal::parse(next()), ExactDecimal::parse(next()),
                ExactDecimal::parse(next())};
    }
};
} // namespace
Mesh read_off(const std::filesystem::path &p, std::vector<SourceRecord> &sources,
              std::vector<std::string> &warnings) {
    Cursor in{tokens(read_bytes(p, sources))};
    auto header = in.next();
    if (header != "OFF" && header != "NOFF")
        throw std::runtime_error("expected OFF or NOFF");
    auto nv = in.count(), nf = in.count();
    in.count();
    if (!nv || !nf)
        throw std::runtime_error("OFF requires positive vertex/face counts");
    std::size_t stride = 3;
    if (header == "NOFF") {
        auto remaining = in.t.size() - in.i;
        if (remaining == nv * 6 + nf * 4)
            stride = 6;
        else if (remaining == nv * 3 + nf * 4) {
            warnings.push_back(p.u8string() +
                               ": NOFF header without normals accepted as legacy triangular OFF");
        } else
            throw std::runtime_error(
                "unsupported NOFF layout (requires 3/6 vertex components and triangular faces)");
    }
    Mesh m;
    m.name = p.stem().u8string();
    m.vertices.reserve(nv);
    m.triangles.reserve(nf);
    for (std::size_t i = 0; i < nv; ++i) {
        m.vertices.push_back(in.vec());
        if (stride == 6)
            in.vec();
    }
    for (std::size_t i = 0; i < nf; ++i) {
        if (in.count() != 3)
            throw std::runtime_error(
                "nontriangular OFF face: triangulate explicitly before import");
        m.triangles.push_back({in.count(), in.count(), in.count()});
    }
    if (in.i != in.t.size())
        throw std::runtime_error("unexpected trailing OFF tokens");
    validate_topology(m);
    return m;
}
Mesh read_cube(const std::filesystem::path &p, std::vector<SourceRecord> &sources) {
    Cursor in{tokens(read_bytes(p, sources))};
    if (in.next() != "CUBE")
        throw std::runtime_error("expected CUBE header");
    auto o = in.vec(), a = in.vec(), b = in.vec(), c = in.vec();
    if (in.i != in.t.size())
        throw std::runtime_error("unexpected CUBE tokens");
    if (dot(a, cross(b, c)).zero())
        throw std::runtime_error("exactly degenerate CUBE basis");
    Mesh m;
    m.name = p.stem().u8string();
    for (int k = 0; k < 2; ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 2; ++i) {
                Vec3 v = o;
                for (int d = 0; d < 3; ++d) {
                    if (i)
                        v[d] = v[d] + a[d];
                    if (j)
                        v[d] = v[d] + b[d];
                    if (k)
                        v[d] = v[d] + c[d];
                }
                m.vertices.push_back(v);
            }
    m.triangles = {{0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5}, {0, 4, 5}, {0, 5, 1},
                   {2, 3, 7}, {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3}};
    validate_topology(m);
    return m;
}
} // namespace paper_sss
