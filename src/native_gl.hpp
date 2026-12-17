#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <gl/GL.h>
#include <gl/GLU.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "instanced_boxes.hpp"
#include <map>
#include "paper_sss/viewer_model.hpp"
#include <array>
#include <vector>
#include <cmath>
namespace paper_sss {
namespace native {
struct Camera {
    double yaw = -25, pitch = 58, distance = 18;
    std::array<double, 3> focus{};
};
struct ViewRect {
    int x = 0, y = 0, w = 1, h = 1;
};
struct MeshDraw {
    std::vector<std::array<double, 9>> triangles;
    std::vector<std::array<float, 3>> normals;
    std::vector<std::string> sources;
    std::vector<std::array<double, 6>> segments;
    std::vector<std::array<double, 3>> points;
};
inline MeshDraw mesh_draw(const Scene &s) {
    MeshDraw out;
    for (const auto &m : s.meshes)
        for (std::size_t i = 0; i < m.triangles.size(); ++i) {
            std::array<double, 9> t{};
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    t[3 * j + k] = approximate(m.vertices[m.triangles[i][j]][k]);
            Eigen::Vector3d a(t[3] - t[0], t[4] - t[1], t[5] - t[2]),
                b(t[6] - t[0], t[7] - t[1], t[8] - t[2]);
            auto n = a.cross(b).normalized();
            out.triangles.push_back(t);
            out.normals.push_back({float(n.x()), float(n.y()), float(n.z())});
            out.sources.push_back(m.name + ":face:" + std::to_string(i));
        }
    std::map<std::string, Vec3> named;
    for (auto p : s.points) {
        named[p.name] = p.position;
        std::array<double, 3> v;
        for (int k = 0; k < 3; ++k)
            v[k] = approximate(p.position[k]);
        out.points.push_back(v);
    }
    for (auto e : s.edges) {
        std::array<double, 6> v;
        for (int k = 0; k < 3; ++k) {
            v[k] = approximate(named.at(e.p1)[k]);
            v[k + 3] = approximate(named.at(e.p2)[k]);
        }
        out.segments.push_back(v);
    }
    for (auto f : s.faces) {
        std::array<double, 9> v;
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                v[3 * j + k] = approximate(named.at(f.points[j])[k]);
        Eigen::Vector3d a(v[3] - v[0], v[4] - v[1], v[5] - v[2]),
            b(v[6] - v[0], v[7] - v[1], v[8] - v[2]);
        Eigen::Vector3d n = a.cross(b).normalized();
        out.triangles.push_back(v);
        out.normals.push_back({float(n.x()), float(n.y()), float(n.z())});
        out.sources.push_back("face:" + f.name);
    }
    return out;
}
inline std::array<unsigned char, 4> color(CellMark m) {
    switch (m) {
    case CellMark::Free:
        return {45, 195, 139, 160};
    case CellMark::Stuck:
        return {221, 74, 91, 150};
    case CellMark::Mixed:
        return {230, 173, 57, 135};
    case CellMark::Small:
        return {181, 127, 45, 130};
    case CellMark::Unresolved:
        return {179, 104, 235, 180};
    default:
        return {122, 147, 172, 105};
    }
}
class Renderer {
    InstancedBoxes instancing_;
    HDC dc_ = nullptr;
    HGLRC context_ = nullptr;
    GLuint font_ = 0;
    struct Vertex {
        float x, y, z;
        unsigned char r, g, b, a;
    };
    struct Batch {
        std::uint64_t revision = ~std::uint64_t(0);
        std::vector<Vertex> v;
        std::vector<std::size_t> visible;
        std::vector<BoxInstance> instances;
        InstancedBoxes::Buffer gpu;
        const DisplayBox *source = nullptr;
        std::size_t source_size = 0;
        std::size_t pixel_hidden = 0, frustum_hidden = 0;
    };
    std::array<Batch, 5> batches_;
    struct Matrices {
        double model[16]{}, projection[16]{};
        int viewport[4]{};
        Camera camera;
        bool valid = false;
    };
    std::array<Matrices, 5> matrices_;
    int height_ = 1;

  public:
    bool init(HWND window) {
        dc_ = GetDC(window);
        PIXELFORMATDESCRIPTOR p{};
        p.nSize = sizeof(p);
        p.nVersion = 1;
        p.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        p.iPixelType = PFD_TYPE_RGBA;
        p.cColorBits = 32;
        p.cDepthBits = 24;
        p.cAlphaBits = 8;
        auto index = ChoosePixelFormat(dc_, &p);
        if (!index || !SetPixelFormat(dc_, index, &p))
            return false;
        context_ = wglCreateContext(dc_);
        if (!context_ || !wglMakeCurrent(dc_, context_))
            return false;
        font_ = glGenLists(96);
        auto font = CreateFontW(-15, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, ANSI_CHARSET,
                                OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY,
                                FIXED_PITCH, L"Consolas");
        auto old = SelectObject(dc_, font);
        wglUseFontBitmapsA(dc_, 32, 96, font_);
        SelectObject(dc_, old);
        DeleteObject(font);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        instancing_.init();
        return true;
    }
    void shutdown(HWND window) {
        if (context_) {
            wglMakeCurrent(dc_, context_);
            if (instancing_.active()) {
                for (auto &batch : batches_)
                    instancing_.release(batch.gpu);
                instancing_.shutdown();
            }
            if (font_)
                glDeleteLists(font_, 96);
            wglMakeCurrent(nullptr, nullptr);
            wglDeleteContext(context_);
            context_ = nullptr;
        }
        if (dc_) {
            ReleaseDC(window, dc_);
            dc_ = nullptr;
        }
    }
    void begin(int w, int h) {
        height_ = h;
        wglMakeCurrent(dc_, context_);
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, w, h);
        glClearColor(.055f, .072f, .095f, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }
    void view(int index, const ViewRect &r, const Camera &camera) {
        glViewport(r.x, height_ - r.y - r.h, r.w, r.h);
        glEnable(GL_SCISSOR_TEST);
        glScissor(r.x, height_ - r.y - r.h, r.w, r.h);
        glClearColor(index ? .075f : .055f, index ? .09f : .072f, index ? .115f : .095f, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        gluPerspective(42, double(r.w) / std::max(1, r.h), std::max(1e-30, camera.distance * .001),
                       std::max(1e-27, camera.distance * 1000));
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glTranslated(0, 0, -camera.distance);
        glRotated(camera.pitch, 1, 0, 0);
        glRotated(camera.yaw, 0, 0, 1);
        auto &m = matrices_[index];
        glGetDoublev(GL_MODELVIEW_MATRIX, m.model);
        glGetDoublev(GL_PROJECTION_MATRIX, m.projection);
        glGetIntegerv(GL_VIEWPORT, m.viewport);
        m.camera = camera;
        m.valid = true;
        glEnable(GL_DEPTH_TEST);
        glDisable(GL_LIGHTING);
    }
    void text(const ViewRect &r, const std::string &label) {
        glDisable(GL_DEPTH_TEST);
        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glLoadIdentity();
        glOrtho(0, r.w, 0, r.h, -1, 1);
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glLoadIdentity();
        glColor4f(.9f, .94f, 1, 1);
        glRasterPos2i(8, r.h - 22);
        glListBase(font_ - 32);
        glCallLists(GLsizei(label.size()), GL_UNSIGNED_BYTE, label.c_str());
        glPopMatrix();
        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glMatrixMode(GL_MODELVIEW);
        glEnable(GL_DEPTH_TEST);
    }
    void line_box(const std::array<double, 3> &lo, const std::array<double, 3> &hi, const Camera &c,
                  std::array<unsigned char, 4> rgba, float width = 1) {
        static const unsigned edges[24] = {0, 1, 0, 2, 0, 4, 1, 3, 1, 5, 2, 3,
                                           2, 6, 3, 7, 4, 5, 4, 6, 5, 7, 6, 7};
        glLineWidth(width);
        glColor4ubv(rgba.data());
        glBegin(GL_LINES);
        for (auto code : edges)
            glVertex3d((code & 1 ? hi[0] : lo[0]) - c.focus[0],
                       (code & 2 ? hi[1] : lo[1]) - c.focus[1],
                       (code & 4 ? hi[2] : lo[2]) - c.focus[2]);
        glEnd();
        glLineWidth(1);
    }
    void boxes(int index, const std::vector<DisplayBox> &boxes, const Camera &camera,
               std::uint64_t revision, int filter, bool slice, double z, bool dragging) {
        auto &batch = batches_[index];
        const auto &m = matrices_[index];
        if (batch.revision != revision) {
            batch.revision = revision;
            batch.v.clear();
            batch.visible.clear();
            batch.instances.clear();
            batch.source = boxes.data();
            batch.source_size = boxes.size();
            batch.pixel_hidden = batch.frustum_hidden = 0;
            Eigen::Map<const Eigen::Matrix4d> p(m.projection), v(m.model);
            Eigen::Matrix4d pv = p * v;
            std::array<Eigen::Vector4d, 6> planes{pv.row(3).transpose() + pv.row(0).transpose(),
                                                  pv.row(3).transpose() - pv.row(0).transpose(),
                                                  pv.row(3).transpose() + pv.row(1).transpose(),
                                                  pv.row(3).transpose() - pv.row(1).transpose(),
                                                  pv.row(3).transpose() + pv.row(2).transpose(),
                                                  pv.row(3).transpose() - pv.row(2).transpose()};
            static const unsigned edges[24] = {0, 1, 0, 2, 0, 4, 1, 3, 1, 5, 2, 3,
                                               2, 6, 3, 7, 4, 5, 4, 6, 5, 7, 6, 7};
            const auto proxy_stride = std::max(std::size_t(1), (boxes.size() + 19999) / 20000);
            for (std::size_t source_index = 0; source_index < boxes.size(); ++source_index) {
                const auto &b = boxes[source_index];
                if (filter && int(b.mark) != filter - 1)
                    continue;
                if (slice && (z < b.lo[2] || b.hi[2] < z))
                    continue;
                if ((dragging || !instancing_.active()) && source_index % proxy_stride != 0) {
                    ++batch.pixel_hidden;
                    continue;
                }
                Eigen::Vector4d center(0, 0, 0, 1);
                double radius = 0, side = 0;
                for (int k = 0; k < 3; ++k) {
                    center[k] = (b.lo[k] + b.hi[k]) * .5 - camera.focus[k];
                    auto s = b.hi[k] - b.lo[k];
                    radius += s * s * .25;
                    side = std::max(side, s);
                }
                radius = std::sqrt(radius);
                bool outside = false;
                for (const auto &plane : planes)
                    if (plane.dot(center) + radius * plane.head<3>().norm() < 0) {
                        outside = true;
                        break;
                    }
                if (outside) {
                    ++batch.frustum_hidden;
                    continue;
                }
                double pixels = side * double(m.viewport[3]) /
                                (std::max(1e-30, std::abs((v * center)[2])) * .76);
                if (pixels < 1.1) {
                    ++batch.pixel_hidden;
                    continue;
                }
                auto rgba = color(b.mark);
                batch.visible.push_back(source_index);
                if (instancing_.active()) {
                    BoxInstance instance;
                    for (int k = 0; k < 3; ++k) {
                        instance.lo[k] = float(b.lo[k] - camera.focus[k]);
                        instance.hi[k] = float(b.hi[k] - camera.focus[k]);
                    }
                    for (int k = 0; k < 4; ++k)
                        instance.rgba[k] = rgba[k];
                    batch.instances.push_back(instance);
                } else
                    for (auto code : edges)
                        batch.v.push_back({float((code & 1 ? b.hi[0] : b.lo[0]) - camera.focus[0]),
                                           float((code & 2 ? b.hi[1] : b.lo[1]) - camera.focus[1]),
                                           float((code & 4 ? b.hi[2] : b.lo[2]) - camera.focus[2]),
                                           rgba[0], rgba[1], rgba[2], rgba[3]});
            }
            if (instancing_.active()) {
                instancing_.upload(batch.gpu, batch.instances);
            }
        }
        if (instancing_.active()) {
            Eigen::Map<const Eigen::Matrix4d> p(m.projection), v(m.model);
            Eigen::Matrix4f vp = (p * v).cast<float>();
            instancing_.draw(batch.gpu, vp.data());
        } else if (!batch.v.empty()) {
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, sizeof(Vertex), &batch.v[0].x);
            glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(Vertex), &batch.v[0].r);
            glDrawArrays(GL_LINES, 0, GLsizei(batch.v.size()));
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
        }
    }
    void mesh(const MeshDraw &mesh, const Camera &camera, float opacity,
              const std::string &highlight) {
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        glEnable(GL_COLOR_MATERIAL);
        GLfloat light[4] = {.3f, .5f, 1, 0}, ambient[4] = {.6f, .6f, .65f, 1};
        glLightfv(GL_LIGHT0, GL_POSITION, light);
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
        glDisable(GL_CULL_FACE);
        glDepthMask(GL_FALSE);
        glBegin(GL_TRIANGLES);
        for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
            if (mesh.sources[i] == highlight)
                glColor4f(1, .14f, .12f, .75f);
            else
                glColor4f(.65f, .69f, .75f, opacity);
            glNormal3fv(mesh.normals[i].data());
            const auto &t = mesh.triangles[i];
            for (int j = 0; j < 3; ++j)
                glVertex3d(t[3 * j] - camera.focus[0], t[3 * j + 1] - camera.focus[1],
                           t[3 * j + 2] - camera.focus[2]);
        }
        glEnd();
        glDepthMask(GL_TRUE);
        glDisable(GL_LIGHTING);
        glColor4f(.7f, .74f, .8f, .35f);
        if (mesh.triangles.size() < 20000) {
            glBegin(GL_LINES);
            for (const auto &t : mesh.triangles)
                for (int j = 0; j < 3; ++j)
                    for (int z : {j, (j + 1) % 3})
                        glVertex3d(t[3 * z] - camera.focus[0], t[3 * z + 1] - camera.focus[1],
                                   t[3 * z + 2] - camera.focus[2]);
            glEnd();
        }
    }
    void named_geometry(const MeshDraw &m, const Camera &c) {
        glColor4f(.8f, .85f, .95f, 1);
        glPointSize(5);
        glBegin(GL_POINTS);
        for (auto p : m.points)
            glVertex3d(p[0] - c.focus[0], p[1] - c.focus[1], p[2] - c.focus[2]);
        glEnd();
        glLineWidth(2);
        glBegin(GL_LINES);
        for (auto e : m.segments)
            for (int j = 0; j < 2; ++j)
                glVertex3d(e[3 * j] - c.focus[0], e[3 * j + 1] - c.focus[1],
                           e[3 * j + 2] - c.focus[2]);
        glEnd();
        glLineWidth(1);
    }
    void robot(const std::array<double, 3> &t, const std::array<double, 4> &q, double leg,
               const Camera &c, std::array<float, 4> rgba) {
        double w = q[0], x = q[1], y = q[2], z = q[3], n = w * w + x * x + y * y + z * z;
        if (n < 1e-300)
            return;
        std::array<double, 3> a{t[0] + leg * (w * w + x * x - y * y - z * z) / n,
                                t[1] + leg * 2 * (x * y + w * z) / n,
                                t[2] + leg * 2 * (x * z - w * y) / n},
            b{t[0] + leg * 2 * (x * y - w * z) / n,
              t[1] + leg * (w * w - x * x + y * y - z * z) / n,
              t[2] + leg * 2 * (y * z + w * x) / n};
        glDisable(GL_LIGHTING);
        glColor4fv(rgba.data());
        glBegin(GL_TRIANGLES);
        for (auto p : {t, a, b})
            glVertex3d(p[0] - c.focus[0], p[1] - c.focus[1], p[2] - c.focus[2]);
        glEnd();
        glLineWidth(2);
        glColor4f(rgba[0], rgba[1], rgba[2], 1);
        glBegin(GL_LINE_LOOP);
        for (auto p : {t, a, b})
            glVertex3d(p[0] - c.focus[0], p[1] - c.focus[1], p[2] - c.focus[2]);
        glEnd();
        glLineWidth(1);
        glPointSize(7);
        glBegin(GL_POINTS);
        glVertex3d(t[0] - c.focus[0], t[1] - c.focus[1], t[2] - c.focus[2]);
        glEnd();
    }
    void path(const std::vector<CanonicalWaypoint> &points, const Camera &c) {
        glLineWidth(2);
        glColor4f(.25f, .75f, 1, .9f);
        glBegin(GL_LINE_STRIP);
        for (const auto &p : points)
            glVertex3d(approximate(p.translation[0]) - c.focus[0],
                       approximate(p.translation[1]) - c.focus[1],
                       approximate(p.translation[2]) - c.focus[2]);
        glEnd();
        glLineWidth(1);
    }
    void axes(const Camera &c) {
        double length = c.distance * .08;
        glBegin(GL_LINES);
        glColor3f(1, .25f, .25f);
        glVertex3d(0, 0, 0);
        glVertex3d(length, 0, 0);
        glColor3f(.2f, 1, .4f);
        glVertex3d(0, 0, 0);
        glVertex3d(0, length, 0);
        glColor3f(.3f, .5f, 1);
        glVertex3d(0, 0, 0);
        glVertex3d(0, 0, length);
        glEnd();
    }
    NodeId pick(int index, int x, int y, const std::vector<DisplayBox> &boxes) {
        const auto &m = matrices_[index];
        if (!m.valid)
            return no_node;
        double ax, ay, az, bx, by, bz;
        if (!gluUnProject(x, height_ - y, 0, m.model, m.projection, m.viewport, &ax, &ay, &az) ||
            !gluUnProject(x, height_ - y, 1, m.model, m.projection, m.viewport, &bx, &by, &bz))
            return no_node;
        std::array<double, 3> origin{ax + m.camera.focus[0], ay + m.camera.focus[1],
                                     az + m.camera.focus[2]},
            direction{bx - ax, by - ay, bz - az};
        double best = 1e300;
        NodeId result = no_node;
        if (batches_[index].source != boxes.data() || batches_[index].source_size != boxes.size())
            return no_node;
        for (auto visible_index : batches_[index].visible) {
            const DisplayBox *box = &boxes[visible_index];
            auto id = box->id;
            double lo = 0, hi = 1;
            bool hit = true;
            for (int k = 0; k < 3; ++k) {
                if (std::abs(direction[k]) < 1e-30) {
                    if (origin[k] < box->lo[k] || box->hi[k] < origin[k])
                        hit = false;
                } else {
                    auto a = (box->lo[k] - origin[k]) / direction[k],
                         b = (box->hi[k] - origin[k]) / direction[k];
                    if (a > b)
                        std::swap(a, b);
                    lo = std::max(lo, a);
                    hi = std::min(hi, b);
                    if (lo > hi)
                        hit = false;
                }
            }
            if (hit && lo < best) {
                best = lo;
                result = id;
            }
        }
        return result;
    }
    std::size_t drawn(int i) const {
        return batches_[i].visible.size();
    }
    std::size_t pixel_hidden(int i) const {
        return batches_[i].pixel_hidden;
    }
    void finish() {
        glFlush();
        SwapBuffers(dc_);
    }
    bool instanced_boxes() const {
        return instancing_.active();
    }
    std::size_t box_buffer_bytes(int index) const {
        return batches_[index].instances.capacity() * sizeof(BoxInstance) +
               batches_[index].v.capacity() * sizeof(Vertex) +
               batches_[index].visible.capacity() * sizeof(std::size_t);
    }
    std::string version() const {
        auto p = glGetString(GL_VERSION);
        return p ? reinterpret_cast<const char *>(p) : "unavailable";
    }
    std::size_t bright_pixels(int w, int h) {
        std::vector<unsigned char> pixels(std::size_t(w) * h * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
        std::size_t count = 0;
        for (std::size_t i = 0; i < pixels.size(); i += 3)
            if (pixels[i] > 90 || pixels[i + 1] > 90 || pixels[i + 2] > 90)
                ++count;
        return count;
    }
};
} // namespace native
} // namespace paper_sss
