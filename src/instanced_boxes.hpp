#pragma once
#include <windows.h>
#include <gl/GL.h>
#include <array>
#include <cstddef>
#include <vector>
namespace paper_sss {
namespace native {
struct BoxInstance {
    float lo[3], hi[3];
    unsigned char rgba[4];
};
static_assert(sizeof(BoxInstance) == 28, "compact GPU box instance");
// Optional OpenGL 3.3 path. The exact geometry backend never depends on this.
class InstancedBoxes {
#define GL_FN(ret, name, ...)                                                                      \
    using name##Type = ret(APIENTRY *)(__VA_ARGS__);                                               \
    name##Type name = nullptr;
    GL_FN(GLuint, glCreateShader, GLenum)
    GL_FN(void, glShaderSource, GLuint, GLsizei, const char *const *, const GLint *)
    GL_FN(void, glCompileShader, GLuint)
    GL_FN(void, glGetShaderiv, GLuint, GLenum, GLint *)
    GL_FN(void, glDeleteShader, GLuint)
    GL_FN(GLuint, glCreateProgram, void)
    GL_FN(void, glAttachShader, GLuint, GLuint)
    GL_FN(void, glLinkProgram, GLuint)
    GL_FN(void, glGetProgramiv, GLuint, GLenum, GLint *)
    GL_FN(void, glDeleteProgram, GLuint)
    GL_FN(void, glUseProgram, GLuint)
    GL_FN(GLint, glGetUniformLocation, GLuint, const char *)
    GL_FN(void, glUniformMatrix4fv, GLint, GLsizei, GLboolean, const GLfloat *)
    GL_FN(void, glGenBuffers, GLsizei, GLuint *)
    GL_FN(void, glDeleteBuffers, GLsizei, const GLuint *)
    GL_FN(void, glBindBuffer, GLenum, GLuint)
    GL_FN(void, glBufferData, GLenum, std::ptrdiff_t, const void *, GLenum)
    GL_FN(void, glGenVertexArrays, GLsizei, GLuint *)
    GL_FN(void, glDeleteVertexArrays, GLsizei, const GLuint *)
    GL_FN(void, glBindVertexArray, GLuint)
    GL_FN(void, glEnableVertexAttribArray, GLuint)
    GL_FN(void, glVertexAttribPointer, GLuint, GLint, GLenum, GLboolean, GLsizei, const void *)
    GL_FN(void, glVertexAttribDivisor, GLuint, GLuint)
    GL_FN(void, glDrawArraysInstanced, GLenum, GLint, GLsizei, GLsizei)
#undef GL_FN
    GLuint program_ = 0, corners_ = 0;
    GLint matrix_ = -1;
    GLuint compile(GLenum kind, const char *text) {
        auto shader = glCreateShader(kind);
        glShaderSource(shader, 1, &text, nullptr);
        glCompileShader(shader);
        GLint ok = 0;
        glGetShaderiv(shader, 0x8B81, &ok);
        if (!ok) {
            glDeleteShader(shader);
            return 0;
        }
        return shader;
    }

  public:
    struct Buffer {
        GLuint vao = 0, instances = 0;
        std::size_t count = 0;
    };
    bool active() const {
        return program_ != 0;
    }
    bool init() {
#define LOAD(name)                                                                                 \
    name = reinterpret_cast<name##Type>(wglGetProcAddress(#name));                                 \
    if (!name || reinterpret_cast<std::size_t>(name) <= 3 ||                                       \
        reinterpret_cast<std::size_t>(name) == ~std::size_t(0))                                    \
        return false;
        LOAD(glCreateShader)
        LOAD(glShaderSource)
        LOAD(glCompileShader)
        LOAD(glGetShaderiv)
        LOAD(glDeleteShader)
        LOAD(glCreateProgram)
        LOAD(glAttachShader)
        LOAD(glLinkProgram)
        LOAD(glGetProgramiv)
        LOAD(glDeleteProgram)
        LOAD(glUseProgram)
        LOAD(glGetUniformLocation)
        LOAD(glUniformMatrix4fv)
        LOAD(glGenBuffers)
        LOAD(glDeleteBuffers)
        LOAD(glBindBuffer)
        LOAD(glBufferData)
        LOAD(glGenVertexArrays)
        LOAD(glDeleteVertexArrays)
        LOAD(glBindVertexArray)
        LOAD(glEnableVertexAttribArray)
        LOAD(glVertexAttribPointer)
        LOAD(glVertexAttribDivisor)
        LOAD(glDrawArraysInstanced)
#undef LOAD
        const char *vertex = "#version 330\nlayout(location=0)in vec3 corner;layout(location=1)in "
                             "vec3 lo;layout(location=2)in vec3 hi;layout(location=3)in vec4 "
                             "color;uniform mat4 vp;out vec4 tint;void "
                             "main(){gl_Position=vp*vec4(mix(lo,hi,corner),1.0);tint=color;}";
        const char *fragment = "#version 330\nin vec4 tint;out vec4 frag;void main(){frag=tint;}";
        auto vs = compile(0x8B31, vertex), fs = compile(0x8B30, fragment);
        if (!vs || !fs) {
            if (vs)
                glDeleteShader(vs);
            if (fs)
                glDeleteShader(fs);
            return false;
        }
        auto program = glCreateProgram();
        glAttachShader(program, vs);
        glAttachShader(program, fs);
        glLinkProgram(program);
        glDeleteShader(vs);
        glDeleteShader(fs);
        GLint ok = 0;
        glGetProgramiv(program, 0x8B82, &ok);
        if (!ok) {
            glDeleteProgram(program);
            return false;
        }
        program_ = program;
        matrix_ = glGetUniformLocation(program_, "vp");
        static constexpr unsigned edges[24] = {0, 1, 0, 2, 0, 4, 1, 3, 1, 5, 2, 3,
                                               2, 6, 3, 7, 4, 5, 4, 6, 5, 7, 6, 7};
        std::array<float, 72> vertices{};
        for (int i = 0; i < 24; ++i)
            for (int k = 0; k < 3; ++k)
                vertices[3 * i + k] = edges[i] & (1u << k) ? 1.0f : 0.0f;
        glGenBuffers(1, &corners_);
        glBindBuffer(0x8892, corners_);
        glBufferData(0x8892, sizeof(vertices), vertices.data(), 0x88E4);
        glBindBuffer(0x8892, 0);
        return true;
    }
    void upload(Buffer &b, const std::vector<BoxInstance> &data) {
        if (!b.vao) {
            glGenVertexArrays(1, &b.vao);
            glGenBuffers(1, &b.instances);
        }
        b.count = data.size();
        glBindVertexArray(b.vao);
        glBindBuffer(0x8892, corners_);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, nullptr);
        glBindBuffer(0x8892, b.instances);
        glBufferData(0x8892, std::ptrdiff_t(data.size() * sizeof(BoxInstance)), data.data(),
                     0x88E8);
        for (GLuint i = 1; i <= 3; ++i) {
            glEnableVertexAttribArray(i);
            glVertexAttribPointer(i, i == 3 ? 4 : 3, i == 3 ? GL_UNSIGNED_BYTE : GL_FLOAT,
                                  i == 3 ? GL_TRUE : GL_FALSE, sizeof(BoxInstance),
                                  reinterpret_cast<void *>(std::size_t(i == 1   ? 0
                                                                       : i == 2 ? 12
                                                                                : 24)));
            glVertexAttribDivisor(i, 1);
        }
        glBindVertexArray(0);
        glBindBuffer(0x8892, 0);
    }
    void draw(const Buffer &b, const float *matrix) {
        if (!b.count)
            return;
        glUseProgram(program_);
        glUniformMatrix4fv(matrix_, 1, GL_FALSE, matrix);
        glBindVertexArray(b.vao);
        glDrawArraysInstanced(GL_LINES, 0, 24, GLsizei(b.count));
        glBindVertexArray(0);
        glUseProgram(0);
    }
    void release(Buffer &b) {
        if (b.instances)
            glDeleteBuffers(1, &b.instances);
        if (b.vao)
            glDeleteVertexArrays(1, &b.vao);
        b = {};
    }
    void shutdown() {
        if (corners_)
            glDeleteBuffers(1, &corners_);
        if (program_)
            glDeleteProgram(program_);
        corners_ = program_ = 0;
    }
};
} // namespace native
} // namespace paper_sss
