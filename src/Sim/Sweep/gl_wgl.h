#pragma once

// WGL OpenGL 3.3 core 上下文 + 函数指针加载(Qt-free / 无第三方依赖)。
// Windows SDK 的 <GL/gl.h> 只声明 GL 1.1;本文件补齐 Phase 2 GPU 采样所需的 GL 1.5+
// 常量与函数指针(经 wglGetProcAddress 加载)。Sim 内核不依赖 Qt/OCCT 的 GL 封装。

// 避免 windows.h 的 min/max 宏污染 std::min/std::max。
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>

#include <cstddef>
#include <string>

namespace camx::sim {

// ---- GL 1.5+ 常量(gl.h 仅含 GL 1.1)----
#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER 0x8892
#endif
#ifndef GL_ELEMENT_ARRAY_BUFFER
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#endif
#ifndef GL_STATIC_DRAW
#define GL_STATIC_DRAW 0x88E4
#endif
#ifndef GL_VERTEX_SHADER
#define GL_VERTEX_SHADER 0x8B31
#endif
#ifndef GL_FRAGMENT_SHADER
#define GL_FRAGMENT_SHADER 0x8B30
#endif
#ifndef GL_COMPILE_STATUS
#define GL_COMPILE_STATUS 0x8B81
#endif
#ifndef GL_LINK_STATUS
#define GL_LINK_STATUS 0x8B82
#endif
#ifndef GL_INFO_LOG_LENGTH
#define GL_INFO_LOG_LENGTH 0x8B84
#endif
#ifndef GL_TEXTURE0
#define GL_TEXTURE0 0x84C0
#endif
#ifndef GL_RG
#define GL_RG 0x8227
#endif
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif
#ifndef GL_RG32F
#define GL_RG32F 0x8230
#endif
#ifndef GL_DEPTH_COMPONENT24
#define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_FRAMEBUFFER
#define GL_FRAMEBUFFER 0x8D40
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_DEPTH_ATTACHMENT
#define GL_DEPTH_ATTACHMENT 0x8D00
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#endif
#ifndef GL_RENDERBUFFER
#define GL_RENDERBUFFER 0x8D41
#endif
#ifndef GL_READ_FRAMEBUFFER
#define GL_READ_FRAMEBUFFER 0x8CA8
#endif
#ifndef GL_UNIFORM_BUFFER
#define GL_UNIFORM_BUFFER 0x8A11
#endif
#ifndef GL_INVALID_INDEX
#define GL_INVALID_INDEX 0xFFFFFFFFu
#endif
#ifndef GL_PIXEL_PACK_BUFFER
#define GL_PIXEL_PACK_BUFFER 0x88EB
#endif
#ifndef GL_STREAM_READ
#define GL_STREAM_READ 0x88E1
#endif
#ifndef GL_STREAM_DRAW
#define GL_STREAM_DRAW 0x88E0
#endif
#ifndef GL_MAP_READ_BIT
#define GL_MAP_READ_BIT 0x0001
#endif
#ifndef GL_SYNC_GPU_COMMANDS_COMPLETE
#define GL_SYNC_GPU_COMMANDS_COMPLETE 0x9117
#endif
#ifndef GL_SYNC_FLUSH_COMMANDS_BIT
#define GL_SYNC_FLUSH_COMMANDS_BIT 0x00000001
#endif
#ifndef GL_ALREADY_SIGNALED
#define GL_ALREADY_SIGNALED 0x911A
#endif
#ifndef GL_TIMEOUT_EXPIRED
#define GL_TIMEOUT_EXPIRED 0x911B
#endif
#ifndef GL_CONDITION_SATISFIED
#define GL_CONDITION_SATISFIED 0x911C
#endif
#ifndef GL_WAIT_FAILED
#define GL_WAIT_FAILED 0x911D
#endif
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#endif

// WGL_ARB_create_context 常量
#define WGL_CONTEXT_MAJOR_VERSION_ARB 0x2091
#define WGL_CONTEXT_MINOR_VERSION_ARB 0x2092
#define WGL_CONTEXT_PROFILE_MASK_ARB 0x9126
#define WGL_CONTEXT_CORE_PROFILE_BIT_ARB 0x00000001
#define WGL_CONTEXT_FLAGS_ARB 0x2094

using GLsizeiptr = std::ptrdiff_t;
using GLintptr = std::ptrdiff_t; // glBufferSubData 的偏移量参数类型
using GLchar = char; // gl.h(GL 1.1)未定义 GLchar,GLSL 源字符串 / 日志使用
using GLsync = void*; // GL 3.2 同步对象(gl.h 1.1 未定义)
using GLuint64 = std::uint64_t; // glClientWaitSync 超时参数类型

// ---- GL 3.x 函数指针集合 ----
struct GlProc {
    // shader / program
    using PFNGLCREATESHADER = GLuint(APIENTRY*)(GLenum);
    using PFNGLSHADERSOURCE = void(APIENTRY*)(GLuint, GLsizei, const GLchar* const*, const GLint*);
    using PFNGLCOMPILESHADER = void(APIENTRY*)(GLuint);
    using PFNGLGETSHADERIV = void(APIENTRY*)(GLuint, GLenum, GLint*);
    using PFNGLGETSHADERINFOLOG = void(APIENTRY*)(GLuint, GLsizei, GLsizei*, GLchar*);
    using PFNGLDELETESHADER = void(APIENTRY*)(GLuint);
    using PFNGLCREATEPROGRAM = GLuint(APIENTRY*)();
    using PFNGLATTACHSHADER = void(APIENTRY*)(GLuint, GLuint);
    using PFNGLLINKPROGRAM = void(APIENTRY*)(GLuint);
    using PFNGLGETPROGRAMIV = void(APIENTRY*)(GLuint, GLenum, GLint*);
    using PFNGLGETPROGRAMINFOLOG = void(APIENTRY*)(GLuint, GLsizei, GLsizei*, GLchar*);
    using PFNGLUSEPROGRAM = void(APIENTRY*)(GLuint);
    using PFNGLDELETEPROGRAM = void(APIENTRY*)(GLuint);
    using PFNGLGETUNIFORMLOCATION = GLint(APIENTRY*)(GLuint, const GLchar*);
    using PFNGLUNIFORM1I = void(APIENTRY*)(GLint, GLint);
    using PFNGLUNIFORM1F = void(APIENTRY*)(GLint, GLfloat);
    using PFNGLUNIFORM2F = void(APIENTRY*)(GLint, GLfloat, GLfloat);
    using PFNGLUNIFORM3F = void(APIENTRY*)(GLint, GLfloat, GLfloat, GLfloat);
    // buffer / VAO / attrib
    using PFNGLGENBUFFERS = void(APIENTRY*)(GLsizei, GLuint*);
    using PFNGLBINDBUFFER = void(APIENTRY*)(GLenum, GLuint);
    using PFNGLBUFFERDATA = void(APIENTRY*)(GLenum, GLsizeiptr, const void*, GLenum);
    using PFNGLBUFFERSUBDATA = void(APIENTRY*)(GLenum, GLintptr, GLsizeiptr, const void*);
    using PFNGLDELETEBUFFERS = void(APIENTRY*)(GLsizei, const GLuint*);
    using PFNGLGENVERTEXARRAYS = void(APIENTRY*)(GLsizei, GLuint*);
    using PFNGLBINDVERTEXARRAY = void(APIENTRY*)(GLuint);
    using PFNGLDELETEVERTEXARRAYS = void(APIENTRY*)(GLsizei, const GLuint*);
    using PFNGLENABLEVERTEXATTRIBARRAY = void(APIENTRY*)(GLuint);
    using PFNGLDISABLEVERTEXATTRIBARRAY = void(APIENTRY*)(GLuint);
    using PFNGLVERTEXATTRIBPOINTER = void(APIENTRY*)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);
    using PFNGLVERTEXATTRIBIPOINTER = void(APIENTRY*)(GLuint, GLint, GLenum, GLsizei, const void*);
    using PFNGLVERTEXATTRIBDIVISOR = void(APIENTRY*)(GLuint, GLuint);
    using PFNGLDRAWELEMENTSINSTANCED = void(APIENTRY*)(GLenum, GLsizei, GLenum, const void*, GLsizei);
    using PFNGLDRAWARRAYSINSTANCED = void(APIENTRY*)(GLenum, GLint, GLsizei, GLsizei);
    // framebuffer / renderbuffer
    using PFNGLGENFRAMEBUFFERS = void(APIENTRY*)(GLsizei, GLuint*);
    using PFNGLBINDFRAMEBUFFER = void(APIENTRY*)(GLenum, GLuint);
    using PFNGLFRAMEBUFFERTEXTURE2D = void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint, GLint);
    using PFNGLFRAMEBUFFERRENDERBUFFER = void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint);
    using PFNGLCHECKFRAMEBUFFERSTATUS = GLenum(APIENTRY*)(GLenum);
    using PFNGLDELETEFRAMEBUFFERS = void(APIENTRY*)(GLsizei, const GLuint*);
    using PFNGLGENRENDERBUFFERS = void(APIENTRY*)(GLsizei, GLuint*);
    using PFNGLBINDRENDERBUFFER = void(APIENTRY*)(GLenum, GLuint);
    using PFNGLRENDERBUFFERSTORAGE = void(APIENTRY*)(GLenum, GLenum, GLsizei, GLsizei);
    using PFNGLDELETERENDERBUFFERS = void(APIENTRY*)(GLsizei, const GLuint*);
    using PFNGLACTIVETEXTURE = void(APIENTRY*)(GLenum);
    // uniform buffer(Phase 3 母线段 std430 / 位姿逆矩阵上传)
    using PFNGLBINDBUFFERBASE = void(APIENTRY*)(GLenum, GLuint, GLuint);
    using PFNGLGETUNIFORMBLOCKINDEX = GLuint(APIENTRY*)(GLuint, const GLchar*);
    using PFNGLUNIFORMBLOCKBINDING = void(APIENTRY*)(GLuint, GLuint, GLuint);
    // sync / PBO(Phase 6 异步回读)
    using PFNGLFENCESYNC = GLsync(APIENTRY*)(GLenum, GLbitfield);
    using PFNGLCLIENTWAITSYNC = GLenum(APIENTRY*)(GLsync, GLbitfield, GLuint64);
    using PFNGLDELETESYNC = void(APIENTRY*)(GLsync);
    using PFNGLMAPBUFFERRANGE = void*(APIENTRY*)(GLenum, GLintptr, GLsizeiptr, GLbitfield);
    using PFNGLUNMAPBUFFER = GLboolean(APIENTRY*)(GLenum);

    PFNGLCREATESHADER createShader = nullptr;
    PFNGLSHADERSOURCE shaderSource = nullptr;
    PFNGLCOMPILESHADER compileShader = nullptr;
    PFNGLGETSHADERIV getShaderiv = nullptr;
    PFNGLGETSHADERINFOLOG getShaderInfoLog = nullptr;
    PFNGLDELETESHADER deleteShader = nullptr;
    PFNGLCREATEPROGRAM createProgram = nullptr;
    PFNGLATTACHSHADER attachShader = nullptr;
    PFNGLLINKPROGRAM linkProgram = nullptr;
    PFNGLGETPROGRAMIV getProgramiv = nullptr;
    PFNGLGETPROGRAMINFOLOG getProgramInfoLog = nullptr;
    PFNGLUSEPROGRAM useProgram = nullptr;
    PFNGLDELETEPROGRAM deleteProgram = nullptr;
    PFNGLGETUNIFORMLOCATION getUniformLocation = nullptr;
    PFNGLUNIFORM1I uniform1i = nullptr;
    PFNGLUNIFORM1F uniform1f = nullptr;
    PFNGLUNIFORM2F uniform2f = nullptr;
    PFNGLUNIFORM3F uniform3f = nullptr;
    PFNGLGENBUFFERS genBuffers = nullptr;
    PFNGLBINDBUFFER bindBuffer = nullptr;
    PFNGLBUFFERDATA bufferData = nullptr;
    PFNGLDELETEBUFFERS deleteBuffers = nullptr;
    PFNGLGENVERTEXARRAYS genVertexArrays = nullptr;
    PFNGLBINDVERTEXARRAY bindVertexArray = nullptr;
    PFNGLDELETEVERTEXARRAYS deleteVertexArrays = nullptr;
    PFNGLENABLEVERTEXATTRIBARRAY enableVertexAttribArray = nullptr;
    PFNGLDISABLEVERTEXATTRIBARRAY disableVertexAttribArray = nullptr;
    PFNGLVERTEXATTRIBPOINTER vertexAttribPointer = nullptr;
    PFNGLVERTEXATTRIBIPOINTER vertexAttribIPointer = nullptr;
    PFNGLVERTEXATTRIBDIVISOR vertexAttribDivisor = nullptr;
    PFNGLDRAWELEMENTSINSTANCED drawElementsInstanced = nullptr;
    PFNGLDRAWARRAYSINSTANCED drawArraysInstanced = nullptr;
    PFNGLGENFRAMEBUFFERS genFramebuffers = nullptr;
    PFNGLBINDFRAMEBUFFER bindFramebuffer = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2D framebufferTexture2D = nullptr;
    PFNGLFRAMEBUFFERRENDERBUFFER framebufferRenderbuffer = nullptr;
    PFNGLCHECKFRAMEBUFFERSTATUS checkFramebufferStatus = nullptr;
    PFNGLDELETEFRAMEBUFFERS deleteFramebuffers = nullptr;
    PFNGLGENRENDERBUFFERS genRenderbuffers = nullptr;
    PFNGLBINDRENDERBUFFER bindRenderbuffer = nullptr;
    PFNGLRENDERBUFFERSTORAGE renderbufferStorage = nullptr;
    PFNGLDELETERENDERBUFFERS deleteRenderbuffers = nullptr;
    PFNGLACTIVETEXTURE activeTexture = nullptr;
    PFNGLBINDBUFFERBASE bindBufferBase = nullptr;
    PFNGLGETUNIFORMBLOCKINDEX getUniformBlockIndex = nullptr;
    PFNGLUNIFORMBLOCKBINDING uniformBlockBinding = nullptr;
    PFNGLBUFFERSUBDATA bufferSubData = nullptr;
    PFNGLFENCESYNC fenceSync = nullptr;
    PFNGLCLIENTWAITSYNC clientWaitSync = nullptr;
    PFNGLDELETESYNC deleteSync = nullptr;
    PFNGLMAPBUFFERRANGE mapBufferRange = nullptr;
    PFNGLUNMAPBUFFER unmapBuffer = nullptr;

    bool allLoaded() const;
};

// 在当前 WGL 上下文中加载函数指针(wglGetProcAddress)。
bool loadGlProc(GlProc& p, std::string* err);

// WGL 上下文:隐藏窗口 + WGL_ARB_create_context(3.3 core)。
class WglContext {
public:
    WglContext();
    ~WglContext();
    WglContext(const WglContext&) = delete;
    WglContext& operator=(const WglContext&) = delete;

    bool valid() const { return hglrc_ != nullptr; }
    const std::string& error() const { return error_; }
    int contextMajor() const { return major_; }
    int contextMinor() const { return minor_; }
    // 4.3+ 才支持 std430 SSBO;否则位姿用 instanced 顶点属性上传。
    bool supportsSsbo() const { return major_ > 4 || (major_ == 4 && minor_ >= 3); }
    bool makeCurrent();
    void doneCurrent();

    GlProc gl; // 加载后的 GL 3.x 函数指针

private:
    HWND hwnd_ = nullptr;
    HDC hdc_ = nullptr;
    HGLRC hglrc_ = nullptr; // 4.3 或 3.3 core 上下文
    int major_ = 0;
    int minor_ = 0;
    std::string error_;
};

// 查询独立 WGL 上下文实际落到的 OpenGL 适配器（诊断用）。
struct GpuAdapterInfo {
    bool available = false;
    std::string error;
    std::string vendor;
    std::string renderer;
    std::string version;
};
GpuAdapterInfo queryGpuAdapterInfo();

} // namespace camx::sim
