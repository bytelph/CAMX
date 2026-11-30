// GPU 精确距离场后端实现(论文 §3.3.2.1 步骤 3/4,计算着色器)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译 GLSL 计算着色器,SSBO 上传点/三角/距离,glDispatchCompute 并行求点-三角最短无向距离。
// 任何一步失败(无 GPU / 驱动不支持 4.3 计算着色器 / 编译链接失败)→ available()==false,回退 CPU BVH。

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <GL/gl.h>
#endif

#include "Sim/gpu/sdf_compute.h"
#include "Sim/gpu/sdf_compute_shader.h"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>

namespace camx::sim::gpu {

#ifdef _WIN32

// Windows SDK 只带 gl.h = GL 1.1;GLintptr/GLsizeiptr 是 1.5 类型(glext.h 才有),此处自声明。
typedef std::ptrdiff_t GLintptr;
typedef std::ptrdiff_t GLsizeiptr;

// ---------------------------------------------------------------------------
// GL 4.3 扩展常量(Windows SDK 只带 gl.h = GL 1.1;计算着色器/SSBO 常量自声明)。
// ---------------------------------------------------------------------------
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER       0x90D2
#endif
#ifndef GL_COMPUTE_SHADER
#define GL_COMPUTE_SHADER              0x91B9
#endif
#ifndef GL_DYNAMIC_DRAW
#define GL_DYNAMIC_DRAW                0x88E8
#endif
#ifndef GL_DYNAMIC_READ
#define GL_DYNAMIC_READ                0x88E9
#endif
#ifndef GL_MAP_READ_BIT
#define GL_MAP_READ_BIT                0x0001
#endif
#ifndef GL_SHADER_STORAGE_BARRIER_BIT
#define GL_SHADER_STORAGE_BARRIER_BIT  0x2000
#endif
#ifndef GL_COMPILE_STATUS
#define GL_COMPILE_STATUS              0x8B81
#endif
#ifndef GL_LINK_STATUS
#define GL_LINK_STATUS                 0x8B82
#endif
#ifndef GL_INFO_LOG_LENGTH
#define GL_INFO_LOG_LENGTH             0x8B84
#endif

// WGL_ARB_create_context 常量
#ifndef WGL_CONTEXT_MAJOR_VERSION_ARB
#define WGL_CONTEXT_MAJOR_VERSION_ARB  0x2091
#endif
#ifndef WGL_CONTEXT_MINOR_VERSION_ARB
#define WGL_CONTEXT_MINOR_VERSION_ARB  0x2092
#endif
#ifndef WGL_CONTEXT_PROFILE_MASK_ARB
#define WGL_CONTEXT_PROFILE_MASK_ARB   0x9126
#endif
#ifndef WGL_CONTEXT_CORE_PROFILE_BIT_ARB
#define WGL_CONTEXT_CORE_PROFILE_BIT_ARB 0x0001
#endif

// ---------------------------------------------------------------------------
// GL 4.3 核心函数指针类型与 WGL 扩展
// ---------------------------------------------------------------------------
typedef GLuint (APIENTRY* PFNGLCREATESHADERPROC)(GLenum);
typedef void   (APIENTRY* PFNGLSHADERSOURCEPROC)(GLuint, GLsizei, const char* const*, const GLint*);
typedef void   (APIENTRY* PFNGLCOMPILESHADERPROC)(GLuint);
typedef void   (APIENTRY* PFNGLGETSHADERIVPROC)(GLuint, GLenum, GLint*);
typedef void   (APIENTRY* PFNGLGETSHADERINFOLOGPROC)(GLuint, GLsizei, GLsizei*, char*);
typedef void   (APIENTRY* PFNGLDELETESHADERPROC)(GLuint);
typedef GLuint (APIENTRY* PFNGLCREATEPROGRAMPROC)(void);
typedef void   (APIENTRY* PFNGLATTACHSHADERPROC)(GLuint, GLuint);
typedef void   (APIENTRY* PFNGLLINKPROGRAMPROC)(GLuint);
typedef void   (APIENTRY* PFNGLGETPROGRAMIVPROC)(GLuint, GLenum, GLint*);
typedef void   (APIENTRY* PFNGLGETPROGRAMINFOLOGPROC)(GLuint, GLsizei, GLsizei*, char*);
typedef void   (APIENTRY* PFNGLUSEPROGRAMPROC)(GLuint);
typedef void   (APIENTRY* PFNGLDELETEPROGRAMPROC)(GLuint);
typedef void   (APIENTRY* PFNGLGENBUFFERSPROC)(GLsizei, GLuint*);
typedef void   (APIENTRY* PFNGLBINDBUFFERPROC)(GLenum, GLuint);
typedef void   (APIENTRY* PFNGLBUFFERDATAPROC)(GLenum, GLsizeiptr, const void*, GLenum);
typedef void   (APIENTRY* PFNGLBINDBUFFERBASEPROC)(GLenum, GLuint, GLuint);
typedef void   (APIENTRY* PFNGLDELETEBUFFERSPROC)(GLsizei, const GLuint*);
typedef void   (APIENTRY* PFNGLDISPATCHCOMPUTEPROC)(GLuint, GLuint, GLuint);
typedef void   (APIENTRY* PFNGLMEMORYBARRIERPROC)(GLbitfield);
typedef void*  (APIENTRY* PFNGLMAPBUFFERRANGEPROC)(GLenum, GLintptr, GLsizeiptr, GLbitfield);
typedef GLboolean (APIENTRY* PFNGLUNMAPBUFFERPROC)(GLenum);

typedef HGLRC (WINAPI* PFNWGLCREATECONTEXTATTRIBSARBPROC)(HDC, HGLRC, const int*);

struct SdfComputeBackend::Impl {
    HWND hwnd = nullptr;
    HDC hdc = nullptr;
    HGLRC ctx = nullptr;       // 4.3 core 上下文
    HGLRC legacy = nullptr;    // 临时 1.x 上下文(仅用于取 wglCreateContextAttribsARB)

    PFNGLCREATESHADERPROC CreateShader = nullptr;
    PFNGLSHADERSOURCEPROC ShaderSource = nullptr;
    PFNGLCOMPILESHADERPROC CompileShader = nullptr;
    PFNGLGETSHADERIVPROC GetShaderiv = nullptr;
    PFNGLGETSHADERINFOLOGPROC GetShaderInfoLog = nullptr;
    PFNGLDELETESHADERPROC DeleteShader = nullptr;
    PFNGLCREATEPROGRAMPROC CreateProgram = nullptr;
    PFNGLATTACHSHADERPROC AttachShader = nullptr;
    PFNGLLINKPROGRAMPROC LinkProgram = nullptr;
    PFNGLGETPROGRAMIVPROC GetProgramiv = nullptr;
    PFNGLGETPROGRAMINFOLOGPROC GetProgramInfoLog = nullptr;
    PFNGLUSEPROGRAMPROC UseProgram = nullptr;
    PFNGLDELETEPROGRAMPROC DeleteProgram = nullptr;
    PFNGLGENBUFFERSPROC GenBuffers = nullptr;
    PFNGLBINDBUFFERPROC BindBuffer = nullptr;
    PFNGLBUFFERDATAPROC BufferData = nullptr;
    PFNGLBINDBUFFERBASEPROC BindBufferBase = nullptr;
    PFNGLDELETEBUFFERSPROC DeleteBuffers = nullptr;
    PFNGLDISPATCHCOMPUTEPROC DispatchCompute = nullptr;
    PFNGLMEMORYBARRIERPROC MemoryBarrier = nullptr;
    PFNGLMAPBUFFERRANGEPROC MapBufferRange = nullptr;
    PFNGLUNMAPBUFFERPROC UnmapBuffer = nullptr;

    GLuint program = 0;
    bool ok = false;

    ~Impl();
};

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

SdfComputeBackend::Impl::~Impl() {
    if (program) DeleteProgram(program);
    if (ctx) {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(ctx);
    }
    if (legacy) wglDeleteContext(legacy);
    if (hdc && hwnd) ReleaseDC(hwnd, hdc);
    if (hwnd) DestroyWindow(hwnd);
}

#else // !_WIN32

struct SdfComputeBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

SdfComputeBackend::SdfComputeBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    // 1) 注册窗口类并创建隐藏窗口(无头,永不 ShowWindow)。
    const char* kClass = "CAMX_GPU_SDF_DUMMY";
    HINSTANCE inst = GetModuleHandleA(nullptr);
    WNDCLASSA wc{};
    wc.lpfnWndProc = DefWindowProcA;
    wc.hInstance = inst;
    wc.lpszClassName = kClass;
    if (!RegisterClassA(&wc)) {
        // 已注册(重复构造)时 GetLastError 为 ERROR_CLASS_ALREADY_EXISTS,可继续。
    }
    HWND hwnd = CreateWindowExA(0, kClass, "", WS_POPUP, 0, 0, 1, 1,
                                nullptr, nullptr, inst, nullptr);
    if (!hwnd) return;
    impl_->hwnd = hwnd;
    impl_->hdc = GetDC(hwnd);
    if (!impl_->hdc) return;

    PIXELFORMATDESCRIPTOR pfd{};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    pfd.cStencilBits = 8;
    pfd.iLayerType = PFD_MAIN_PLANE;
    const int pf = ChoosePixelFormat(impl_->hdc, &pfd);
    if (!pf || !SetPixelFormat(impl_->hdc, pf, &pfd)) return;

    // 2) 临时 1.x 上下文,拿到 wglCreateContextAttribsARB。
    impl_->legacy = wglCreateContext(impl_->hdc);
    if (!impl_->legacy) return;
    wglMakeCurrent(impl_->hdc, impl_->legacy);

    auto createAttribs = reinterpret_cast<PFNWGLCREATECONTEXTATTRIBSARBPROC>(
        wglGetProcAddress("wglCreateContextAttribsARB"));
    if (createAttribs) {
        const int attribs[] = {
            WGL_CONTEXT_MAJOR_VERSION_ARB, 4,
            WGL_CONTEXT_MINOR_VERSION_ARB, 3,
            WGL_CONTEXT_PROFILE_MASK_ARB, WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
            0,
        };
        impl_->ctx = createAttribs(impl_->hdc, nullptr, attribs);
    }
    if (!impl_->ctx) return;
    wglMakeCurrent(impl_->hdc, impl_->ctx);

    // 3) 加载 GL 4.3 核心函数(上下文已 current)。
    Impl& im = *impl_;
    if (!loadProc(im.CreateShader, "glCreateShader") ||
        !loadProc(im.ShaderSource, "glShaderSource") ||
        !loadProc(im.CompileShader, "glCompileShader") ||
        !loadProc(im.GetShaderiv, "glGetShaderiv") ||
        !loadProc(im.GetShaderInfoLog, "glGetShaderInfoLog") ||
        !loadProc(im.DeleteShader, "glDeleteShader") ||
        !loadProc(im.CreateProgram, "glCreateProgram") ||
        !loadProc(im.AttachShader, "glAttachShader") ||
        !loadProc(im.LinkProgram, "glLinkProgram") ||
        !loadProc(im.GetProgramiv, "glGetProgramiv") ||
        !loadProc(im.GetProgramInfoLog, "glGetProgramInfoLog") ||
        !loadProc(im.UseProgram, "glUseProgram") ||
        !loadProc(im.DeleteProgram, "glDeleteProgram") ||
        !loadProc(im.GenBuffers, "glGenBuffers") ||
        !loadProc(im.BindBuffer, "glBindBuffer") ||
        !loadProc(im.BufferData, "glBufferData") ||
        !loadProc(im.BindBufferBase, "glBindBufferBase") ||
        !loadProc(im.DeleteBuffers, "glDeleteBuffers") ||
        !loadProc(im.DispatchCompute, "glDispatchCompute") ||
        !loadProc(im.MemoryBarrier, "glMemoryBarrier") ||
        !loadProc(im.MapBufferRange, "glMapBufferRange") ||
        !loadProc(im.UnmapBuffer, "glUnmapBuffer"))
        return;

    // 4) 编译计算着色器程序(内联 lambda:Impl 是私有嵌套类型,自由函数无法具名,成员可访问)。
    im.program = [&]() -> GLuint {
        GLuint prog = im.CreateProgram();
        GLuint sh = im.CreateShader(GL_COMPUTE_SHADER);
        const char* src = kSdfComputeShader;
        const GLint len = static_cast<GLint>(std::strlen(src));
        im.ShaderSource(sh, 1, &src, &len);
        im.CompileShader(sh);

        GLint cok = 0;
        im.GetShaderiv(sh, GL_COMPILE_STATUS, &cok);
        if (!cok) {
            char log[2048] = {};
            im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/sdf_compute] shader compile error: %s\n", log);
            im.DeleteShader(sh);
            im.DeleteProgram(prog);
            return 0u;
        }

        im.AttachShader(prog, sh);
        im.LinkProgram(prog);
        im.GetProgramiv(prog, GL_LINK_STATUS, &cok);
        im.DeleteShader(sh);
        if (!cok) {
            char log[2048] = {};
            im.GetProgramInfoLog(prog, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/sdf_compute] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    }();
    if (!im.program) return;

    im.ok = true;
#endif // _WIN32
}

SdfComputeBackend::~SdfComputeBackend() = default;
SdfComputeBackend::SdfComputeBackend(SdfComputeBackend&&) noexcept = default;
SdfComputeBackend& SdfComputeBackend::operator=(SdfComputeBackend&&) noexcept = default;

bool SdfComputeBackend::available() const {
    return impl_ && impl_->ok;
}

std::vector<float> SdfComputeBackend::computeDistances(const std::vector<Vec3>& points,
                                                       const std::vector<Vec3>& triangles) {
    if (!available() || points.empty() || triangles.size() < 3 || triangles.size() % 3 != 0)
        return {};

#ifdef _WIN32
    Impl& im = *impl_;
    const std::size_t nPoints = points.size();
    const std::size_t nTris = triangles.size() / 3;

    // 打包:点与三角顶点均为 vec4(xyz + w=0),距离为 float。
    std::vector<float> pointData(nPoints * 4, 0.0f);
    for (std::size_t i = 0; i < nPoints; ++i) {
        pointData[i * 4 + 0] = float(points[i].x);
        pointData[i * 4 + 1] = float(points[i].y);
        pointData[i * 4 + 2] = float(points[i].z);
    }
    std::vector<float> triData(nTris * 12, 0.0f);
    for (std::size_t t = 0; t < nTris; ++t) {
        for (int k = 0; k < 3; ++k) {
            const Vec3& v = triangles[t * 3 + std::size_t(k)];
            float* dst = triData.data() + t * 12 + std::size_t(k) * 4;
            dst[0] = float(v.x);
            dst[1] = float(v.y);
            dst[2] = float(v.z);
        }
    }

    auto upload = [&](GLuint& buf, const void* data, std::size_t bytes) -> bool {
        im.GenBuffers(1, &buf);
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, buf);
        im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(bytes), data, GL_DYNAMIC_DRAW);
        return buf != 0;
    };

    GLuint ptsBuf = 0, triBuf = 0, distBuf = 0;
    if (!upload(ptsBuf, pointData.data(), pointData.size() * sizeof(float))) return {};
    if (!upload(triBuf, triData.data(), triData.size() * sizeof(float))) {
        im.DeleteBuffers(1, &ptsBuf);
        return {};
    }
    im.GenBuffers(1, &distBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, distBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(nPoints * sizeof(float)), nullptr,
                  GL_DYNAMIC_READ);

    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, ptsBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, distBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, triBuf);

    im.UseProgram(im.program);
    im.DispatchCompute(GLuint((nPoints + 255) / 256), 1, 1);
    im.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    std::vector<float> out(nPoints, 0.0f);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, distBuf);
    void* mapped = im.MapBufferRange(GL_SHADER_STORAGE_BUFFER, 0,
                                     GLsizeiptr(nPoints * sizeof(float)), GL_MAP_READ_BIT);
    if (mapped) {
        std::memcpy(out.data(), mapped, nPoints * sizeof(float));
        im.UnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    }

    im.DeleteBuffers(1, &ptsBuf);
    im.DeleteBuffers(1, &triBuf);
    im.DeleteBuffers(1, &distBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    return out;
#else
    (void)points;
    (void)triangles;
    return {};
#endif // _WIN32
}

} // namespace camx::sim::gpu
