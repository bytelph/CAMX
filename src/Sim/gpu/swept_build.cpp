// GPU 扫掠体建场后端 —— host 端(论文 §4.3.1.2 图 4-28,P5)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(swept_build_shader.h),SSBO 上传回转母线段 + 闭合折线 + 世界点,
// glDispatchCompute 每点一工作项做粗扫描 + 黄金分割,回读 float SV_SDF。
// 任何一步失败(无 GPU / 驱动不支持 4.3 / 编译链接失败 / 读回不完整)→ available()==false
// 或 computeSweptSdf()==false,调用方回退 CPU sweptToolSdf(生产路径不变)。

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

#include "Sim/gpu/swept_build.h"
#include "Sim/gpu/swept_build_shader.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

namespace camx::sim::gpu {

// 与着色器 Seg 逐位一致(3×vec4 = 48 byte,std430 紧凑)。
struct GpuToolSeg {
    float p0r, p0z, type, ccw;   // type:0=Line,1=Arc; ccw:0/1
    float p1r, p1z, cr, cz;      // p1 与圆弧圆心
    float radius, pad0, pad1, pad2;
};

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
typedef GLint  (APIENTRY* PFNGLGETUNIFORMLOCATIONPROC)(GLuint, const char*);
typedef void   (APIENTRY* PFNGLUNIFORM1FPROC)(GLint, GLfloat);
typedef void   (APIENTRY* PFNGLUNIFORM1IPROC)(GLint, GLint);
typedef void   (APIENTRY* PFNGLUNIFORM3FPROC)(GLint, GLfloat, GLfloat, GLfloat);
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

struct SweptBuildBackend::Impl {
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
    PFNGLGETUNIFORMLOCATIONPROC GetUniformLocation = nullptr;
    PFNGLUNIFORM1FPROC Uniform1f = nullptr;
    PFNGLUNIFORM1IPROC Uniform1i = nullptr;
    PFNGLUNIFORM3FPROC Uniform3f = nullptr;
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
    GLint locFromPos = -1, locFromDir = -1, locToPos = -1, locToDir = -1;
    GLint locNSeg = -1, locNPoly = -1, locNCoarse = -1, locNumPoints = -1, locSlerp = -1;

    bool ok = false;

    ~Impl();
};

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

SweptBuildBackend::Impl::~Impl() {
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

struct SweptBuildBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

// 与 sweep.cpp 匿名命名空间的 sweepSamples 同款:扫掠采样步数(供 nCoarse 计算)。
static int sweepSamplesHost(const Posture& a, const Posture& b, double stepSize,
                            double charRadius) {
    const double dist = (b.position - a.position).length();
    const double d = std::clamp(a.direction.normalized().dot(b.direction.normalized()),
                                -1.0, 1.0);
    const double angle = std::acos(d);
    const double arc = charRadius * angle;
    const double total = std::max(dist, arc);
    const double s = std::max(stepSize, 1e-12);
    return std::max(1, int(std::ceil(total / s)));
}

SweptBuildBackend::SweptBuildBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    // 1) 注册窗口类并创建隐藏窗口(无头,永不 ShowWindow)。
    const char* kClass = "CAMX_GPU_SWEPT_BUILD_DUMMY";
    HINSTANCE inst = GetModuleHandleA(nullptr);
    WNDCLASSA wc{};
    wc.lpfnWndProc = DefWindowProcA;
    wc.hInstance = inst;
    wc.lpszClassName = kClass;
    RegisterClassA(&wc);  // 重复构造时返回 0 + ERROR_CLASS_ALREADY_EXISTS,可继续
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
        !loadProc(im.GetUniformLocation, "glGetUniformLocation") ||
        !loadProc(im.Uniform1f, "glUniform1f") ||
        !loadProc(im.Uniform1i, "glUniform1i") ||
        !loadProc(im.Uniform3f, "glUniform3f") ||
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

    // 4) 编译计算着色器程序。
    im.program = [&]() -> GLuint {
        GLuint prog = im.CreateProgram();
        GLuint sh = im.CreateShader(GL_COMPUTE_SHADER);
        const char* src = kSweptBuildComputeShader;
        const GLint len = static_cast<GLint>(std::strlen(src));
        im.ShaderSource(sh, 1, &src, &len);
        im.CompileShader(sh);

        GLint cok = 0;
        im.GetShaderiv(sh, GL_COMPILE_STATUS, &cok);
        if (!cok) {
            char log[4096] = {};
            im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/swept_build] shader compile error: %s\n", log);
            im.DeleteShader(sh);
            im.DeleteProgram(prog);
            return 0u;
        }

        im.AttachShader(prog, sh);
        im.LinkProgram(prog);
        im.GetProgramiv(prog, GL_LINK_STATUS, &cok);
        im.DeleteShader(sh);
        if (!cok) {
            char log[4096] = {};
            im.GetProgramInfoLog(prog, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/swept_build] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    }();
    if (!im.program) return;

    im.locFromPos = im.GetUniformLocation(im.program, "uFromPos");
    im.locFromDir = im.GetUniformLocation(im.program, "uFromDir");
    im.locToPos = im.GetUniformLocation(im.program, "uToPos");
    im.locToDir = im.GetUniformLocation(im.program, "uToDir");
    im.locNSeg = im.GetUniformLocation(im.program, "uNSeg");
    im.locNPoly = im.GetUniformLocation(im.program, "uNPoly");
    im.locNCoarse = im.GetUniformLocation(im.program, "uNCoarse");
    im.locNumPoints = im.GetUniformLocation(im.program, "uNumPoints");
    im.locSlerp = im.GetUniformLocation(im.program, "uSlerp");

    im.ok = true;
#endif // _WIN32
}

SweptBuildBackend::~SweptBuildBackend() = default;
SweptBuildBackend::SweptBuildBackend(SweptBuildBackend&&) noexcept = default;
SweptBuildBackend& SweptBuildBackend::operator=(SweptBuildBackend&&) noexcept = default;

bool SweptBuildBackend::available() const {
    return impl_ && impl_->ok;
}

bool SweptBuildBackend::computeSweptSdf(const Tool& tool, const Posture& from,
                                        const Posture& to, double stepSize,
                                        bool slerpDirections,
                                        const std::vector<Vec3>& pts,
                                        std::vector<float>& out) {
    if (!available()) return false;
    if (tool.profile.empty()) return false;
    if (pts.empty()) {
        out.clear();
        return true;
    }

#ifdef _WIN32
    Impl& im = *impl_;
    // 本后端与 SweptRefineBackend(P2)各自持有独立 WGL 上下文;为防被其它后端抢占,
    // 每次使用前重新绑定本后端上下文(对当前流程是防御性,构造后本就 current)。
    wglMakeCurrent(im.hdc, im.ctx);
    const std::size_t n = pts.size();

    // 打包回转母线段(与 CPU toolSdf 逐段同源;Line/Arc 区分 type,ccw 存 float)。
    std::vector<GpuToolSeg> segs;
    segs.reserve(tool.profile.size());
    for (const ToolSegment& s : tool.profile) {
        GpuToolSeg g{};
        g.p0r = float(s.p0.x);
        g.p0z = float(s.p0.y);
        g.type = s.isLine() ? 0.0f : 1.0f;
        g.ccw = s.ccw ? 1.0f : 0.0f;
        g.p1r = float(s.p1.x);
        g.p1z = float(s.p1.y);
        g.cr = float(s.center.x);
        g.cz = float(s.center.y);
        g.radius = float(s.radius);
        segs.push_back(g);
    }

    // 闭合母线折线(供内外判,vec2 展平)。
    std::vector<float> poly;
    poly.reserve(tool.profilePolygon.size() * 2);
    for (const Vec2& v : tool.profilePolygon) {
        poly.push_back(float(v.x));
        poly.push_back(float(v.y));
    }

    // 打包世界点(vec4:x,y,z,0)。
    std::vector<float> ptBuf(n * 4);
    for (std::size_t i = 0; i < n; ++i) {
        ptBuf[i * 4 + 0] = float(pts[i].x);
        ptBuf[i * 4 + 1] = float(pts[i].y);
        ptBuf[i * 4 + 2] = float(pts[i].z);
        ptBuf[i * 4 + 3] = 0.0f;
    }

    // nCoarse:与 CPU sweptToolSdf 的 clamp(sweepSamples,8,32) 一致。
    const int nFull = sweepSamplesHost(from, to, stepSize, tool.diameter / 2.0);
    const int nCoarse = std::max(8, std::min(32, nFull));

    const GLuint groups = static_cast<GLuint>((n + 255) / 256);

    GLuint ptSsbo = 0, segSsbo = 0, polySsbo = 0, resSsbo = 0;
    auto cleanup = [&]() {
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        if (ptSsbo) im.DeleteBuffers(1, &ptSsbo);
        if (segSsbo) im.DeleteBuffers(1, &segSsbo);
        if (polySsbo) im.DeleteBuffers(1, &polySsbo);
        if (resSsbo) im.DeleteBuffers(1, &resSsbo);
    };
    auto upload = [&](GLuint& buf, const void* data, std::size_t bytes) -> bool {
        im.GenBuffers(1, &buf);
        if (!buf) return false;
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, buf);
        im.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(bytes),
                      data, GL_DYNAMIC_DRAW);
        return true;
    };

    if (!upload(ptSsbo, ptBuf.data(), ptBuf.size() * sizeof(float)) ||
        !upload(segSsbo, segs.data(), segs.size() * sizeof(GpuToolSeg)) ||
        !upload(polySsbo, poly.data(), poly.size() * sizeof(float))) {
        cleanup();
        return false;
    }
    im.GenBuffers(1, &resSsbo);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, resSsbo);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  static_cast<GLsizeiptr>(n * sizeof(float)), nullptr, GL_DYNAMIC_READ);

    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, ptSsbo);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, segSsbo);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, polySsbo);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, resSsbo);

    im.UseProgram(im.program);
    im.Uniform3f(im.locFromPos, float(from.position.x), float(from.position.y),
                 float(from.position.z));
    im.Uniform3f(im.locFromDir, float(from.direction.x), float(from.direction.y),
                 float(from.direction.z));
    im.Uniform3f(im.locToPos, float(to.position.x), float(to.position.y),
                 float(to.position.z));
    im.Uniform3f(im.locToDir, float(to.direction.x), float(to.direction.y),
                 float(to.direction.z));
    im.Uniform1i(im.locNSeg, static_cast<GLint>(segs.size()));
    im.Uniform1i(im.locNPoly, static_cast<GLint>(tool.profilePolygon.size()));
    im.Uniform1i(im.locNCoarse, nCoarse);
    im.Uniform1i(im.locNumPoints, static_cast<GLint>(n));
    im.Uniform1i(im.locSlerp, slerpDirections ? 1 : 0);

    im.DispatchCompute(groups, 1, 1);
    im.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    std::vector<float> res(n);
    {
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, resSsbo);
        void* rm = im.MapBufferRange(GL_SHADER_STORAGE_BUFFER, 0,
                                     static_cast<GLsizeiptr>(n * sizeof(float)),
                                     GL_MAP_READ_BIT);
        if (!rm) {
            cleanup();
            return false;
        }
        std::memcpy(res.data(), rm, n * sizeof(float));
        im.UnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    }
    cleanup();

    out = std::move(res);
    return true;
#else
    (void)tool;
    (void)from;
    (void)to;
    (void)stepSize;
    (void)slerpDirections;
    (void)pts;
    (void)out;
    return false;
#endif
}

} // namespace camx::sim::gpu
