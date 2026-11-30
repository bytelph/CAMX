// TriDexel GPU 路线 —— OpenGL 实例化渲染采样 host 端(论文 4.2.1)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译 sweep_shaders.h 的顶点/片元着色器(取 min 与取 max 两个程序),建 RG32F 颜色纹理 +
// 24bit 深度渲染缓冲 FBO,把刀具表面三角网格逐位姿实例化绘制(式 4-3),深度测试取
// min/max 得到每个 dexel 射线的扫掠体最近/最远深度(式 4-1~4-5),glReadPixels 回传 CPU。
// 任何一步失败(无 GPU / 驱动不支持 4.3 / 着色器编译或 FBO 不完整)→ available()==false,
// 调用方回退 CPU sampleSweptDepthCpu。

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

#include "Sim/gpu/sweep_gpu.h"
#include "Sim/gpu/sweep_shaders.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

namespace camx::sim::gpu {

#ifdef _WIN32

// Windows SDK 只带 gl.h = GL 1.1;GLintptr/GLsizeiptr 是 1.5 类型(glext.h 才有),此处自声明。
typedef std::ptrdiff_t GLintptr;
typedef std::ptrdiff_t GLsizeiptr;

// ---------------------------------------------------------------------------
// GL 3.0+ 常量(Windows SDK 只带 gl.h = GL 1.1)。
// ---------------------------------------------------------------------------
#ifndef GL_VERTEX_SHADER
#define GL_VERTEX_SHADER               0x8B31
#endif
#ifndef GL_FRAGMENT_SHADER
#define GL_FRAGMENT_SHADER             0x8B30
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
#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER                0x8892
#endif
#ifndef GL_STATIC_DRAW
#define GL_STATIC_DRAW                 0x88E4
#endif
#ifndef GL_DYNAMIC_DRAW
#define GL_DYNAMIC_DRAW                0x88E8
#endif
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER       0x90D2
#endif
#ifndef GL_RG32F
#define GL_RG32F                       0x8230
#endif
#ifndef GL_RG
#define GL_RG                          0x8227
#endif
#ifndef GL_DEPTH_COMPONENT24
#define GL_DEPTH_COMPONENT24           0x81A6
#endif
#ifndef GL_FRAMEBUFFER
#define GL_FRAMEBUFFER                 0x8D40
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0           0x8CE0
#endif
#ifndef GL_DEPTH_ATTACHMENT
#define GL_DEPTH_ATTACHMENT            0x8D00
#endif
#ifndef GL_RENDERBUFFER
#define GL_RENDERBUFFER                0x8D41
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#define GL_FRAMEBUFFER_COMPLETE        0x8CD5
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
// GL 2.0/3.0/3.1 核心函数指针类型。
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
typedef GLint  (APIENTRY* PFNGLGETUNIFORMLOCATIONPROC)(GLuint, const char*);
typedef void   (APIENTRY* PFNGLUNIFORMMATRIX4FVPROC)(GLint, GLsizei, GLboolean, const GLfloat*);
typedef void   (APIENTRY* PFNGLUNIFORM3IVPROC)(GLint, GLsizei, const GLint*);
typedef void   (APIENTRY* PFNGLGENVERTEXARRAYSPROC)(GLsizei, GLuint*);
typedef void   (APIENTRY* PFNGLBINDVERTEXARRAYPROC)(GLuint);
typedef void   (APIENTRY* PFNGLDELETEVERTEXARRAYSPROC)(GLsizei, const GLuint*);
typedef void   (APIENTRY* PFNGLENABLEVERTEXATTRIBARRAYPROC)(GLuint);
typedef void   (APIENTRY* PFNGLVERTEXATTRIBPOINTERPROC)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);
typedef void   (APIENTRY* PFNGLGENBUFFERSPROC)(GLsizei, GLuint*);
typedef void   (APIENTRY* PFNGLBINDBUFFERPROC)(GLenum, GLuint);
typedef void   (APIENTRY* PFNGLBUFFERDATAPROC)(GLenum, GLsizeiptr, const void*, GLenum);
typedef void   (APIENTRY* PFNGLBINDBUFFERBASEPROC)(GLenum, GLuint, GLuint);
typedef void   (APIENTRY* PFNGLDELETEBUFFERSPROC)(GLsizei, const GLuint*);
typedef void   (APIENTRY* PFNGLGENFRAMEBUFFERSPROC)(GLsizei, GLuint*);
typedef void   (APIENTRY* PFNGLBINDFRAMEBUFFERPROC)(GLenum, GLuint);
typedef void   (APIENTRY* PFNGLFRAMEBUFFERTEXTURE2DPROC)(GLenum, GLenum, GLenum, GLuint, GLint);
typedef void   (APIENTRY* PFNGLFRAMEBUFFERRENDERBUFFERPROC)(GLenum, GLenum, GLenum, GLuint);
typedef GLenum (APIENTRY* PFNGLCHECKFRAMEBUFFERSTATUSPROC)(GLenum);
typedef void   (APIENTRY* PFNGLGENRENDERBUFFERSPROC)(GLsizei, GLuint*);
typedef void   (APIENTRY* PFNGLBINDRENDERBUFFERPROC)(GLenum, GLuint);
typedef void   (APIENTRY* PFNGLRENDERBUFFERSTORAGEPROC)(GLenum, GLenum, GLsizei, GLsizei);
typedef void   (APIENTRY* PFNGLDELETEFRAMEBUFFERSPROC)(GLsizei, const GLuint*);
typedef void   (APIENTRY* PFNGLDELETERENDERBUFFERSPROC)(GLsizei, const GLuint*);
typedef void   (APIENTRY* PFNGLDRAWARRAYSINSTANCEDPROC)(GLenum, GLint, GLsizei, GLsizei);

typedef HGLRC (WINAPI* PFNWGLCREATECONTEXTATTRIBSARBPROC)(HDC, HGLRC, const int*);

struct SweepGpuBackend::Impl {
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
    PFNGLUNIFORMMATRIX4FVPROC UniformMatrix4fv = nullptr;
    PFNGLUNIFORM3IVPROC Uniform3iv = nullptr;
    PFNGLGENVERTEXARRAYSPROC GenVertexArrays = nullptr;
    PFNGLBINDVERTEXARRAYPROC BindVertexArray = nullptr;
    PFNGLDELETEVERTEXARRAYSPROC DeleteVertexArrays = nullptr;
    PFNGLENABLEVERTEXATTRIBARRAYPROC EnableVertexAttribArray = nullptr;
    PFNGLVERTEXATTRIBPOINTERPROC VertexAttribPointer = nullptr;
    PFNGLGENBUFFERSPROC GenBuffers = nullptr;
    PFNGLBINDBUFFERPROC BindBuffer = nullptr;
    PFNGLBUFFERDATAPROC BufferData = nullptr;
    PFNGLBINDBUFFERBASEPROC BindBufferBase = nullptr;
    PFNGLDELETEBUFFERSPROC DeleteBuffers = nullptr;
    PFNGLGENFRAMEBUFFERSPROC GenFramebuffers = nullptr;
    PFNGLBINDFRAMEBUFFERPROC BindFramebuffer = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2DPROC FramebufferTexture2D = nullptr;
    PFNGLFRAMEBUFFERRENDERBUFFERPROC FramebufferRenderbuffer = nullptr;
    PFNGLCHECKFRAMEBUFFERSTATUSPROC CheckFramebufferStatus = nullptr;
    PFNGLGENRENDERBUFFERSPROC GenRenderbuffers = nullptr;
    PFNGLBINDRENDERBUFFERPROC BindRenderbuffer = nullptr;
    PFNGLRENDERBUFFERSTORAGEPROC RenderbufferStorage = nullptr;
    PFNGLDELETEFRAMEBUFFERSPROC DeleteFramebuffers = nullptr;
    PFNGLDELETERENDERBUFFERSPROC DeleteRenderbuffers = nullptr;
    PFNGLDRAWARRAYSINSTANCEDPROC DrawArraysInstanced = nullptr;

    GLuint minProgram = 0;  // 取最近深度(hbot)
    GLuint maxProgram = 0;  // 取最远深度(htop,顶点着色器 z 取反)
    GLint uScreenTransformMin = -1, uSwapMin = -1;
    GLint uScreenTransformMax = -1, uSwapMax = -1;

    bool ok = false;

    ~Impl();
};

SweepGpuBackend::Impl::~Impl() {
    if (minProgram) DeleteProgram(minProgram);
    if (maxProgram) DeleteProgram(maxProgram);
    if (ctx) {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(ctx);
    }
    if (legacy) wglDeleteContext(legacy);
    if (hdc && hwnd) ReleaseDC(hwnd, hdc);
    if (hwnd) DestroyWindow(hwnd);
}

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

#else // !_WIN32

struct SweepGpuBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

SweepGpuBackend::SweepGpuBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    const char* kClass = "CAMX_GPU_SWEEP_DUMMY";
    HINSTANCE inst = GetModuleHandleA(nullptr);
    WNDCLASSA wc{};
    wc.lpfnWndProc = DefWindowProcA;
    wc.hInstance = inst;
    wc.lpszClassName = kClass;
    RegisterClassA(&wc);  // 重复注册返回 ERROR_CLASS_ALREADY_EXISTS,可忽略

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

    // 临时 1.x 上下文,取 wglCreateContextAttribsARB。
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
        !loadProc(im.UniformMatrix4fv, "glUniformMatrix4fv") ||
        !loadProc(im.Uniform3iv, "glUniform3iv") ||
        !loadProc(im.GenVertexArrays, "glGenVertexArrays") ||
        !loadProc(im.BindVertexArray, "glBindVertexArray") ||
        !loadProc(im.DeleteVertexArrays, "glDeleteVertexArrays") ||
        !loadProc(im.EnableVertexAttribArray, "glEnableVertexAttribArray") ||
        !loadProc(im.VertexAttribPointer, "glVertexAttribPointer") ||
        !loadProc(im.GenBuffers, "glGenBuffers") ||
        !loadProc(im.BindBuffer, "glBindBuffer") ||
        !loadProc(im.BufferData, "glBufferData") ||
        !loadProc(im.BindBufferBase, "glBindBufferBase") ||
        !loadProc(im.DeleteBuffers, "glDeleteBuffers") ||
        !loadProc(im.GenFramebuffers, "glGenFramebuffers") ||
        !loadProc(im.BindFramebuffer, "glBindFramebuffer") ||
        !loadProc(im.FramebufferTexture2D, "glFramebufferTexture2D") ||
        !loadProc(im.FramebufferRenderbuffer, "glFramebufferRenderbuffer") ||
        !loadProc(im.CheckFramebufferStatus, "glCheckFramebufferStatus") ||
        !loadProc(im.GenRenderbuffers, "glGenRenderbuffers") ||
        !loadProc(im.BindRenderbuffer, "glBindRenderbuffer") ||
        !loadProc(im.RenderbufferStorage, "glRenderbufferStorage") ||
        !loadProc(im.DeleteFramebuffers, "glDeleteFramebuffers") ||
        !loadProc(im.DeleteRenderbuffers, "glDeleteRenderbuffers") ||
        !loadProc(im.DrawArraysInstanced, "glDrawArraysInstanced"))
        return;

    // 编译两个程序:min(顶点不取反)与 max(顶点 z 取反 → 深度测试取最远)。
    auto compileProgram = [&](const char* vsSrc, const char* fsSrc) -> GLuint {
        GLuint prog = im.CreateProgram();
        GLuint vs = im.CreateShader(GL_VERTEX_SHADER);
        GLuint fs = im.CreateShader(GL_FRAGMENT_SHADER);
        auto compileOne = [&](GLuint sh, const char* src) -> bool {
            const GLint len = static_cast<GLint>(std::strlen(src));
            im.ShaderSource(sh, 1, &src, &len);
            im.CompileShader(sh);
            GLint okv = 0;
            im.GetShaderiv(sh, GL_COMPILE_STATUS, &okv);
            if (!okv) {
                char log[2048] = {};
                im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
                std::fprintf(stderr, "[gpu/sweep] shader compile error: %s\n", log);
                return false;
            }
            return true;
        };
        const bool a = compileOne(vs, vsSrc);
        const bool b = compileOne(fs, fsSrc);
        if (!a || !b) {
            im.DeleteShader(vs);
            im.DeleteShader(fs);
            im.DeleteProgram(prog);
            return 0u;
        }
        im.AttachShader(prog, vs);
        im.AttachShader(prog, fs);
        im.LinkProgram(prog);
        im.DeleteShader(vs);
        im.DeleteShader(fs);
        GLint linked = 0;
        im.GetProgramiv(prog, GL_LINK_STATUS, &linked);
        if (!linked) {
            char log[2048] = {};
            im.GetProgramInfoLog(prog, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/sweep] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    };

    im.minProgram = compileProgram(kSweepVertexShaderMin, kSweepFragmentShader);
    im.maxProgram = compileProgram(kSweepVertexShaderMax, kSweepFragmentShader);
    if (!im.minProgram || !im.maxProgram) return;

    im.uScreenTransformMin = im.GetUniformLocation(im.minProgram, "uScreenTransform");
    im.uSwapMin = im.GetUniformLocation(im.minProgram, "uSwap");
    im.uScreenTransformMax = im.GetUniformLocation(im.maxProgram, "uScreenTransform");
    im.uSwapMax = im.GetUniformLocation(im.maxProgram, "uSwap");

    im.ok = true;
#endif // _WIN32
}

SweepGpuBackend::~SweepGpuBackend() = default;
SweepGpuBackend::SweepGpuBackend(SweepGpuBackend&&) noexcept = default;
SweepGpuBackend& SweepGpuBackend::operator=(SweepGpuBackend&&) noexcept = default;

bool SweepGpuBackend::available() const {
    return impl_ && impl_->ok;
}

SweptDepth SweepGpuBackend::sampleSweptDepth(const Tool& tool, const Posture& last,
                                             const Posture& target, const TriDexelModel& model,
                                             Dir dir, double k) {
    SweptDepth out;  // 默认 range.w=0 → empty
#ifdef _WIN32
    if (!available()) return out;

    Impl& im = *impl_;

    // 1) CPU 端数据准备(与 sampleSweptDepthCpu 完全一致)。
    const SweepSampleSetup setup = prepareSweepSample(tool, last, target, model, dir, k);
    const int w = setup.range.w, h = setup.range.h;
    if (w <= 0 || h <= 0) return out;

    out.dir = dir;
    out.modelBox = model.bounds();
    out.N = model.array(dir).N;
    out.unitLength = model.array(dir).unitLength;
    out.range = setup.range;

    // 2) 刀具表面网格展开(与 CPU 参考同一三角化 generateToolSurfaceMesh)。
    const TriMesh toolMesh = generateToolSurfaceMesh(tool);
    std::vector<float> verts;   // 3 floats / vertex
    std::vector<float> segIds;  // 1 float / vertex(着色器声明,片元未用 → 填 0)
    verts.reserve(toolMesh.triangles.size() * 3 * 3);
    segIds.reserve(toolMesh.triangles.size() * 3);
    for (const auto& t : toolMesh.triangles) {
        for (int c = 0; c < 3; ++c) {
            const Vec3& v = toolMesh.vertices[t[std::size_t(c)]];
            verts.push_back(float(v.x));
            verts.push_back(float(v.y));
            verts.push_back(float(v.z));
            segIds.push_back(0.0f);
        }
    }
    const GLsizei nVerts = GLsizei(verts.size() / 3);
    const GLsizei nInst = GLsizei(setup.matrices.size());
    if (nVerts == 0 || nInst == 0) return out;

    // 3) 屏幕变换(分量置换 uSwap + 正交投影 uScreenTransform)。
    //    顶点着色器先把 world 置换为 sw=(gridA, gridB, depth) 再乘 uScreenTransform。
    //    grid 轴:把晶格点(采样射线位置,原点在模型 AABB 最小角)映射到像素中心,与
    //    sampleSweptDepthCpu 的 rayOrigin(晶格角点)逐点对齐。
    //    depth 轴:min/max 两趟分别把 [Dmin,Dmax] 与取反后的 [-Dmax,-Dmin] 映到 [-1,1]。
    const int depthAxis = setup.depthAxis, axisA = setup.axisA, axisB = setup.axisB;
    const Aabb modelBox = model.bounds();
    const double ul = model.array(dir).unitLength;
    const double originA = modelBox.min[axisA];
    const double originB = modelBox.min[axisB];
    const double depthExtent = setup.sweptBox.max[depthAxis] - setup.sweptBox.min[depthAxis];
    const double dMin = setup.sweptBox.min[depthAxis];
    const double dMax = setup.sweptBox.max[depthAxis];
    // 深度轴映到略窄于 [-1,1] 的范围,避免扫掠体极值面(最近/最远深度)恰好落到近平面
    // 被裁剪(浮点舍入会使 NDC z 略小于 -1,导致首/末位姿的表盘被裁掉一整步)。
    // margin 只影响深度测试/裁剪,不影响写回颜色缓冲的世界深度(vWorldVertex.z)。
    const double margin = depthExtent * 1e-3;

    const double sx = 2.0 / (double(w) * ul);
    const double sy = 2.0 / (double(h) * ul);
    const double sz = (depthExtent + 2.0 * margin > 1e-30)
                          ? (2.0 / (depthExtent + 2.0 * margin)) : 0.0;
    const double tx = (2.0 / double(w)) * (-double(setup.range.minA) + 0.5) - 1.0 - sx * originA;
    const double ty = (2.0 / double(h)) * (-double(setup.range.minB) + 0.5) - 1.0 - sy * originB;
    const double tzMin = -1.0 - sz * (dMin - margin);   // min 趟:sw.z = world_depth
    const double tzMax = -1.0 + sz * (dMax + margin);   // max 趟:sw.z = -world_depth(顶点已取反)

    const float MMin[16] = { float(sx), 0, 0, 0, 0, float(sy), 0, 0, 0, 0, float(sz), 0,
                             float(tx), float(ty), float(tzMin), 1.0f };
    const float MMax[16] = { float(sx), 0, 0, 0, 0, float(sy), 0, 0, 0, 0, float(sz), 0,
                             float(tx), float(ty), float(tzMax), 1.0f };
    const GLint uSwap[3] = { axisA, axisB, depthAxis };

    // 4) 上传 GPU 资源:VAO(顶点位置 + 段 ID)+ 位姿矩阵 SSBO。
    GLuint vao = 0, posBuf = 0, segBuf = 0, matBuf = 0;
    im.GenVertexArrays(1, &vao);
    im.BindVertexArray(vao);

    im.GenBuffers(1, &posBuf);
    im.BindBuffer(GL_ARRAY_BUFFER, posBuf);
    im.BufferData(GL_ARRAY_BUFFER, GLsizeiptr(verts.size() * sizeof(float)), verts.data(),
                  GL_STATIC_DRAW);
    im.EnableVertexAttribArray(0);
    im.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);

    im.GenBuffers(1, &segBuf);
    im.BindBuffer(GL_ARRAY_BUFFER, segBuf);
    im.BufferData(GL_ARRAY_BUFFER, GLsizeiptr(segIds.size() * sizeof(float)), segIds.data(),
                  GL_STATIC_DRAW);
    im.EnableVertexAttribArray(1);
    im.VertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, 0, nullptr);

    im.GenBuffers(1, &matBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, matBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  GLsizeiptr(setup.matrices.size() * 16 * sizeof(float)),
                  setup.matrices.data(), GL_DYNAMIC_DRAW);

    // 5) FBO:RG32F 颜色纹理(存采样轴深度)+ 24bit 深度渲染缓冲(做 min/max 选择)。
    GLuint fbo = 0, colorTex = 0, depthRbo = 0;
    im.GenFramebuffers(1, &fbo);
    im.BindFramebuffer(GL_FRAMEBUFFER, fbo);

    glGenTextures(1, &colorTex);
    glBindTexture(GL_TEXTURE_2D, colorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, w, h, 0, GL_RG, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    im.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colorTex, 0);

    im.GenRenderbuffers(1, &depthRbo);
    im.BindRenderbuffer(GL_RENDERBUFFER, depthRbo);
    im.RenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    im.FramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depthRbo);

    const bool fboOk = (im.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    if (fboOk) {
        // 6) 两趟渲染:min 趟直接读最近深度;max 趟读回取反后的深度,合并时再取反还原。
        const std::size_t npix = std::size_t(w) * std::size_t(h);
        std::vector<float> rawMin(npix, -1e30f);
        std::vector<float> rawMax(npix, -1e30f);

        auto renderPass = [&](GLuint prog, GLint locM, GLint locSwap, const GLfloat* M,
                              std::vector<float>& dst) {
            im.UseProgram(prog);
            im.UniformMatrix4fv(locM, 1, GL_FALSE, M);
            im.Uniform3iv(locSwap, 1, uSwap);
            im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, matBuf);

            glViewport(0, 0, w, h);
            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_LESS);      // 越靠近视点(越小 NDC z)越优先
            glDisable(GL_CULL_FACE);   // 刀具表面封闭,双面采样
            glClearColor(-1e30f, -1e30f, -1e30f, -1e30f);  // 未覆盖哨兵
            glClearDepth(1.0);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

            im.BindVertexArray(vao);
            im.DrawArraysInstanced(GL_TRIANGLES, 0, nVerts, nInst);

            std::vector<float> px(npix * 2);
            glReadPixels(0, 0, w, h, GL_RG, GL_FLOAT, px.data());
            for (std::size_t i = 0; i < npix; ++i)
                dst[i] = px[i * 2];  // R 通道 = 采样轴深度(min 趟正,max 趟已取反)
        };

        renderPass(im.minProgram, im.uScreenTransformMin, im.uSwapMin, MMin, rawMin);
        renderPass(im.maxProgram, im.uScreenTransformMax, im.uSwapMax, MMax, rawMax);

        // 7) 合并:min/max 覆盖一致的格子;任一未覆盖 → 空(与 CPU 约定 first>second)。
        out.depth.resize(npix);
        for (std::size_t i = 0; i < npix; ++i) {
            const bool cMin = rawMin[i] > -1e29f;   // 哨兵 -1e30,真实深度有限
            const bool cMax = rawMax[i] > -1e29f;
            if (cMin && cMax)
                out.depth[i] = { rawMin[i], -rawMax[i] };  // max 取反还原
            else
                out.depth[i] = { 1e30f, -1e30f };
        }
    } else {
        std::fprintf(stderr, "[gpu/sweep] FBO incomplete (0x%x)\n",
                     unsigned(im.CheckFramebufferStatus(GL_FRAMEBUFFER)));
    }

    // 8) 清理 GPU 资源。
    im.BindVertexArray(0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, 0);
    im.BindFramebuffer(GL_FRAMEBUFFER, 0);
    if (colorTex) glDeleteTextures(1, &colorTex);
    if (depthRbo) im.DeleteRenderbuffers(1, &depthRbo);
    if (fbo) im.DeleteFramebuffers(1, &fbo);
    if (matBuf) im.DeleteBuffers(1, &matBuf);
    if (segBuf) im.DeleteBuffers(1, &segBuf);
    if (posBuf) im.DeleteBuffers(1, &posBuf);
    if (vao) im.DeleteVertexArrays(1, &vao);
#endif // _WIN32
    return out;
}

SweptDepth sampleSweptDepthGpu(const Tool& tool, const Posture& last,
                               const Posture& target, const TriDexelModel& model,
                               Dir dir, double k) {
    SweepGpuBackend backend;
    if (!backend.available()) return SweptDepth{};
    return backend.sampleSweptDepth(tool, last, target, model, dir, k);
}

} // namespace camx::sim::gpu
