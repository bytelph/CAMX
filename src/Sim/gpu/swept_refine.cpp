// 八叉树布尔细化 GPU 路线 —— host 端(论文 §4.3.2.1 式 4-26,P2)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(swept_refine_shaders.h),SSBO 上传密集扫掠体距离场 + 角顶点,
// glDispatchCompute 每角顶点一工作项回放全部 cuts 求最终 SDF + 扫掠属性。
// 任何一步失败(无 GPU / 驱动不支持 4.3 计算着色器 / 编译链接失败)→ available()==false,
// 调用方回退 CPU refineCorners(生产路径不变)。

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

#include "Sim/gpu/swept_refine.h"
#include "Sim/gpu/swept_refine_shaders.h"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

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
typedef void   (APIENTRY* PFNGLUNIFORM1IPROC)(GLint, GLint);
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

// 宿主端扫掠体元数据(与 GLSL CutMeta 逐位一致,64 byte)。
struct CutMetaGpu {
    int32_t nx = 0, ny = 0, nz = 0, offset = 0;
    float nodeMinX = 0.0f, nodeMinY = 0.0f, nodeMinZ = 0.0f, invVoxel = 0.0f;
    float bminX = 0.0f, bminY = 0.0f, bminZ = 0.0f, pad1 = 0.0f;
    float bmaxX = 0.0f, bmaxY = 0.0f, bmaxZ = 0.0f, pad2 = 0.0f;
};

struct SweptRefineBackend::Impl {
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
    PFNGLUNIFORM1IPROC Uniform1i = nullptr;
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
    GLint locNumCuts = -1, locNumPoints = -1;

    GLuint denseBuf = 0, metaBuf = 0, pointsBuf = 0, resultBuf = 0;

    std::vector<float> denseAll_;   // 全部扫掠体密集距离场拼接
    std::vector<CutMetaGpu> metas_;  // 与 cuts_ 平行的扫掠体元数据

    bool ok = false;

    ~Impl();
};

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

SweptRefineBackend::Impl::~Impl() {
    if (denseBuf) DeleteBuffers(1, &denseBuf);
    if (metaBuf) DeleteBuffers(1, &metaBuf);
    if (pointsBuf) DeleteBuffers(1, &pointsBuf);
    if (resultBuf) DeleteBuffers(1, &resultBuf);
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

struct SweptRefineBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

SweptRefineBackend::SweptRefineBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    // 1) 注册窗口类并创建隐藏窗口(无头,永不 ShowWindow)。
    const char* kClass = "CAMX_GPU_SWEPT_REFINE_DUMMY";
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
        !loadProc(im.Uniform1i, "glUniform1i") ||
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
        const char* src = kSweptRefineComputeShader;
        const GLint len = static_cast<GLint>(std::strlen(src));
        im.ShaderSource(sh, 1, &src, &len);
        im.CompileShader(sh);

        GLint cok = 0;
        im.GetShaderiv(sh, GL_COMPILE_STATUS, &cok);
        if (!cok) {
            char log[4096] = {};
            im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/swept_refine] shader compile error: %s\n", log);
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
            std::fprintf(stderr, "[gpu/swept_refine] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    }();
    if (!im.program) return;

    // 5) 缓存 uniform 位置 + 预分配持久 SSBO(dense/meta/points/result)。
    im.locNumCuts = im.GetUniformLocation(im.program, "uNumCuts");
    im.locNumPoints = im.GetUniformLocation(im.program, "uNumPoints");

    im.GenBuffers(1, &im.denseBuf);
    im.GenBuffers(1, &im.metaBuf);
    im.GenBuffers(1, &im.pointsBuf);
    im.GenBuffers(1, &im.resultBuf);

    im.ok = true;
#endif // _WIN32
}

SweptRefineBackend::~SweptRefineBackend() = default;
SweptRefineBackend::SweptRefineBackend(SweptRefineBackend&&) noexcept = default;
SweptRefineBackend& SweptRefineBackend::operator=(SweptRefineBackend&&) noexcept = default;

bool SweptRefineBackend::available() const {
    return impl_ && impl_->ok;
}

void SweptRefineBackend::addSweptVolume(const std::vector<float>& dense,
                                        const Vec3& nodeMin, int nx, int ny, int nz,
                                        double voxelSize, const Aabb& cutBounds) {
#ifdef _WIN32
    if (!available()) return;
    Impl& im = *impl_;
    // 本后端与 SweptBuildBackend(P5)各自持有独立 WGL 上下文;后者在 buildDenseGpu 中
    // 局部构造/析构时会抢占当前上下文(wglMakeCurrent),此处重新绑定本后端上下文,
    // 否则后续 BufferData/BindBufferBase 落在无当前上下文的错误状态。
    wglMakeCurrent(im.hdc, im.ctx);

    CutMetaGpu m;
    m.nx = nx;
    m.ny = ny;
    m.nz = nz;
    m.offset = static_cast<int32_t>(im.denseAll_.size());
    m.nodeMinX = float(nodeMin.x);
    m.nodeMinY = float(nodeMin.y);
    m.nodeMinZ = float(nodeMin.z);
    m.invVoxel = voxelSize > 0.0 ? float(1.0 / voxelSize) : 0.0f;
    m.bminX = float(cutBounds.min.x);
    m.bminY = float(cutBounds.min.y);
    m.bminZ = float(cutBounds.min.z);
    m.bmaxX = float(cutBounds.max.x);
    m.bmaxY = float(cutBounds.max.y);
    m.bmaxZ = float(cutBounds.max.z);

    // 空扫掠体(nx<=0):不追加 dense,着色器经「索引越界」跳过该段(不切此处)。
    if (nx > 0 && ny > 0 && nz > 0 && !dense.empty())
        im.denseAll_.insert(im.denseAll_.end(), dense.begin(), dense.end());
    im.metas_.push_back(m);

    // 重上传(dense 全量小,先正确后优化;增量优化用 glBufferSubData 留待后续)。
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.denseBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  GLsizeiptr(im.denseAll_.size() * sizeof(float)),
                  im.denseAll_.empty() ? nullptr : im.denseAll_.data(), GL_DYNAMIC_DRAW);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.metaBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  GLsizeiptr(im.metas_.size() * sizeof(CutMetaGpu)),
                  im.metas_.data(), GL_DYNAMIC_DRAW);
#else
    (void)dense; (void)nodeMin; (void)nx; (void)ny; (void)nz;
    (void)voxelSize; (void)cutBounds;
#endif
}

void SweptRefineBackend::clear() {
#ifdef _WIN32
    if (!impl_) return;
    impl_->denseAll_.clear();
    impl_->metas_.clear();
#endif
}

bool SweptRefineBackend::refineBatch(const std::vector<float>& points,
                                     std::vector<float>& out) {
#ifdef _WIN32
    if (!available() || points.empty() || (points.size() % 4) != 0) return false;
    Impl& im = *impl_;
    // 同 addSweptVolume:重新绑定本后端上下文(SweptBuildBackend 抢占后已非 current)。
    wglMakeCurrent(im.hdc, im.ctx);

    const std::size_t nPoints = points.size() / 4;
    out.assign(nPoints * 2, 0.0f);

    // 上传角顶点 + 分配输出。
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.pointsBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(points.size() * sizeof(float)),
                  points.data(), GL_DYNAMIC_DRAW);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.resultBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(out.size() * sizeof(float)),
                  nullptr, GL_DYNAMIC_READ);

    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, im.pointsBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, im.metaBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, im.denseBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, im.resultBuf);

    im.UseProgram(im.program);
    im.Uniform1i(im.locNumCuts, GLint(im.metas_.size()));
    im.Uniform1i(im.locNumPoints, GLint(nPoints));

    im.DispatchCompute(GLuint((nPoints + 255) / 256), 1, 1);
    im.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    // 读回 sdf + attr。
    bool okRead = false;
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.resultBuf);
    void* mapped = im.MapBufferRange(GL_SHADER_STORAGE_BUFFER, 0,
                                     GLsizeiptr(out.size() * sizeof(float)),
                                     GL_MAP_READ_BIT);
    if (mapped) {
        std::memcpy(out.data(), mapped, out.size() * sizeof(float));
        im.UnmapBuffer(GL_SHADER_STORAGE_BUFFER);
        okRead = true;
    }

    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, 0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, 0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, 0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, 0);
    return okRead;
#else
    (void)points; (void)out;
    return false;
#endif
}

} // namespace camx::sim::gpu
