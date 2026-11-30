// TriDexel GPU 路线 —— 回转母线参数解析矫正 host 端(论文 4.2.2,M5.2)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(generatrix_shaders.h),SSBO 上传逆位姿矩阵 + 回转母线线段,
// glDispatchCompute 每个 Dexel 射线一个工作项并行解析求交,回传最近/最远理想深度。
// 任何一步失败(无 GPU / 驱动不支持 4.3 计算着色器 / 编译链接失败)→ available()==false,
// 调用方回退 CPU sampleSweptDepthAnalytic(生产路径不变)。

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

#include "Sim/gpu/generatrix_gpu.h"
#include "Sim/gpu/generatrix_shaders.h"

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
// GL 2.0/4.3 核心函数指针类型与 WGL 扩展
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
typedef void   (APIENTRY* PFNGLUNIFORM1IPROC)(GLint, GLint);
typedef void   (APIENTRY* PFNGLUNIFORM1FPROC)(GLint, GLfloat);
typedef void   (APIENTRY* PFNGLUNIFORM3FVPROC)(GLint, GLsizei, const GLfloat*);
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

struct GeneratrixGpuBackend::Impl {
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
    PFNGLUNIFORM1FPROC Uniform1f = nullptr;
    PFNGLUNIFORM3FVPROC Uniform3fv = nullptr;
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
    GLint locNumPostures = -1, locNumSegments = -1, locW = -1, locH = -1;
    GLint locMinA = -1, locMinB = -1, locDepthAxis = -1, locAxisA = -1, locAxisB = -1;
    GLint locOrigin = -1, locUnitLength = -1;

    bool ok = false;

    ~Impl();
};

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

GeneratrixGpuBackend::Impl::~Impl() {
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

struct GeneratrixGpuBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

GeneratrixGpuBackend::GeneratrixGpuBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    // 1) 注册窗口类并创建隐藏窗口(无头,永不 ShowWindow)。
    const char* kClass = "CAMX_GPU_GENERATRIX_DUMMY";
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
        !loadProc(im.GetUniformLocation, "glGetUniformLocation") ||
        !loadProc(im.Uniform1i, "glUniform1i") ||
        !loadProc(im.Uniform1f, "glUniform1f") ||
        !loadProc(im.Uniform3fv, "glUniform3fv") ||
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
        const char* src = kGeneratrixComputeShader;
        const GLint len = static_cast<GLint>(std::strlen(src));
        im.ShaderSource(sh, 1, &src, &len);
        im.CompileShader(sh);

        GLint cok = 0;
        im.GetShaderiv(sh, GL_COMPILE_STATUS, &cok);
        if (!cok) {
            char log[4096] = {};
            im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/generatrix] shader compile error: %s\n", log);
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
            std::fprintf(stderr, "[gpu/generatrix] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    }();
    if (!im.program) return;

    // 5) 缓存 uniform 位置。
    im.locNumPostures = im.GetUniformLocation(im.program, "uNumPostures");
    im.locNumSegments = im.GetUniformLocation(im.program, "uNumSegments");
    im.locW = im.GetUniformLocation(im.program, "uW");
    im.locH = im.GetUniformLocation(im.program, "uH");
    im.locMinA = im.GetUniformLocation(im.program, "uMinA");
    im.locMinB = im.GetUniformLocation(im.program, "uMinB");
    im.locDepthAxis = im.GetUniformLocation(im.program, "uDepthAxis");
    im.locAxisA = im.GetUniformLocation(im.program, "uAxisA");
    im.locAxisB = im.GetUniformLocation(im.program, "uAxisB");
    im.locOrigin = im.GetUniformLocation(im.program, "uOrigin");
    im.locUnitLength = im.GetUniformLocation(im.program, "uUnitLength");

    im.ok = true;
#endif // _WIN32
}

GeneratrixGpuBackend::~GeneratrixGpuBackend() = default;
GeneratrixGpuBackend::GeneratrixGpuBackend(GeneratrixGpuBackend&&) noexcept = default;
GeneratrixGpuBackend& GeneratrixGpuBackend::operator=(GeneratrixGpuBackend&&) noexcept = default;

bool GeneratrixGpuBackend::available() const {
    return impl_ && impl_->ok;
}

SweptDepth GeneratrixGpuBackend::sampleSweptDepth(const Tool& tool, const Posture& last,
                                                 const Posture& target,
                                                 const TriDexelModel& model,
                                                 Dir dir, double k) {
    SweptDepth out;  // 默认 range.w=0 → empty
#ifdef _WIN32
    if (!available()) return out;

    Impl& im = *impl_;

    // 1) CPU 端数据准备(与 sampleSweptDepthAnalytic 完全一致)。
    const SweepSampleSetup setup = prepareSweepSample(tool, last, target, model, dir, k);
    const int w = setup.range.w, h = setup.range.h;
    if (w <= 0 || h <= 0) return out;

    out.dir = dir;
    out.modelBox = model.bounds();
    out.N = model.array(dir).N;
    out.unitLength = model.array(dir).unitLength;
    out.range = setup.range;

    // 2) 逆位姿矩阵(世界 → 刀具局部)与回转母线线段打包。
    std::vector<Mat4> invs = setup.matrices;
    for (auto& m : invs) m = invertModelMatrix(m);

    const ToolProfile& profile = tool.profile;
    const int nSeg = int(profile.size());
    if (nSeg == 0 || invs.empty()) return out;

    std::vector<float> segData(std::size_t(nSeg) * 12, 0.0f);
    for (int i = 0; i < nSeg; ++i) {
        const ToolSegment& s = profile[std::size_t(i)];
        float* d = segData.data() + std::size_t(i) * 12;
        d[0] = float(s.p0.x);   // r0
        d[1] = float(s.p0.y);   // z0
        d[2] = float(s.p1.x);   // r1
        d[3] = float(s.p1.y);   // z1
        d[4] = float(s.center.x);  // cr
        d[5] = float(s.center.y);  // ch
        d[6] = float(s.radius);    // ar
        d[7] = s.ccw ? 1.0f : 0.0f;
        d[8] = s.isArc() ? 1.0f : 0.0f;  // type
    }

    // 3) 上传 SSBO:逆矩阵(mat4[])、母线线段(Segment[])、输出深度(vec2[])。
    auto upload = [&](GLuint& buf, const void* data, std::size_t bytes) -> bool {
        im.GenBuffers(1, &buf);
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, buf);
        im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(bytes), data, GL_DYNAMIC_DRAW);
        return buf != 0;
    };

    GLuint matBuf = 0, segBuf = 0, depBuf = 0;
    if (!upload(matBuf, invs.data(), invs.size() * 16 * sizeof(float))) return out;
    if (!upload(segBuf, segData.data(), segData.size() * sizeof(float))) {
        im.DeleteBuffers(1, &matBuf);
        return out;
    }
    const std::size_t nCells = std::size_t(w) * std::size_t(h);
    im.GenBuffers(1, &depBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, depBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(nCells * 2 * sizeof(float)), nullptr,
                  GL_DYNAMIC_READ);

    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, matBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, segBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, depBuf);

    // 4) 设置 uniform 并 dispatch(每射线一工作项)。
    const Aabb modelBox = model.bounds();
    const DexelArray& arr = model.array(dir);
    const float origin[3] = { float(modelBox.min.x), float(modelBox.min.y), float(modelBox.min.z) };

    im.UseProgram(im.program);
    im.Uniform1i(im.locNumPostures, GLint(invs.size()));
    im.Uniform1i(im.locNumSegments, nSeg);
    im.Uniform1i(im.locW, w);
    im.Uniform1i(im.locH, h);
    im.Uniform1i(im.locMinA, setup.range.minA);
    im.Uniform1i(im.locMinB, setup.range.minB);
    im.Uniform1i(im.locDepthAxis, setup.depthAxis);
    im.Uniform1i(im.locAxisA, setup.axisA);
    im.Uniform1i(im.locAxisB, setup.axisB);
    im.Uniform3fv(im.locOrigin, 1, origin);
    im.Uniform1f(im.locUnitLength, float(arr.unitLength));

    im.DispatchCompute(GLuint((w + 7) / 8), GLuint((h + 7) / 8), 1);
    im.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    // 5) 读回深度对,构建 SweptDepth。
    std::vector<float> raw(nCells * 2, 0.0f);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, depBuf);
    void* mapped = im.MapBufferRange(GL_SHADER_STORAGE_BUFFER, 0,
                                     GLsizeiptr(nCells * 2 * sizeof(float)), GL_MAP_READ_BIT);
    if (mapped) {
        std::memcpy(raw.data(), mapped, nCells * 2 * sizeof(float));
        im.UnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    }

    out.depth.resize(nCells);
    for (std::size_t i = 0; i < nCells; ++i)
        out.depth[i] = { raw[i * 2 + 0], raw[i * 2 + 1] };

    // 6) 清理 GPU 资源。
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, 0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, 0);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, 0);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    im.DeleteBuffers(1, &matBuf);
    im.DeleteBuffers(1, &segBuf);
    im.DeleteBuffers(1, &depBuf);
    (void)arr;
#endif // _WIN32
    return out;
}

SweptDepth sampleSweptDepthAnalyticGpu(const Tool& tool, const Posture& last,
                                       const Posture& target, const TriDexelModel& model,
                                       Dir dir, double k) {
    GeneratrixGpuBackend backend;
    if (!backend.available()) return SweptDepth{};
    return backend.sampleSweptDepth(tool, last, target, model, dir, k);
}

} // namespace camx::sim::gpu
