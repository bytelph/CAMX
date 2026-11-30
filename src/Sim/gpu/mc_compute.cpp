// GPU Marching Cubes 后端 —— host 端(论文 §2.4.2 / §5,P4)。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(marching_cubes_shader.h),SSBO 上传展平 SDF + 每体素描述符 + 查找表,
// glDispatchCompute 每体素一工作项,原子计数器紧凑写回非焊接三角形顶点。
// 任何一步失败(无 GPU / 驱动不支持 4.3 / 编译链接失败 / 读回不完整)→ available()==false
// 或 extract()==false,调用方回退 CPU marchingCubesAppend(生产路径不变)。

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

#include "Sim/gpu/mc_compute.h"
#include "Sim/gpu/marching_cubes_shader.h"
#include "Sim/marching_cubes.h"  // marchingCubesEdgeTable / marchingCubesTriTable

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

namespace camx::sim::gpu {

static_assert(sizeof(McVoxelDesc) == 24,
              "McVoxelDesc must be 24 bytes packed (std430, 2 int32 + 4 float)");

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

struct McComputeBackend::Impl {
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
    GLint locIsoLevel = -1;

    GLuint edgeBuf = 0;  // 持久:MC 查找表(edgeTable/triTable)
    GLuint triBuf = 0;

    bool ok = false;

    ~Impl();
};

// 经 wglGetProcAddress 加载一个 GL 函数;失败返回 false。
template <typename T>
static bool loadProc(T& out, const char* name) {
    out = reinterpret_cast<T>(wglGetProcAddress(name));
    return out != nullptr;
}

McComputeBackend::Impl::~Impl() {
    if (edgeBuf) DeleteBuffers(1, &edgeBuf);
    if (triBuf) DeleteBuffers(1, &triBuf);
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

struct McComputeBackend::Impl {
    bool ok = false;
    ~Impl() = default;
};

#endif // _WIN32

McComputeBackend::McComputeBackend() : impl_(std::make_unique<Impl>()) {
#ifdef _WIN32
    // 1) 注册窗口类并创建隐藏窗口(无头,永不 ShowWindow)。
    const char* kClass = "CAMX_GPU_MC_DUMMY";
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
        const char* src = kMcComputeShader;
        const GLint len = static_cast<GLint>(std::strlen(src));
        im.ShaderSource(sh, 1, &src, &len);
        im.CompileShader(sh);

        GLint cok = 0;
        im.GetShaderiv(sh, GL_COMPILE_STATUS, &cok);
        if (!cok) {
            char log[4096] = {};
            im.GetShaderInfoLog(sh, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[gpu/mc_compute] shader compile error: %s\n", log);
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
            std::fprintf(stderr, "[gpu/mc_compute] program link error: %s\n", log);
            im.DeleteProgram(prog);
            return 0u;
        }
        return prog;
    }();
    if (!im.program) return;

    im.locIsoLevel = im.GetUniformLocation(im.program, "uIsoLevel");

    // 5) 上传 MC 查找表(持久,不随 extract 改变)。
    im.GenBuffers(1, &im.edgeBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.edgeBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  static_cast<GLsizeiptr>(256 * sizeof(int)),
                  marchingCubesEdgeTable(), GL_DYNAMIC_DRAW);
    im.GenBuffers(1, &im.triBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, im.triBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  static_cast<GLsizeiptr>(256 * 16 * sizeof(int)),
                  marchingCubesTriTable(), GL_DYNAMIC_DRAW);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    im.ok = true;
#endif // _WIN32
}

McComputeBackend::~McComputeBackend() = default;
McComputeBackend::McComputeBackend(McComputeBackend&&) noexcept = default;
McComputeBackend& McComputeBackend::operator=(McComputeBackend&&) noexcept = default;

bool McComputeBackend::available() const {
    return impl_ && impl_->ok;
}

bool McComputeBackend::extract(TriMesh& out, const std::vector<float>& sdfFlat,
                               const std::vector<double>& sdfDbl,
                               const std::vector<McVoxelDesc>& descs, double isoLevel) {
    if (!available()) return false;
    if (descs.empty()) return true;

#ifdef _WIN32
    Impl& im = *impl_;
    const std::size_t nVox = descs.size();
    const GLuint groups = static_cast<GLuint>((nVox + 255) / 256);

    // 1) CPU 侧用 double SDF(与 CPU 增量重建同一精度)分类每体素 cubeIndex,并用同一份
    //    triTable 计算顶点写回偏移(前缀和)。分类在 CPU 以 double 完成,避免 float 转换把
    //    钻墙/毛坯边界附近 -0/±ε 的 double 归零导致 sign 翻转;cubeIndex 经 SSBO 传给着色器,
    //    着色器只做交点 float 插值(位置 ~1e-6,在测试容差 1e-4 内)。
    const int* vdx = marchingCubesVertDx();
    const int* vdy = marchingCubesVertDy();
    const int* vdz = marchingCubesVertDz();
    const int* edgeTable = marchingCubesEdgeTable();
    const int* triTable = marchingCubesTriTable();
    const double iso = isoLevel;

    std::vector<int32_t> cubeIdx(nVox);
    std::vector<uint32_t> vbase(nVox);
    uint32_t total = 0;
    for (std::size_t v = 0; v < nVox; ++v) {
        const McVoxelDesc& d = descs[v];
        double s[8];
        for (int c = 0; c < 8; ++c)
            s[c] = sdfDbl[d.sdfBase + vdx[c] * d.np * d.np + vdy[c] * d.np + vdz[c]];
        int cubeIndex = 0;
        for (int c = 0; c < 8; ++c)
            if (s[c] < iso) cubeIndex |= (1 << c);
        cubeIdx[v] = cubeIndex;
        int triCount = 0;
        if (edgeTable[cubeIndex] != 0) {
            const int* t = triTable + cubeIndex * 16;
            for (int i = 0; i < 16 && t[i] != -1; i += 3) ++triCount;
        }
        vbase[v] = total;
        total += static_cast<uint32_t>(triCount * 3);
    }
    if (total == 0) return true;  // 无等值面(全内/全外)→ 空网格,仍成功。
    const uint32_t nVerts = total;

    // 2) 上传可变缓冲(描述符、SDF float、SDF double 分类的 cubeIndex、前缀和偏移)。
    GLuint descBuf = 0, sdfBuf = 0, vertBuf = 0, baseBuf = 0, cubeBuf = 0;
    auto cleanup = [&]() {
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        if (descBuf) im.DeleteBuffers(1, &descBuf);
        if (sdfBuf) im.DeleteBuffers(1, &sdfBuf);
        if (vertBuf) im.DeleteBuffers(1, &vertBuf);
        if (baseBuf) im.DeleteBuffers(1, &baseBuf);
        if (cubeBuf) im.DeleteBuffers(1, &cubeBuf);
    };
    auto upload = [&](GLuint& buf, const void* data, std::size_t bytes) -> bool {
        im.GenBuffers(1, &buf);
        if (!buf) return false;
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, buf);
        im.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(bytes),
                      data, GL_DYNAMIC_DRAW);
        return true;
    };

    if (!upload(descBuf, descs.data(), descs.size() * sizeof(McVoxelDesc)) ||
        !upload(sdfBuf, sdfFlat.data(), sdfFlat.size() * sizeof(float)) ||
        !upload(baseBuf, vbase.data(), vbase.size() * sizeof(uint32_t)) ||
        !upload(cubeBuf, cubeIdx.data(), cubeIdx.size() * sizeof(int32_t))) {
        cleanup();
        return false;
    }
    im.GenBuffers(1, &vertBuf);
    im.BindBuffer(GL_SHADER_STORAGE_BUFFER, vertBuf);
    im.BufferData(GL_SHADER_STORAGE_BUFFER,
                  static_cast<GLsizeiptr>(nVerts * 3 * sizeof(float)),
                  nullptr, GL_DYNAMIC_READ);

    // 3) 绑定输入 + 输出,单次 dispatch 提取 + 写回。
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, descBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, sdfBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, im.edgeBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, im.triBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, vertBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 5, baseBuf);
    im.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 6, cubeBuf);

    im.UseProgram(im.program);
    im.Uniform1f(im.locIsoLevel, iso);
    im.DispatchCompute(groups, 1, 1);
    im.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    // 4) 读回顶点(3 float / 顶点)。
    std::vector<float> verts(static_cast<std::size_t>(nVerts) * 3);
    {
        im.BindBuffer(GL_SHADER_STORAGE_BUFFER, vertBuf);
        void* vm = im.MapBufferRange(GL_SHADER_STORAGE_BUFFER, 0,
                                     static_cast<GLsizeiptr>(nVerts * 3 * sizeof(float)),
                                     GL_MAP_READ_BIT);
        if (!vm) {
            cleanup();
            return false;
        }
        std::memcpy(verts.data(), vm, static_cast<std::size_t>(nVerts) * 3 * sizeof(float));
        im.UnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    }
    cleanup();

    // 5) 追加非焊接三角形到 out(顶点基准 = 进入时 out.vertices.size())。
    const uint32_t base = static_cast<uint32_t>(out.vertices.size());
    out.vertices.reserve(out.vertices.size() + nVerts);
    out.triangles.reserve(out.triangles.size() + nVerts / 3);
    for (uint32_t i = 0; i < nVerts; ++i) {
        out.vertices.push_back({double(verts[i * 3]), double(verts[i * 3 + 1]),
                                double(verts[i * 3 + 2])});
    }
    for (uint32_t t = 0; t < nVerts / 3; ++t)
        out.triangles.push_back({base + t * 3, base + t * 3 + 1, base + t * 3 + 2});
    return true;
#else
    (void)out;
    (void)sdfFlat;
    (void)sdfDbl;
    (void)descs;
    (void)isoLevel;
    return false;
#endif
}

} // namespace camx::sim::gpu
