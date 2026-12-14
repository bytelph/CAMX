#include "Sim/Sweep/gl_wgl.h"

namespace camx::sim {

namespace {

// wglGetProcAddress 由 opengl32.dll 导出,wingdi.h 已声明;wglCreateContextAttribsARB
// 需经 wglGetProcAddress 从驱动 ICD 取回。
using PFNWGLCREATECONTEXTATTRIBSARBPROC = HGLRC(APIENTRY*)(HDC, HGLRC, const int*);

template <typename T>
T loadProc(const char* name) {
    return reinterpret_cast<T>(reinterpret_cast<void*>(wglGetProcAddress(name)));
}

void setError(std::string* err, const char* msg) {
    if (err) {
        *err = msg;
    }
}

} // namespace

bool GlProc::allLoaded() const {
    // 依次检查所有必需指针(编译器会将相邻成员合并为连续内存比较)。
    const auto* p = reinterpret_cast<const unsigned char*>(this);
    const auto* end = p + sizeof(*this);
    for (const unsigned char* q = p; q < end; q += sizeof(void*)) {
        const void* fn = nullptr;
        // 逐字节拷贝以规避未对齐读取(成员按 8 字节对齐,此处安全)。
        for (std::size_t i = 0; i < sizeof(fn); ++i) {
            reinterpret_cast<unsigned char*>(&fn)[i] = q[i];
        }
        if (fn == nullptr) {
            return false;
        }
    }
    return true;
}

bool loadGlProc(GlProc& p, std::string* err) {
#define LOAD(member, PFN, name)                                                \
    do {                                                                       \
        p.member = loadProc<GlProc::PFN>(name);                                \
        if (p.member == nullptr) {                                             \
            setError(err, "加载 GL 函数失败: " name);                          \
            return false;                                                      \
        }                                                                      \
    } while (0)

    LOAD(createShader, PFNGLCREATESHADER, "glCreateShader");
    LOAD(shaderSource, PFNGLSHADERSOURCE, "glShaderSource");
    LOAD(compileShader, PFNGLCOMPILESHADER, "glCompileShader");
    LOAD(getShaderiv, PFNGLGETSHADERIV, "glGetShaderiv");
    LOAD(getShaderInfoLog, PFNGLGETSHADERINFOLOG, "glGetShaderInfoLog");
    LOAD(deleteShader, PFNGLDELETESHADER, "glDeleteShader");
    LOAD(createProgram, PFNGLCREATEPROGRAM, "glCreateProgram");
    LOAD(attachShader, PFNGLATTACHSHADER, "glAttachShader");
    LOAD(linkProgram, PFNGLLINKPROGRAM, "glLinkProgram");
    LOAD(getProgramiv, PFNGLGETPROGRAMIV, "glGetProgramiv");
    LOAD(getProgramInfoLog, PFNGLGETPROGRAMINFOLOG, "glGetProgramInfoLog");
    LOAD(useProgram, PFNGLUSEPROGRAM, "glUseProgram");
    LOAD(deleteProgram, PFNGLDELETEPROGRAM, "glDeleteProgram");
    LOAD(getUniformLocation, PFNGLGETUNIFORMLOCATION, "glGetUniformLocation");
    LOAD(uniform1i, PFNGLUNIFORM1I, "glUniform1i");
    LOAD(uniform1f, PFNGLUNIFORM1F, "glUniform1f");
    LOAD(uniform2f, PFNGLUNIFORM2F, "glUniform2f");
    LOAD(uniform3f, PFNGLUNIFORM3F, "glUniform3f");
    LOAD(genBuffers, PFNGLGENBUFFERS, "glGenBuffers");
    LOAD(bindBuffer, PFNGLBINDBUFFER, "glBindBuffer");
    LOAD(bufferData, PFNGLBUFFERDATA, "glBufferData");
    LOAD(bufferSubData, PFNGLBUFFERSUBDATA, "glBufferSubData");
    LOAD(deleteBuffers, PFNGLDELETEBUFFERS, "glDeleteBuffers");
    LOAD(genVertexArrays, PFNGLGENVERTEXARRAYS, "glGenVertexArrays");
    LOAD(bindVertexArray, PFNGLBINDVERTEXARRAY, "glBindVertexArray");
    LOAD(deleteVertexArrays, PFNGLDELETEVERTEXARRAYS, "glDeleteVertexArrays");
    LOAD(enableVertexAttribArray, PFNGLENABLEVERTEXATTRIBARRAY, "glEnableVertexAttribArray");
    LOAD(disableVertexAttribArray, PFNGLDISABLEVERTEXATTRIBARRAY, "glDisableVertexAttribArray");
    LOAD(vertexAttribPointer, PFNGLVERTEXATTRIBPOINTER, "glVertexAttribPointer");
    LOAD(vertexAttribIPointer, PFNGLVERTEXATTRIBIPOINTER, "glVertexAttribIPointer");
    LOAD(vertexAttribDivisor, PFNGLVERTEXATTRIBDIVISOR, "glVertexAttribDivisor");
    LOAD(drawElementsInstanced, PFNGLDRAWELEMENTSINSTANCED, "glDrawElementsInstanced");
    LOAD(drawArraysInstanced, PFNGLDRAWARRAYSINSTANCED, "glDrawArraysInstanced");
    LOAD(genFramebuffers, PFNGLGENFRAMEBUFFERS, "glGenFramebuffers");
    LOAD(bindFramebuffer, PFNGLBINDFRAMEBUFFER, "glBindFramebuffer");
    LOAD(framebufferTexture2D, PFNGLFRAMEBUFFERTEXTURE2D, "glFramebufferTexture2D");
    LOAD(framebufferRenderbuffer, PFNGLFRAMEBUFFERRENDERBUFFER, "glFramebufferRenderbuffer");
    LOAD(checkFramebufferStatus, PFNGLCHECKFRAMEBUFFERSTATUS, "glCheckFramebufferStatus");
    LOAD(deleteFramebuffers, PFNGLDELETEFRAMEBUFFERS, "glDeleteFramebuffers");
    LOAD(genRenderbuffers, PFNGLGENRENDERBUFFERS, "glGenRenderbuffers");
    LOAD(bindRenderbuffer, PFNGLBINDRENDERBUFFER, "glBindRenderbuffer");
    LOAD(renderbufferStorage, PFNGLRENDERBUFFERSTORAGE, "glRenderbufferStorage");
    LOAD(deleteRenderbuffers, PFNGLDELETERENDERBUFFERS, "glDeleteRenderbuffers");
    LOAD(activeTexture, PFNGLACTIVETEXTURE, "glActiveTexture");
    LOAD(bindBufferBase, PFNGLBINDBUFFERBASE, "glBindBufferBase");
    LOAD(getUniformBlockIndex, PFNGLGETUNIFORMBLOCKINDEX, "glGetUniformBlockIndex");
    LOAD(uniformBlockBinding, PFNGLUNIFORMBLOCKBINDING, "glUniformBlockBinding");
    LOAD(fenceSync, PFNGLFENCESYNC, "glFenceSync");
    LOAD(clientWaitSync, PFNGLCLIENTWAITSYNC, "glClientWaitSync");
    LOAD(deleteSync, PFNGLDELETESYNC, "glDeleteSync");
    LOAD(mapBufferRange, PFNGLMAPBUFFERRANGE, "glMapBufferRange");
    LOAD(unmapBuffer, PFNGLUNMAPBUFFER, "glUnmapBuffer");

#undef LOAD
    return true;
}

WglContext::WglContext() {
    // 1) 隐藏窗口 + 像素格式(宿主必须有一个窗口 DC 才能创建 WGL 上下文)。
    HINSTANCE inst = GetModuleHandleW(nullptr);
    WNDCLASSW wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = DefWindowProcW;
    wc.hInstance = inst;
    wc.lpszClassName = L"camx_sim_wgl";
    RegisterClassW(&wc);

    hwnd_ = CreateWindowExW(0, wc.lpszClassName, L"", WS_POPUP, 0, 0, 1, 1,
                            nullptr, nullptr, inst, nullptr);
    if (hwnd_ == nullptr) {
        error_ = "CreateWindowEx 失败";
        return;
    }
    hdc_ = GetDC(hwnd_);

    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    pfd.cStencilBits = 8;
    pfd.iLayerType = PFD_MAIN_PLANE;
    const int pf = ChoosePixelFormat(hdc_, &pfd);
    if (pf == 0) {
        error_ = "ChoosePixelFormat 失败";
        return;
    }
    SetPixelFormat(hdc_, pf, &pfd);

    // 2) 临时(legacy)上下文,用于取 wglCreateContextAttribsARB。
    const HGLRC dummy = wglCreateContext(hdc_);
    if (dummy == nullptr) {
        error_ = "wglCreateContext 失败";
        return;
    }
    if (!wglMakeCurrent(hdc_, dummy)) {
        error_ = "wglMakeCurrent(临时上下文) 失败";
        wglDeleteContext(dummy);
        return;
    }

    const auto createAttribs =
        loadProc<PFNWGLCREATECONTEXTATTRIBSARBPROC>("wglCreateContextAttribsARB");
    if (createAttribs == nullptr) {
        error_ = "不支持 WGL_ARB_create_context";
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(dummy);
        return;
    }

    // 3) 优先创建 4.3 core(SSBO / std430),失败回退 3.3 core;随后释放临时上下文。
    auto tryCreate = [&](int major, int minor) -> HGLRC {
        const int attribs[] = {
            WGL_CONTEXT_MAJOR_VERSION_ARB, major,
            WGL_CONTEXT_MINOR_VERSION_ARB, minor,
            WGL_CONTEXT_PROFILE_MASK_ARB, WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
            WGL_CONTEXT_FLAGS_ARB, 0,
            0};
        return createAttribs(hdc_, nullptr, attribs);
    };
    hglrc_ = tryCreate(4, 3);
    if (hglrc_ != nullptr) {
        major_ = 4;
        minor_ = 3;
    } else {
        hglrc_ = tryCreate(3, 3);
        if (hglrc_ != nullptr) {
            major_ = 3;
            minor_ = 3;
        }
    }
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(dummy);
    if (hglrc_ == nullptr) {
        error_ = "创建 3.3 core 上下文失败(可能需要 GL 3.3+ 驱动)";
        return;
    }

    // 4) 绑定并加载函数指针。
    if (!makeCurrent()) {
        return;
    }
    if (!loadGlProc(gl, &error_)) {
        doneCurrent();
        return;
    }
    doneCurrent();
}

WglContext::~WglContext() {
    if (hglrc_ != nullptr) {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(hglrc_);
        hglrc_ = nullptr;
    }
    if (hdc_ != nullptr && hwnd_ != nullptr) {
        ReleaseDC(hwnd_, hdc_);
        hdc_ = nullptr;
    }
    if (hwnd_ != nullptr) {
        DestroyWindow(hwnd_);
        hwnd_ = nullptr;
    }
    UnregisterClassW(L"camx_sim_wgl", GetModuleHandleW(nullptr));
}

bool WglContext::makeCurrent() {
    if (hglrc_ == nullptr || hdc_ == nullptr) {
        return false;
    }
    if (!wglMakeCurrent(hdc_, hglrc_)) {
        error_ = "wglMakeCurrent 失败";
        return false;
    }
    return true;
}

void WglContext::doneCurrent() { wglMakeCurrent(nullptr, nullptr); }

GpuAdapterInfo queryGpuAdapterInfo() {
    GpuAdapterInfo info;
    WglContext ctx;
    if (!ctx.valid()) {
        info.error = ctx.error();
        return info;
    }
    if (!ctx.makeCurrent()) {
        info.error = ctx.error();
        return info;
    }
    const auto str = [](GLenum name) -> std::string {
        const GLubyte* p = glGetString(name);
        return p == nullptr ? std::string() : std::string(reinterpret_cast<const char*>(p));
    };
    info.vendor = str(GL_VENDOR);
    info.renderer = str(GL_RENDERER);
    info.version = str(GL_VERSION);
    ctx.doneCurrent();
    info.available = true;
    return info;
}

} // namespace camx::sim
