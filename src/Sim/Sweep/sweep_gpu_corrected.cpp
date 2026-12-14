#include "Sim/Sweep/sweep_gpu_corrected.h"

#include "Sim/Common/mat4.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Sweep/gl_wgl.h"
#include "Sim/Sweep/pbo_ring.h"
#include "Sim/Sweep/profile_segment_gpu.h"
#include "Sim/Sweep/sweep_corrected_shaders.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

// FBO 池条目:RG32F 颜色纹理(R=Bottom,G=Top)+ 24 位深度渲染缓冲。
struct FboEntry {
    GLuint fbo = 0;
    GLuint colorTex = 0;
    GLuint depthRb = 0;
};

void destroyFbo(GlProc& g, FboEntry& e) {
    if (e.colorTex != 0) {
        glDeleteTextures(1, &e.colorTex);
        e.colorTex = 0;
    }
    if (e.depthRb != 0) {
        g.deleteRenderbuffers(1, &e.depthRb);
        e.depthRb = 0;
    }
    if (e.fbo != 0) {
        g.deleteFramebuffers(1, &e.fbo);
        e.fbo = 0;
    }
}

std::string shaderLog(GlProc& g, GLuint obj, bool isProgram) {
    GLint len = 0;
    if (isProgram) {
        g.getProgramiv(obj, GL_INFO_LOG_LENGTH, &len);
    } else {
        g.getShaderiv(obj, GL_INFO_LOG_LENGTH, &len);
    }
    std::string out;
    if (len <= 0) {
        return out;
    }
    out.resize(static_cast<std::size_t>(len));
    if (isProgram) {
        g.getProgramInfoLog(obj, len, nullptr, out.data());
    } else {
        g.getShaderInfoLog(obj, len, nullptr, out.data());
    }
    return out;
}

GLuint compileProgram(GlProc& g, const char* vsSrc, const char* fsSrc, std::string* err) {
    const GLuint vs = g.createShader(GL_VERTEX_SHADER);
    const GLuint fs = g.createShader(GL_FRAGMENT_SHADER);
    if (vs == 0 || fs == 0) {
        if (vs) g.deleteShader(vs);
        if (fs) g.deleteShader(fs);
        if (err) *err = "创建着色器失败";
        return 0;
    }
    g.shaderSource(vs, 1, &vsSrc, nullptr);
    g.shaderSource(fs, 1, &fsSrc, nullptr);
    g.compileShader(vs);
    g.compileShader(fs);

    GLint ok = 0;
    g.getShaderiv(vs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        if (err) *err = "顶点着色器编译失败: " + shaderLog(g, vs, false);
        g.deleteShader(vs);
        g.deleteShader(fs);
        return 0;
    }
    g.getShaderiv(fs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        if (err) *err = "片元着色器编译失败: " + shaderLog(g, fs, false);
        g.deleteShader(vs);
        g.deleteShader(fs);
        return 0;
    }
    const GLuint prog = g.createProgram();
    g.attachShader(prog, vs);
    g.attachShader(prog, fs);
    g.linkProgram(prog);
    g.deleteShader(vs);
    g.deleteShader(fs);

    g.getProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        if (err) *err = "着色器链接失败: " + shaderLog(g, prog, true);
        g.deleteProgram(prog);
        return 0;
    }
    return prog;
}

// 交错模板顶点:ToolLocal 坐标(3×float)+ segId(int)。stride = 16 字节。
struct Vertex {
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    std::int32_t segId = 0;
};
static_assert(sizeof(Vertex) == 16, "Vertex 应为 16 字节(3 float + 1 int)");

constexpr std::size_t kInstanceFloats = 32; // mat4 pose + mat4 invPose

} // namespace

struct SweepGpuCorrectedSampler::Impl {
    WglContext ctx;
    bool available = false;
    bool useSsbo = false;
    GLuint program = 0;
    GeometryTolerance tol;
    std::map<std::pair<int, int>, FboEntry> fboPool;
    PboRingBuffer pboRing{16};
    std::string initError_;

    // 持久模板/位姿缓冲。
    GLuint templateVao = 0, templateVbo = 0;
    GLuint instanceVbo = 0;
    GLuint poseSsbo = 0;
    SweepGpuStats lastStats;

    // uniform 位置
    GLint locPermU = -1, locPermV = -1, locDepthAxis = -1;
    GLint locUmin = -1, locVmin = -1, locDu = -1, locDv = -1;
    GLint locU0 = -1, locV0 = -1, locWidth = -1, locHeight = -1;
    GLint locDepthMin = -1, locDepthMax = -1, locZSign = -1, locNumSegments = -1;

    Impl(const GeometryTolerance& tol_)
        : tol(tol_) {
        available = ctx.valid();
        if (!available) {
            initError_ = ctx.error();
            return;
        }
        if (!ctx.makeCurrent()) {
            available = false;
            initError_ = ctx.error();
            return;
        }
        useSsbo = ctx.supportsSsbo();
        std::string err;
        program = compileProgram(
            ctx.gl,
            useSsbo ? kSweepCorrectedVertexShaderSsbo : kSweepCorrectedVertexShader,
            useSsbo ? kSweepCorrectedFragmentShaderSsbo : kSweepCorrectedFragmentShader,
            &err);
        if (program == 0) {
            available = false;
            if (err.empty()) err = "着色器初始化失败";
        } else {
            auto& g = ctx.gl;
            const GLuint segIdx = g.getUniformBlockIndex(program, "SegmentBlock");
            if (segIdx == GL_INVALID_INDEX) {
                available = false;
                err = "未找到 UBO block SegmentBlock";
            } else {
                g.uniformBlockBinding(program, segIdx, 0);
                locPermU = g.getUniformLocation(program, "uPermU");
                locPermV = g.getUniformLocation(program, "uPermV");
                locDepthAxis = g.getUniformLocation(program, "uDepthAxis");
                locUmin = g.getUniformLocation(program, "uUmin");
                locVmin = g.getUniformLocation(program, "uVmin");
                locDu = g.getUniformLocation(program, "uDu");
                locDv = g.getUniformLocation(program, "uDv");
                locU0 = g.getUniformLocation(program, "uU0");
                locV0 = g.getUniformLocation(program, "uV0");
                locWidth = g.getUniformLocation(program, "uWidth");
                locHeight = g.getUniformLocation(program, "uHeight");
                locDepthMin = g.getUniformLocation(program, "uDepthMin");
                locDepthMax = g.getUniformLocation(program, "uDepthMax");
                locZSign = g.getUniformLocation(program, "uZSign");
                locNumSegments = g.getUniformLocation(program, "uNumSegments");

                g.genVertexArrays(1, &templateVao);
                g.genBuffers(1, &templateVbo);
                g.bindVertexArray(templateVao);
                g.bindBuffer(GL_ARRAY_BUFFER, templateVbo);
                g.enableVertexAttribArray(0);
                g.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE,
                                      static_cast<GLsizei>(sizeof(Vertex)),
                                      reinterpret_cast<const void*>(0));
                g.enableVertexAttribArray(1);
                g.vertexAttribIPointer(1, 1, GL_INT, static_cast<GLsizei>(sizeof(Vertex)),
                                       reinterpret_cast<const void*>(12));

                if (useSsbo) {
                    g.genBuffers(1, &poseSsbo);
                } else {
                    g.genBuffers(1, &instanceVbo);
                    g.bindBuffer(GL_ARRAY_BUFFER, instanceVbo);
                    const GLsizei stride = static_cast<GLsizei>(kInstanceFloats * sizeof(float));
                    for (int c = 0; c < 4; ++c) {
                        const GLuint loc = static_cast<GLuint>(2 + c);
                        g.enableVertexAttribArray(loc);
                        g.vertexAttribPointer(
                            loc, 4, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(static_cast<std::size_t>(c) * 16));
                        g.vertexAttribDivisor(loc, 1);
                    }
                    for (int c = 0; c < 4; ++c) {
                        const GLuint loc = static_cast<GLuint>(6 + c);
                        g.enableVertexAttribArray(loc);
                        g.vertexAttribPointer(
                            loc, 4, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(64 + static_cast<std::size_t>(c) * 16));
                        g.vertexAttribDivisor(loc, 1);
                    }
                }
                g.bindVertexArray(0);
            }
        }
        initError_ = err;
        ctx.doneCurrent();
    }

    ~Impl() {
        if (program == 0 || !ctx.valid()) {
            return;
        }
        if (!ctx.makeCurrent()) {
            return;
        }
        auto& g = ctx.gl;
        pboRing.clear(g);
        for (auto& kv : fboPool) {
            destroyFbo(g, kv.second);
        }
        fboPool.clear();
        if (templateVao != 0) g.deleteVertexArrays(1, &templateVao);
        if (templateVbo != 0) g.deleteBuffers(1, &templateVbo);
        if (instanceVbo != 0) g.deleteBuffers(1, &instanceVbo);
        if (poseSsbo != 0) g.deleteBuffers(1, &poseSsbo);
        g.deleteProgram(program);
        program = 0;
        ctx.doneCurrent();
    }

    FboEntry& acquireFbo(GlProc& g, int w, int h) {
        auto it = fboPool.find({w, h});
        if (it != fboPool.end()) {
            return it->second;
        }
        FboEntry e;
        g.genFramebuffers(1, &e.fbo);
        g.bindFramebuffer(GL_FRAMEBUFFER, e.fbo);

        glGenTextures(1, &e.colorTex);
        glBindTexture(GL_TEXTURE_2D, e.colorTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, w, h, 0, GL_RG, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        g.framebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, e.colorTex,
                               0);

        g.genRenderbuffers(1, &e.depthRb);
        g.bindRenderbuffer(GL_RENDERBUFFER, e.depthRb);
        g.renderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
        g.framebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER,
                                  e.depthRb);

        const GLenum status = g.checkFramebufferStatus(GL_FRAMEBUFFER);
        g.bindFramebuffer(GL_FRAMEBUFFER, 0);
        if (status != GL_FRAMEBUFFER_COMPLETE) {
            destroyFbo(g, e);
        }
        return fboPool.emplace(std::make_pair(w, h), e).first->second;
    }
};

SweepGpuCorrectedSampler::SweepGpuCorrectedSampler(const GeometryTolerance& tol)
    : impl_(std::make_unique<Impl>(tol)) {}
SweepGpuCorrectedSampler::~SweepGpuCorrectedSampler() = default;

bool SweepGpuCorrectedSampler::available() const { return impl_->available; }
const std::string& SweepGpuCorrectedSampler::error() const {
    return impl_->initError_.empty() ? impl_->ctx.error() : impl_->initError_;
}

SweepGpuStats SweepGpuCorrectedSampler::stats() const { return impl_->lastStats; }

SweepAsync SweepGpuCorrectedSampler::submit(DexelAxis axis, const DexelGrid& modelGrid,
                                            const Aabb& sweptAabb,
                                            const ToolProfile& profile,
                                            const ToolMesh& tool,
                                            const std::vector<ToolPose>& poses,
                                            const SweepSubmitInfo& info) {
    const AxisProjection pr = axisProjection(axis);
    const SweepRoi roi = computeSweepRoi(axis, modelGrid, sweptAabb, 1e-3);

    SweepDepthResult res;
    res.axis = axis;
    res.motionSegmentId = info.motionSegmentId;
    res.triDexelBaseVersion = info.triDexelBaseVersion;
    res.u0 = roi.u0;
    res.v0 = roi.v0;
    res.width = roi.width;
    res.height = roi.height;
    res.uMin = roi.uMin;
    res.vMin = roi.vMin;
    res.du = roi.du;
    res.dv = roi.dv;
    res.depthMin = roi.depthMin;
    res.depthMax = roi.depthMax;
    const std::size_t npix = static_cast<std::size_t>(roi.width) * roi.height;
    res.rays.assign(npix, DexelIntervals{});

    const ToolProfileGpu gpuProfile = ToolProfileGpu::fromProfile(profile);
    // 注意:fromProfile 会静默截断到 kMaxSegments,必须用原始 profile 判断上限。
    const bool overLimits =
        profile.segments.size() > static_cast<std::size_t>(ToolProfileGpu::kMaxSegments) ||
        poses.size() > 64;
    if (!impl_->available || roi.width <= 0 || roi.height <= 0 || poses.empty() ||
        tool.mesh.vertices.empty() || tool.mesh.triangles.empty() || overLimits) {
        return SweepAsync{res, -1};
    }

    auto& ctx = impl_->ctx;
    if (!ctx.makeCurrent()) {
        return SweepAsync{res, -1};
    }
    auto& g = ctx.gl;

    const TriMesh& mesh = tool.mesh;
    const std::size_t nt = mesh.triangles.size();
    const std::size_t np = poses.size();

    // 每三角形的母线段 id:取三个顶点所属段 id 的最大值(焊接边界点归属较早段)。
    std::vector<std::uint32_t> triSeg;
    triSeg.reserve(nt);
    for (const auto& t : mesh.triangles) {
        std::uint32_t s = 0;
        for (int k = 0; k < 3; ++k) s = std::max(s, tool.vertexSegmentId[t[k]]);
        triSeg.push_back(s);
    }

    // 模板顶点 = ToolLocal 位置 + 三角形段 id,逐三角形展开(同三角形三点段 id 相同)。
    std::vector<Vertex> verts;
    verts.reserve(nt * 3);
    for (std::size_t ti = 0; ti < nt; ++ti) {
        const auto& t = mesh.triangles[ti];
        const std::int32_t segId = static_cast<std::int32_t>(triSeg[ti]);
        for (int k = 0; k < 3; ++k) {
            const Vec3& v = mesh.vertices[t[k]];
            verts.push_back({static_cast<float>(v.x), static_cast<float>(v.y),
                             static_cast<float>(v.z), segId});
        }
    }

    g.bindVertexArray(impl_->templateVao);
    g.bindBuffer(GL_ARRAY_BUFFER, impl_->templateVbo);
    g.bufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(Vertex)), verts.data(),
                 GL_STREAM_DRAW);

    // 实例数据:前向位姿 + 逆位姿(各 mat4,列主序)。
    std::vector<float> poseData;
    poseData.reserve(np * kInstanceFloats);
    for (const ToolPose& pose : poses) {
        float fwd[16];
        float inv[16];
        pose.toolToWorld.toColumnMajorFloat(fwd);
        pose.toolToWorld.inverseRigid().toColumnMajorFloat(inv);
        poseData.insert(poseData.end(), fwd, fwd + 16);
        poseData.insert(poseData.end(), inv, inv + 16);
    }
    if (impl_->useSsbo) {
        g.bindBuffer(GL_SHADER_STORAGE_BUFFER, impl_->poseSsbo);
        g.bufferData(GL_SHADER_STORAGE_BUFFER,
                     static_cast<GLsizeiptr>(poseData.size() * sizeof(float)),
                     poseData.data(), GL_STREAM_DRAW);
        g.bindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, impl_->poseSsbo);
    } else {
        g.bindBuffer(GL_ARRAY_BUFFER, impl_->instanceVbo);
        g.bufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(poseData.size() * sizeof(float)),
                     poseData.data(), GL_STREAM_DRAW);
    }

    // 母线段 std140 UBO(binding 0)。
    GLuint segUbo = 0;
    g.genBuffers(1, &segUbo);
    g.bindBuffer(GL_UNIFORM_BUFFER, segUbo);
    g.bufferData(GL_UNIFORM_BUFFER, static_cast<GLsizeiptr>(sizeof(gpuProfile)), &gpuProfile,
                 GL_STATIC_DRAW);
    g.bindBufferBase(GL_UNIFORM_BUFFER, 0, segUbo);

    FboEntry& fbo = impl_->acquireFbo(g, roi.width, roi.height);
    g.bindFramebuffer(GL_FRAMEBUFFER, fbo.fbo);
    glViewport(0, 0, roi.width, roi.height);

    g.useProgram(impl_->program);
    g.uniform1i(impl_->locPermU, pr.uAxis);
    g.uniform1i(impl_->locPermV, pr.vAxis);
    g.uniform1i(impl_->locDepthAxis, pr.depthAxis);
    g.uniform1f(impl_->locUmin, static_cast<float>(roi.uMin));
    g.uniform1f(impl_->locVmin, static_cast<float>(roi.vMin));
    g.uniform1f(impl_->locDu, static_cast<float>(roi.du));
    g.uniform1f(impl_->locDv, static_cast<float>(roi.dv));
    g.uniform1i(impl_->locU0, roi.u0);
    g.uniform1i(impl_->locV0, roi.v0);
    g.uniform1f(impl_->locWidth, static_cast<float>(roi.width));
    g.uniform1f(impl_->locHeight, static_cast<float>(roi.height));
    g.uniform1f(impl_->locDepthMin, static_cast<float>(roi.depthMin));
    g.uniform1f(impl_->locDepthMax, static_cast<float>(roi.depthMax));
    g.uniform1i(impl_->locNumSegments, gpuProfile.segmentCount);

    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    const float sentinel = static_cast<float>(SweepDepthResult::kNoDepth);
    const GLsizei count = static_cast<GLsizei>(verts.size());
    const GLsizei instances = static_cast<GLsizei>(np);

    glClearColor(sentinel, sentinel, 0.0f, 0.0f);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_TRUE, GL_FALSE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, 1.0f);
    g.drawArraysInstanced(GL_TRIANGLES, 0, count, instances);

    glClear(GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_FALSE, GL_TRUE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, -1.0f);
    g.drawArraysInstanced(GL_TRIANGLES, 0, count, instances);

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    impl_->lastStats.templateVertexBytes = verts.size() * sizeof(Vertex);
    impl_->lastStats.instanceCount = np;
    impl_->lastStats.drawCalls = 2;
    impl_->lastStats.instanced = true;
    impl_->lastStats.ssboPath = impl_->useSsbo;
    impl_->lastStats.submitCount = ++impl_->lastStats.submitCount;

    SweepAsync async;
    async.result = std::move(res);
    g.bindFramebuffer(GL_READ_FRAMEBUFFER, fbo.fbo);
    async.pboSlot = impl_->pboRing.beginReadback(
        g, roi.width, roi.height, GL_RG, GL_FLOAT);

    g.bindFramebuffer(GL_FRAMEBUFFER, 0);
    g.bindVertexArray(0);
    g.deleteBuffers(1, &segUbo);
    ctx.doneCurrent();
    return async;
}

bool SweepGpuCorrectedSampler::complete(
    SweepAsync& async, std::uint64_t timeoutNanos,
    std::optional<std::uint64_t> currentVersion) {
    if (async.pboSlot < 0) return false;
    auto& ctx = impl_->ctx;
    if (!ctx.makeCurrent()) return false;
    auto& g = ctx.gl;
    const std::size_t npix =
        static_cast<std::size_t>(async.result.width) * async.result.height;
    std::vector<float> buf(npix * 2);
    const bool ok = impl_->pboRing.completeReadback(
        g, async.pboSlot, buf.data(), npix * 2 * sizeof(float), timeoutNanos);
    if (!ok) {
        ctx.doneCurrent();
        return false;
    }
    if (currentVersion && *currentVersion != async.result.triDexelBaseVersion) {
        async.result.rays.assign(npix, DexelIntervals{});
        async.result.warnings.push_back("stale GPU corrected readback discarded");
        async.pboSlot = -1;
        ctx.doneCurrent();
        return false;
    }

    async.result.rays.assign(npix, DexelIntervals{});
    std::size_t oneSided = 0;
    for (std::size_t i = 0; i < npix; ++i) {
        const double b = static_cast<double>(buf[2 * i]);
        const double t = static_cast<double>(buf[2 * i + 1]);
        const bool hasB = buf[2 * i] < SweepDepthResult::kNoDepth * 0.5f;
        const bool hasT = buf[2 * i + 1] < SweepDepthResult::kNoDepth * 0.5f;
        if (hasB && hasT) {
            if (t - b > impl_->tol.minIntervalLength) {
                async.result.rays[i].push_back({b, t});
            }
        } else if (hasB || hasT) {
            ++oneSided;
        }
    }
    async.result.singleIntervalVerified = true;
    if (oneSided > 0) {
        async.result.warnings.push_back(
            std::to_string(oneSided) +
            " GPU corrected readback pixels with only one depth bound (degenerate rasterization)");
    }
    async.pboSlot = -1;
    ctx.doneCurrent();
    return true;
}

SweepDepthResult SweepGpuCorrectedSampler::sample(
    DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
    const ToolProfile& profile, const ToolMesh& tool,
    const std::vector<ToolPose>& poses, const SweepSubmitInfo& info) {
    SweepAsync async = submit(axis, modelGrid, sweptAabb, profile, tool, poses, info);
    if (async.pboSlot >= 0) complete(async, ~0ull);
    return async.result;
}

} // namespace camx::sim
