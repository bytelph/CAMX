#include "Sim/Sweep/sweep_gpu.h"

#include "Sim/Common/mat4.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Sweep/fbo_pool.h"
#include "Sim/Sweep/gl_wgl.h"
#include "Sim/Sweep/pbo_ring.h"
#include "Sim/Sweep/sweep_shaders.h"

#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

std::uint64_t hashMeshTemplate(const TriMesh& mesh,
                               const std::vector<std::uint32_t>& idx) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](const void* data, std::size_t bytes) {
        const unsigned char* p = static_cast<const unsigned char*>(data);
        for (std::size_t i = 0; i < bytes; ++i) {
            h ^= p[i];
            h *= 1099511628211ull;
        }
    };
    for (const Vec3& v : mesh.vertices) mix(&v, sizeof(Vec3));
    for (std::uint32_t i : idx) mix(&i, sizeof(i));
    return h;
}

struct CtxBatchGuard {
    WglContext& ctx;
    bool owned = false;
    ~CtxBatchGuard() {
        if (owned) ctx.doneCurrent();
    }
};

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

// 编译并链接扫掠着色器;失败返回 0 并写错误信息。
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

} // namespace

struct SweepGpuSampler::Impl {
    WglContext ctx;
    bool available = false;
    bool useSsbo = false;
    GLuint program = 0;
    GeometryTolerance tol;

    // 持久模板 VAO/VBO/IBO 与位姿缓冲(Phase 6 GPU buffer 复用)。
    GLuint templateVao = 0, templateVbo = 0, templateIbo = 0;
    GLuint instanceVbo = 0; // 3.3:instanced mat4 属性
    GLuint poseSsbo = 0;    // 4.3:mat4 pose[]
    std::size_t templateVertexCount = 0;
    std::size_t templateIndexCount = 0;
    std::uint64_t templateHash = 0;
    bool templateReady = false;
    int batchDepth = 0;

    // FBO 池(§6.7)与 PBO 环形缓冲(§6.8)。
    SweepFboPool fboPool;
    PboRingBuffer pboRing{48}; // 多组在飞（10 组×3 轴）

    // 性能统计(§16.3)。
    SweepGpuStats lastStats;

    // uniform 位置
    GLint locPermU = -1, locPermV = -1, locDepthAxis = -1;
    GLint locUmin = -1, locVmin = -1, locDu = -1, locDv = -1;
    GLint locU0 = -1, locV0 = -1, locWidth = -1, locHeight = -1;
    GLint locDepthMin = -1, locDepthMax = -1, locZSign = -1;

    Impl(const GeometryTolerance& tol_)
        : tol(tol_) {
        available = ctx.valid();
        if (!available) {
            return;
        }
        if (!ctx.makeCurrent()) {
            available = false;
            return;
        }
        useSsbo = ctx.supportsSsbo();
        std::string err;
        program = compileProgram(ctx.gl,
                                 useSsbo ? kSweepVertexShaderSsbo : kSweepVertexShader,
                                 kSweepFragmentShader, &err);
        if (program == 0) {
            available = false;
            if (err.empty()) {
                err = "着色器初始化失败";
            }
        } else {
            auto& g = ctx.gl;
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

            g.genVertexArrays(1, &templateVao);
            g.genBuffers(1, &templateVbo);
            g.genBuffers(1, &templateIbo);
            g.bindVertexArray(templateVao);
            g.bindBuffer(GL_ARRAY_BUFFER, templateVbo);
            g.enableVertexAttribArray(0);
            g.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
            g.bindBuffer(GL_ELEMENT_ARRAY_BUFFER, templateIbo);

            if (useSsbo) {
                g.genBuffers(1, &poseSsbo);
            } else {
                g.genBuffers(1, &instanceVbo);
                g.bindBuffer(GL_ARRAY_BUFFER, instanceVbo);
                for (int c = 0; c < 4; ++c) {
                    const GLuint loc = static_cast<GLuint>(1 + c);
                    g.enableVertexAttribArray(loc);
                    g.vertexAttribPointer(
                        loc, 4, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(sizeof(float) * 16),
                        reinterpret_cast<const void*>(static_cast<std::size_t>(c) * 16));
                    g.vertexAttribDivisor(loc, 1);
                }
            }
            g.bindVertexArray(0);
        }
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
        fboPool.clear(g);
        if (templateVao != 0) g.deleteVertexArrays(1, &templateVao);
        if (templateVbo != 0) g.deleteBuffers(1, &templateVbo);
        if (templateIbo != 0) g.deleteBuffers(1, &templateIbo);
        if (instanceVbo != 0) g.deleteBuffers(1, &instanceVbo);
        if (poseSsbo != 0) g.deleteBuffers(1, &poseSsbo);
        g.deleteProgram(program);
        program = 0;
        ctx.doneCurrent();
    }
};

SweepGpuSampler::SweepGpuSampler(const GeometryTolerance& tol)
    : impl_(std::make_unique<Impl>(tol)) {}
SweepGpuSampler::~SweepGpuSampler() = default;

bool SweepGpuSampler::available() const { return impl_->available; }
const std::string& SweepGpuSampler::error() const { return impl_->ctx.error(); }

SweepGpuStats SweepGpuSampler::stats() const {
    SweepGpuStats s = impl_->lastStats;
    s.fboCreateCount = impl_->fboPool.stats().createCount;
    s.fboAcquireCount = impl_->fboPool.stats().acquireCount;
    s.fboCurrentBytes = impl_->fboPool.stats().currentBytes;
    return s;
}

bool SweepGpuSampler::beginBatch() {
    if (impl_->batchDepth > 0) {
        ++impl_->batchDepth;
        return true;
    }
    if (!impl_->available || !impl_->ctx.makeCurrent()) return false;
    impl_->batchDepth = 1;
    return true;
}

void SweepGpuSampler::endBatch() {
    if (impl_->batchDepth <= 0) return;
    --impl_->batchDepth;
    if (impl_->batchDepth == 0) impl_->ctx.doneCurrent();
}

SweepAsync SweepGpuSampler::submit(DexelAxis axis, const DexelGrid& modelGrid,
                                   const Aabb& sweptAabb, const ToolMesh& tool,
                                   const std::vector<ToolPose>& poses,
                                   const SweepSubmitInfo& info) {
    const AxisProjection pr = axisProjection(axis);
    const SweepRoi roi = computeSweepRoi(axis, modelGrid, sweptAabb, 1e-3);

    SweepAsync async;
    async.result.axis = axis;
    async.result.motionSegmentId = info.motionSegmentId;
    async.result.triDexelBaseVersion = info.triDexelBaseVersion;
    async.result.u0 = roi.u0;
    async.result.v0 = roi.v0;
    async.result.width = roi.width;
    async.result.height = roi.height;
    async.result.uMin = roi.uMin;
    async.result.vMin = roi.vMin;
    async.result.du = roi.du;
    async.result.dv = roi.dv;
    async.result.depthMin = roi.depthMin;
    async.result.depthMax = roi.depthMax;
    const std::size_t npix = static_cast<std::size_t>(roi.width) * roi.height;
    async.result.rays.assign(npix, DexelIntervals{});
    async.pboSlot = -1;

    if (!impl_->available || roi.width <= 0 || roi.height <= 0 || poses.empty() ||
        tool.mesh.vertices.empty() || tool.mesh.triangles.empty()) {
        impl_->lastStats.lastError = "unavailable or empty input";
        return async;
    }

    auto& ctx = impl_->ctx;
    const bool ownedContext = impl_->batchDepth == 0;
    if (ownedContext && !ctx.makeCurrent()) {
        impl_->lastStats.lastError = "makeCurrent failed";
        return async;
    }
    CtxBatchGuard ctxGuard{ctx, ownedContext};
    auto& g = ctx.gl;

    const TriMesh& mesh = tool.mesh;
    const std::size_t nv = mesh.vertices.size();
    const std::size_t nt = mesh.triangles.size();
    const std::size_t np = poses.size();

    // 模板顶点/索引只含 ToolLocal 几何,与位姿数无关(审计 #2)。
    std::vector<float> verts;
    verts.reserve(nv * 3);
    for (const Vec3& v : mesh.vertices) {
        verts.push_back(static_cast<float>(v.x));
        verts.push_back(static_cast<float>(v.y));
        verts.push_back(static_cast<float>(v.z));
    }
    std::vector<std::uint32_t> idx;
    idx.reserve(nt * 3);
    for (const auto& t : mesh.triangles) {
        idx.push_back(t[0]);
        idx.push_back(t[1]);
        idx.push_back(t[2]);
    }

    g.bindVertexArray(impl_->templateVao);
    const std::uint64_t tmplHash = hashMeshTemplate(mesh, idx);
    if (!impl_->templateReady || tmplHash != impl_->templateHash ||
        impl_->templateVertexCount != nv || impl_->templateIndexCount != idx.size()) {
        g.bindBuffer(GL_ARRAY_BUFFER, impl_->templateVbo);
        g.bufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(float)),
                     verts.data(), GL_STREAM_DRAW);
        g.bindBuffer(GL_ELEMENT_ARRAY_BUFFER, impl_->templateIbo);
        g.bufferData(GL_ELEMENT_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(idx.size() * sizeof(std::uint32_t)), idx.data(),
                     GL_STREAM_DRAW);
        impl_->templateVertexCount = nv;
        impl_->templateIndexCount = idx.size();
        impl_->templateHash = tmplHash;
        impl_->templateReady = true;
    }

    // 位姿矩阵:每实例 16 float(列主序)。
    std::vector<float> poseData;
    poseData.reserve(np * 16);
    for (const ToolPose& pose : poses) {
        float m[16];
        pose.toolToWorld.toColumnMajorFloat(m);
        poseData.insert(poseData.end(), m, m + 16);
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

    const FboHandle fbo =
        impl_->fboPool.acquire(g, {roi.width, roi.height, GL_RG32F, 1, 1});
    if (!fbo.complete) {
        impl_->lastStats.lastError =
            "FBO incomplete for ROI " + std::to_string(roi.width) + "x" +
            std::to_string(roi.height);
        return async;
    }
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

    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    const float sentinel = static_cast<float>(SweepDepthResult::kNoDepth);
    const GLsizei count = static_cast<GLsizei>(idx.size());
    const GLsizei instances = static_cast<GLsizei>(np);

    // Pass 1:最小深度(Bottom)→ 写 R 通道。
    glClearColor(sentinel, sentinel, 0.0f, 0.0f);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_TRUE, GL_FALSE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, 1.0f);
    g.drawElementsInstanced(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr, instances);

    // Pass 2:最大深度(Top)→ 深度取负求最大,写 G 通道。
    glClear(GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_FALSE, GL_TRUE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, -1.0f);
    g.drawElementsInstanced(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr, instances);

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glFlush();

    impl_->lastStats.templateVertexBytes = verts.size() * sizeof(float);
    impl_->lastStats.instanceCount = np;
    impl_->lastStats.drawCalls = 2;
    impl_->lastStats.instanced = true;
    impl_->lastStats.ssboPath = impl_->useSsbo;
    impl_->lastStats.submitCount = ++impl_->lastStats.submitCount;

    // PBO 异步回读 + fence(§6.8),不阻塞 glReadPixels。
    g.bindFramebuffer(GL_READ_FRAMEBUFFER, fbo.fbo);
    async.pboSlot = impl_->pboRing.beginReadback(g, roi.width, roi.height, GL_RG, GL_FLOAT);
    if (async.pboSlot < 0) {
        impl_->lastStats.lastError =
            "PBO beginReadback failed for ROI " + std::to_string(roi.width) + "x" +
            std::to_string(roi.height);
    }

    g.bindFramebuffer(GL_FRAMEBUFFER, 0);
    g.bindVertexArray(0);
    return async;
}

bool SweepGpuSampler::complete(SweepAsync& async, std::uint64_t timeoutNanos,
                               std::optional<std::uint64_t> currentTriDexelVersion) {
    if (async.pboSlot < 0) {
        return false;
    }
    auto& ctx = impl_->ctx;
    const bool ownedContext = impl_->batchDepth == 0;
    if (ownedContext && !ctx.makeCurrent()) {
        return false;
    }
    CtxBatchGuard ctxGuard{ctx, ownedContext};
    auto& g = ctx.gl;
    const std::size_t npix = static_cast<std::size_t>(async.result.width) * async.result.height;
    std::vector<float> buf(npix * 2);
    const bool ok = impl_->pboRing.completeReadback(
        g, async.pboSlot, buf.data(), npix * 2 * sizeof(float), timeoutNanos);
    if (ok) {
        // 过期判定(设计 §7):调用方在等待期间 TriDexel 已更新 → 丢弃读回。
        if (currentTriDexelVersion &&
            *currentTriDexelVersion != async.result.triDexelBaseVersion) {
            async.result.rays.assign(npix, DexelIntervals{});
            async.result.warnings.push_back("stale readback discarded");
            async.pboSlot = -1; // 消费掉该 PBO 槽,避免调用方重复 complete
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
        // 单区间 GPU 路径:调用方已通过分类器证明输入为单区间。
        async.result.singleIntervalVerified = true;
        if (oneSided > 0) {
            async.result.warnings.push_back(
                std::to_string(oneSided) +
                " GPU readback pixels with only one depth bound (degenerate rasterization)");
        }
        async.pboSlot = -1; // 已完成,防止重复 complete
    }
    return ok;
}

SweepDepthResult SweepGpuSampler::sample(DexelAxis axis, const DexelGrid& modelGrid,
                                         const Aabb& sweptAabb, const ToolMesh& tool,
                                         const std::vector<ToolPose>& poses,
                                         const SweepSubmitInfo& info) {
    SweepAsync async = submit(axis, modelGrid, sweptAabb, tool, poses, info);
    if (async.pboSlot >= 0) {
        complete(async, ~0ull);
    }
    return async.result;
}

} // namespace camx::sim
