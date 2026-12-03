#include "Sim/Sweep/sweep_gpu_corrected.h"

#include "Sim/Common/mat4.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Sweep/gl_wgl.h"
#include "Sim/Sweep/profile_segment_gpu.h"
#include "Sim/Sweep/sweep_corrected_shaders.h"

#include <algorithm>
#include <cstdint>
#include <map>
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

GLuint compileProgram(GlProc& g, std::string* err) {
    const GLuint vs = g.createShader(GL_VERTEX_SHADER);
    const GLuint fs = g.createShader(GL_FRAGMENT_SHADER);
    if (vs == 0 || fs == 0) {
        if (vs) g.deleteShader(vs);
        if (fs) g.deleteShader(fs);
        if (err) *err = "创建着色器失败";
        return 0;
    }
    const GLchar* vsSrc = kSweepCorrectedVertexShader;
    const GLchar* fsSrc = kSweepCorrectedFragmentShader;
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

// 交错顶点:世界坐标(3×float)+ segId(int)+ instId(int)。stride = 20 字节。
struct Vertex {
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    std::int32_t segId = 0;
    std::int32_t instId = 0;
};
static_assert(sizeof(Vertex) == 20, "Vertex 应为 20 字节(3 float + 2 int)");

} // namespace

struct SweepGpuCorrectedSampler::Impl {
    WglContext ctx;
    bool available = false;
    GLuint program = 0;
    GeometryTolerance tol;
    std::map<std::pair<int, int>, FboEntry> fboPool;
    std::string initError_;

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
        std::string err;
        program = compileProgram(ctx.gl, &err);
        if (program == 0) {
            available = false;
            if (err.empty()) {
                err = "着色器初始化失败";
            }
        } else {
            auto& g = ctx.gl;
            // 显式绑定 UBO block → binding point(3.3 不支持 layout(binding=))。
            const GLuint segIdx = g.getUniformBlockIndex(program, "SegmentBlock");
            const GLuint poseIdx = g.getUniformBlockIndex(program, "PoseBlock");
            if (segIdx == GL_INVALID_INDEX || poseIdx == GL_INVALID_INDEX) {
                available = false;
                err = "未找到 UBO block(SegmentBlock/PoseBlock)";
            } else {
                g.uniformBlockBinding(program, segIdx, 0);
                g.uniformBlockBinding(program, poseIdx, 1);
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
        for (auto& kv : fboPool) {
            destroyFbo(g, kv.second);
        }
        fboPool.clear();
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

SweepDepthResult SweepGpuCorrectedSampler::sample(DexelAxis axis, const DexelGrid& modelGrid,
                                                  const Aabb& sweptAabb,
                                                  const ToolProfile& profile,
                                                  const ToolMesh& tool,
                                                  const std::vector<ToolPose>& poses) {
    const AxisProjection pr = axisProjection(axis);
    const SweepRoi roi = computeSweepRoi(axis, modelGrid, sweptAabb, 1e-3);

    SweepDepthResult res;
    res.axis = axis;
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
    const bool overLimits = gpuProfile.segmentCount > ToolProfileGpu::kMaxSegments ||
                            poses.size() > 64;
    if (!impl_->available || roi.width <= 0 || roi.height <= 0 || poses.empty() ||
        tool.mesh.vertices.empty() || tool.mesh.triangles.empty() || overLimits) {
        return res;
    }

    auto& ctx = impl_->ctx;
    if (!ctx.makeCurrent()) {
        return res;
    }
    auto& g = ctx.gl;

    const TriMesh& mesh = tool.mesh;
    const std::size_t nt = mesh.triangles.size();
    const std::size_t np = poses.size();

    // 每三角形的母线段 id:取该三角三个顶点所属母线段 id 的最大值(焊接边界点归属较早段,
    // 故 strip 上方的段 id 更大 → max 即该 strip 的正确段)。
    std::vector<std::uint32_t> triSeg;
    triSeg.reserve(nt);
    for (const auto& t : mesh.triangles) {
        std::uint32_t s = 0;
        for (int k = 0; k < 3; ++k) {
            s = std::max(s, tool.vertexSegmentId[t[k]]);
        }
        triSeg.push_back(s);
    }

    // 组合顶点缓冲(逐三角形展开,无索引缓冲):同三角形三角点的 segId/instId 相同 → flat
    // 插值一致。
    std::vector<Vertex> verts;
    verts.reserve(np * nt * 3);
    for (std::size_t p = 0; p < np; ++p) {
        const ToolPose& pose = poses[p];
        const std::int32_t instId = static_cast<std::int32_t>(p);
        for (std::size_t ti = 0; ti < nt; ++ti) {
            const auto& t = mesh.triangles[ti];
            const std::int32_t segId = static_cast<std::int32_t>(triSeg[ti]);
            for (int k = 0; k < 3; ++k) {
                const Vec3 w = pose.toolToWorld.transformPoint(mesh.vertices[t[k]]);
                Vertex v;
                v.px = static_cast<float>(w.x);
                v.py = static_cast<float>(w.y);
                v.pz = static_cast<float>(w.z);
                v.segId = segId;
                v.instId = instId;
                verts.push_back(v);
            }
        }
    }

    GLuint vbo = 0, vao = 0;
    g.genBuffers(1, &vbo);
    g.genVertexArrays(1, &vao);
    g.bindVertexArray(vao);
    g.bindBuffer(GL_ARRAY_BUFFER, vbo);
    g.bufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(Vertex)),
                 verts.data(), GL_STATIC_DRAW);
    g.enableVertexAttribArray(0);
    g.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(sizeof(Vertex)),
                          reinterpret_cast<const void*>(0));
    g.enableVertexAttribArray(1);
    g.vertexAttribIPointer(1, 1, GL_INT, static_cast<GLsizei>(sizeof(Vertex)),
                           reinterpret_cast<const void*>(12));
    g.enableVertexAttribArray(2);
    g.vertexAttribIPointer(2, 1, GL_INT, static_cast<GLsizei>(sizeof(Vertex)),
                           reinterpret_cast<const void*>(16));

    // 母线段 std430 UBO(binding 0)。
    GLuint segUbo = 0;
    g.genBuffers(1, &segUbo);
    g.bindBuffer(GL_UNIFORM_BUFFER, segUbo);
    g.bufferData(GL_UNIFORM_BUFFER, static_cast<GLsizeiptr>(sizeof(gpuProfile)), &gpuProfile,
                 GL_STATIC_DRAW);
    g.bindBufferBase(GL_UNIFORM_BUFFER, 0, segUbo);

    // 位姿逆矩阵 UBO(binding 1):每姿态 16 float(列主序)。
    std::vector<float> poseData;
    poseData.reserve(np * 16);
    for (const ToolPose& pose : poses) {
        float m[16];
        pose.toolToWorld.inverseRigid().toColumnMajorFloat(m);
        poseData.insert(poseData.end(), m, m + 16);
    }
    GLuint poseUbo = 0;
    g.genBuffers(1, &poseUbo);
    g.bindBuffer(GL_UNIFORM_BUFFER, poseUbo);
    g.bufferData(GL_UNIFORM_BUFFER, static_cast<GLsizeiptr>(poseData.size() * sizeof(float)),
                 poseData.data(), GL_STATIC_DRAW);
    g.bindBufferBase(GL_UNIFORM_BUFFER, 1, poseUbo);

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
    const GLsizei count = static_cast<GLsizei>(np * nt * 3);

    glClearColor(sentinel, sentinel, 0.0f, 0.0f);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_TRUE, GL_FALSE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, 1.0f);
    glDrawArrays(GL_TRIANGLES, 0, count);

    glClear(GL_DEPTH_BUFFER_BIT);
    glColorMask(GL_FALSE, GL_TRUE, GL_FALSE, GL_FALSE);
    g.uniform1f(impl_->locZSign, -1.0f);
    glDrawArrays(GL_TRIANGLES, 0, count);

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glFlush();
    glFinish();

    std::vector<float> buf(npix * 2);
    g.bindFramebuffer(GL_READ_FRAMEBUFFER, fbo.fbo);
    glReadPixels(0, 0, roi.width, roi.height, GL_RG, GL_FLOAT, buf.data());

    res.rays.assign(npix, DexelIntervals{});
    std::size_t oneSided = 0;
    for (std::size_t i = 0; i < npix; ++i) {
        const double b = static_cast<double>(buf[2 * i]);
        const double t = static_cast<double>(buf[2 * i + 1]);
        const bool hasB = buf[2 * i] < SweepDepthResult::kNoDepth * 0.5f;
        const bool hasT = buf[2 * i + 1] < SweepDepthResult::kNoDepth * 0.5f;
        if (hasB && hasT) {
            if (t - b > impl_->tol.minIntervalLength) {
                res.rays[i].push_back({b, t});
            }
        } else if (hasB || hasT) {
            ++oneSided;
        }
    }
    // 单区间 GPU 路径:调用方已通过分类器证明输入为单区间。
    res.singleIntervalVerified = true;
    if (oneSided > 0) {
        res.warnings.push_back(
            std::to_string(oneSided) +
            " GPU corrected readback pixels with only one depth bound (degenerate rasterization)");
    }

    // 清理瞬态缓冲(FBO 复用)。
    g.bindFramebuffer(GL_FRAMEBUFFER, 0);
    g.bindVertexArray(0);
    g.deleteBuffers(1, &vbo);
    g.deleteBuffers(1, &segUbo);
    g.deleteBuffers(1, &poseUbo);
    g.deleteVertexArrays(1, &vao);
    ctx.doneCurrent();
    return res;
}

} // namespace camx::sim
