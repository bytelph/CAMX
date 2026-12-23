#pragma once

// 仿真结果网格导出简化（STL）公共接口。
// Qt-free / OCCT-free / 公开头文件不暴露 CGAL 类型。
// 设计见 docs/superpowers/specs/2026-12-21-sim-mesh-simplify-design.md。

#include "Sim/Common/sim_types.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <string>

namespace camx::sim {

struct MeshSimplifyParams {
    // 误差容限(mm)。<=0 时自动：clamp(autoToleranceRatio * dexelStepMm, 0.001, 0.02)
    double toleranceMm = 0.0;
    double autoToleranceRatio = 0.02;
    // 仅 toleranceMm<=0 时使用：本次仿真实际采样步长（NC 自适应调小后取模型真实步长）。
    double dexelStepMm = 0.0;

    // 共面/共线判定阈值：1 = 精确共面（默认）。
    double planarCosThreshold = 1.0;
    // 特征边二面角阈值（度）：大于它的边标为约束边，不参与折叠。
    double featureAngleDeg = 30.0;

    // 0 = 由包络容限决定尽量简化；>0 时达到该三角形数即停止（停止谓词）。
    std::size_t maxFaces = 0;

    // 焊接容限(mm)。0 = 自动：max(vertexWeldEpsilon, 8*FLT_EPSILON*max|坐标|)。
    double weldEpsilonMm = 0.0;

    bool enablePlanarStage = true;
    bool runSelfIntersectionCheck = true;
};

struct MeshSimplifyReport {
    bool ok = false;
    std::string error;   // 人类可读（中文）；ok=false 时必填
    std::string warning; // 非致命降级说明（如平面阶段回退方案 B）
    bool cancelled = false;

    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t planarTriangles = 0; // 平面阶段后（跳过时为 weldedTriangles）
    std::size_t simplifiedTriangles = 0;
    std::size_t inputOpenEdges = 0, inputNonManifoldEdges = 0;
    std::size_t components = 0;
    std::size_t qemAttempts = 0;

    bool closed = false, manifold = false, outward = false;
    bool selfIntersecting = false;

    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0; // 简化网格采样点到原始网格
    double maxDeviationInToOutMm = 0.0; // 原始网格采样点到简化网格
    double rmsDeviationMm = 0.0;
    double volumeBefore = 0.0, volumeAfter = 0.0;

    std::array<double, 5> stageElapsedMs{}; // 合并焊接 / 修复定向 / 平面 / QEM / 校验
};

struct MeshSimplifyResult {
    TriMesh mesh; // 简化后的全局网格（顶点 + 三角形索引）
    MeshSimplifyReport report;
};

// 阶段 1（合并/焊接/拓扑预检）的独立入口，不依赖 CGAL，任何构建配置下都可用。
struct MeshWeldResult {
    bool ok = false; // 预检通过（闭合且无非流形边）才为 true
    std::string error;
    TriMesh mesh;
    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t openEdges = 0, nonManifoldEdges = 0;
};

MeshWeldResult weldExportMesh(const TriMesh& rawSoup, const MeshSimplifyParams& params);

// 同步、线程安全、无全局状态；cancel 非空时在阶段之间与边折叠循环中检查。
// 无论是否启用 CGAL，都会先执行阶段 1 并把其统计写入 report：
//   - 阶段 1 预检失败 → ok=false，error 为预检错误（优先于 CGAL 未启用提示）；
//   - 阶段 1 通过但 CAMX_WITH_CGAL 未启用（stub）→ ok=false，
//     error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"。
MeshSimplifyResult simplifyMeshForExport(const TriMesh& rawSoup,
                                         const MeshSimplifyParams& params,
                                         const std::atomic<bool>* cancel = nullptr);

// 二进制 STL：80 字节头 + uint32 三角形数 + 每三角形 (法线, 3 顶点) float32 + attr 0；
// 法线由面绕向计算并归一化。写临时文件后改名，失败不留下半成品。
bool writeBinaryStl(const std::string& path, const TriMesh& mesh,
                    std::string* error = nullptr);

} // namespace camx::sim
