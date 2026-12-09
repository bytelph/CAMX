#pragma once

// Phase 4 重建输出网格与拓扑校验(技术方案 §9.7、§9.9)。
//
// SurfaceMesh 是 Tri-Dexel 三向补片焊接去重后的三角网格;validateMesh 统计其几何 /
// 拓扑健康度(退化三角形、越界索引、重复面、非流形边、开放边、符号体积),供单元测试
// 与运行时诊断。Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/sim_types.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace camx::sim {

struct SurfaceMesh {
    std::vector<Vec3> positions;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    std::vector<Vec3> faceNormals; // 每三角形单位外法向(与 triangles 对齐,外法向由补片绕向保证)

    Aabb bounds;
    void updateBounds(); // 由 positions 重算 bounds
};

struct MeshValidationReport {
    bool finiteCoords = true;      // 所有顶点坐标有限
    bool indicesInRange = true;    // 所有三角形索引在顶点范围内
    std::size_t degenerateTriangles = 0; // 面积 ≤ degenerateTriangleArea 的三角形
    std::size_t duplicateFaces = 0;      // 三个顶点集合完全相同的面(按排序索引判重)
    std::size_t nonManifoldEdges = 0;    // 被 >2 个三角形共享的边
    std::size_t openEdges = 0;           // 被恰好 1 个三角形共享的边(网格边界)
    double signedVolume = 0.0;           // 闭合 + 外法向一致时 > 0
    bool watertight = false;             // 无开放边、无非流形边(闭合流形)
};

// 校验网格并统计拓扑 / 几何健康度(技术方案 §9.7)。
MeshValidationReport validateMesh(const SurfaceMesh& mesh, const GeometryTolerance& tol);

} // namespace camx::sim
