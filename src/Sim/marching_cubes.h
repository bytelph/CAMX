#pragma once

// Marching Cubes 等值面提取(论文第 5 章:仿真结果重建)。
// 从 SDF 网格提取 isoLevel 等值面(SDF=0 即工件表面),生成三角网格 TriMesh,
// 供 QML / OCCT 视口渲染(不经 Qt,保持 Sim 模块 Qt-free)。

#include "Sim/sdf_grid.h"
#include "Sim/sim_types.h"

#include <vector>

namespace camx::sim {

// 提取等值面(标准 Lorensen-Cline / Bourke 查找表)。顶点未焊接(每三角形 3 个顶点)。
TriMesh marchingCubes(const SdfGrid& grid, double isoLevel = 0.0);

// 在规则局部网格上提取等值面:sdf 长度 (n+1)^3,索引 ((i*(n+1)+j)*(n+1)+k);
// 网格点(i,j,k)世界坐标 = origin + cell*(i,j,k)。供静态细分(bricks)等复用。
TriMesh marchingCubes(const std::vector<double>& sdf, int n, const Vec3& origin,
                      double cell, double isoLevel);

// 与上等价,但把三角形**追加**到 out(顶点基准 = 进入时 out.vertices.size())。
// 供 OctreeStock::collectSurface 直接拼装全网格,避免每叶子临时 TriMesh 分配与二次拷贝。
void marchingCubesAppend(TriMesh& out, const std::vector<double>& sdf, int n,
                         const Vec3& origin, double cell, double isoLevel);

// 同上,但 sdf 为裸指针(长度仍须 (n+1)^3)。供 OctreeStock 用栈上 8 角点数组直接调用,
// 免去粗模 Face 叶子每片一次 std::vector<double>(8) 的堆分配(Debug 下这是重建的一大笔开销)。
void marchingCubesAppend(TriMesh& out, const double* sdf, int n,
                         const Vec3& origin, double cell, double isoLevel);

// GPU 计算着色器后端(P4)上传 MC 查找表——与 CPU 共用同一份表,保证三角面片拓扑
// (cubeIndex → 被切边/三角形)与 CPU 逐位一致,只有交点 float 插值有 ~1e-6 差异。
// edgeTable:256 项(每状态的被切边掩码);triTable:256×16 项(行主序,-1 终止)。
const int* marchingCubesEdgeTable();
const int* marchingCubesTriTable();

// Bourke 顶点序 8 角点的体素偏移(kVertDx/Dy/Dz),供 GPU host 端按与着色器一致的
// 顺序读取展平 SDF、算 cubeIndex/triCount 前缀和(顶点写回偏移,替代 GPU 原子计数器)。
const int* marchingCubesVertDx();
const int* marchingCubesVertDy();
const int* marchingCubesVertDz();

// 核对预建查找表自洽性(论文 2.4.2「核对/补齐查找表」):
// 每个 cubeIndex 的三角面片只引用其 edgeTable 中出现的边、边索引 ∈ [0,12),
// 且 256 状态的三角面片数分布符合 15 配置展开(0/1/2/3/4/5 → 2/16/50/80/76/32)。
// 供单元测试校验(核对 kEdgeTable / kTriTable 未损坏)。
bool marchingCubesLookupTableValid();

} // namespace camx::sim
