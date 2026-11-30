#pragma once

// VDB 工件模型(论文 3.3.2.2 + 4.3.2.2)—— 基于 OpenVDB 的分层 SDF 距离场。
// 用 openvdb::tools::meshToLevelSet<DoubleGrid> 从三角网格体素化出窄带有向距离场:
//   · 双精度 DoubleGrid(Tree4<double,5,4,3>:中间/内部/叶 = 32³/16³/8³,论文"节点配置 5-4-3")
//   · Transform::createLinearTransform(voxelSize),论文默认 voxelSize=0.5mm
//   · halfWidth 为窄带半宽(体素单位),默认 3.0
//
// M3 VDB 路径(论文 4.3.2.2):VDB 不支持体素内嵌 Bricks,故额外维护
//   · StockGrid   —— 低精度 double SDF(网格 grid_)
//   · SweptGrid   —— Vec3i 网格,存扫掠属性 SwpetAtrribute={IDtool, InsIDlast, InsIDend}
//   · StaticStockGrid —— 高精度(staticVoxelSize)静态细分结果(网格 staticGrid_)
// 布尔(式 4-26 SDF_new = max(-SDF_SV, SDF_old))同时更新 StockGrid 与 SweptGrid;
// 静态细分对每个微体素转 StockVoxelIndex,取 3×3×3=27 邻域 sweptId 去重,按式 4-26 重算
// SDF(不回放全部 cuts,修掉 O(N²))。
// Qt-free / 无 OCCT;依赖 OpenVDB(仅 CAMX_WITH_OPENVDB=ON 时编译)。

#include "Sim/sim_types.h"
#include "Sim/static_subdivide.h"  // SweptCut(扫掠属性 {toolId, insIdLast, insIdEnd})
#include "Sim/sweep.h"             // sweptToolSdf(静态细分重算)
#include "Sim/vdb_library.h"

#include <memory>
#include <vector>

#include <openvdb/openvdb.h>

namespace camx::sim {

// VDB 工件模型:三角网格 → 窄带双精度 SDF 距离场 + SweptGrid 扫掠属性 + 静态细分。
class VdbStockModel {
public:
    VdbStockModel();
    ~VdbStockModel();

    VdbStockModel(const VdbStockModel&) = delete;
    VdbStockModel& operator=(const VdbStockModel&) = delete;

    // 从三角网格体素化构建窄带有向距离场(显式体素大小;供数据管理层/查看)。
    // voxelSize:体素边长(世界单位,论文默认 0.5mm);halfWidth:窄带半宽(体素单位)。
    void initialize(const TriMesh& mesh, double voxelSize = 0.5, double halfWidth = 3.0);

    // 从三角网格构建(对齐八叉树体素:VoxelSize = maxExtent / 2^maxDepth,式 4-24)。
    // 留存毛坯网格,供 M3 静态细分重建 StaticStockGrid。仿真(布尔/细分)走此重载。
    void initialize(const TriMesh& mesh, int maxDepth, double halfWidth = 3.0);

    // M3 VDB 布尔(式 4-26):把一条切削段的扫掠体从工件切除,并写 SweptGrid 扫掠属性。
    void subtractSweptTool(const SweptCut& cut, double stepSize, bool slerpDirections = false);

    // M3 VDB 静态细分(论文 4.3.2.2):以 staticVoxelSize 重建高精度工件模型。
    // 对每个微体素转 StockVoxelIndex,取 27 邻域 swept 属性去重,按式 4-26 重算 SDF。
    void staticSubdivide(double staticVoxelSize);

    // 采样世界坐标点 SDF(静态细分后采样高精度网格,否则采样低精度网格)。
    double sampleSdf(const Vec3& p) const;
    // 采样静态细分结果(未细分则返回 +inf)。
    double sampleStaticSdf(const Vec3& p) const;

    // 重建表面(MC / volumeToMesh;静态细分后从高精度网格提取)。
    TriMesh reconstructSurface() const;

    const openvdb::DoubleGrid& grid() const { return *grid_; }
    openvdb::DoubleGrid::Ptr gridPtr() const { return grid_; }
    const openvdb::Vec3IGrid& sweptGrid() const { return *sweptGrid_; }
    const openvdb::DoubleGrid& staticGrid() const { return *staticGrid_; }
    const TriMesh& stockMesh() const { return stockMesh_; }

    bool empty() const { return !grid_; }
    bool staticReady() const { return staticGrid_ != nullptr; }
    double voxelSize() const { return voxelSize_; }
    double staticVoxelSize() const { return staticVoxelSize_; }
    int maxDepth() const { return maxDepth_; }
    std::size_t cutCount() const { return cuts_.size(); }
    const Aabb& bounds() const { return bounds_; }

private:
    void buildStockGrid(double halfWidth);   // meshToLevelSet,对齐 bounds.min
    void buildSweptGrid();                    // Vec3i 扫掠属性网格(背景 {-1,-1,-1})
    int findCut(int toolId, int insIdLast, int insIdEnd) const;
    static TriMesh vdbToTriMesh(const openvdb::DoubleGrid& g);

    VdbLibrary lib_;
    openvdb::DoubleGrid::Ptr grid_;        // StockGrid(低精度 double SDF)
    openvdb::Vec3IGrid::Ptr sweptGrid_;    // SweptGrid({IDtool, InsIDlast, InsIDend})
    openvdb::DoubleGrid::Ptr staticGrid_;  // StaticStockGrid(高精度静态细分结果)

    TriMesh stockMesh_;                    // 毛坯网格留存(供静态细分重建)
    std::vector<SweptCut> cuts_;           // 已应用切削段(供静态细分重算扫掠体)
    double voxelSize_ = 0.5;
    double staticVoxelSize_ = 0.0;
    double wide_ = 0.0;                    // 窄带半宽(世界单位)
    int maxDepth_ = 0;
    double stepSize_ = 0.5;                // 扫掠体离散步长(与 cuts_ 配套)
    bool slerpDirections_ = false;         // 刀轴插值选项(LERP 默认 / SLERP)
    Aabb bounds_{};
};

} // namespace camx::sim
