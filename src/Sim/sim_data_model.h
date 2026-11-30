#pragma once

// 三大核心数据模型一体化数据管理层(论文第 3 章引言/图 3-1)。
// 统一持有并管理:
//   工件模型 —— TriDexel(3.2)+ SDF 八叉树(3.3.2.1)[+ VDB(3.3.2.2)]
//   刀具模型 —— 回转母线刀具 + 刀具库(3.4 ProfileTool / ToolNumberToIndex)
//   数控指令 —— NC 程序(3.5 NCProgram)
// 为第 4 章仿真内核算法(扫掠体/布尔/精度优化)提供统一数据入口。

#include "Sim/instruction.h"
#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel.h"
#ifdef CAMX_HAS_OPENVDB
#include "Sim/vdb_model.h"
#endif

#include <vector>

namespace camx::sim {

// 一体化数据模型:工件(三种表示)+ 刀具库 + 数控指令统一管理。
class SimDataModel {
public:
    // 由三角网格构建毛坯:同时初始化 TriDexel 与 SDF 八叉树(误差阈值 errorK)。
    // 三个方向 TriDexel 分辨率 Nz/Nx/Ny 可不同(论文允许按毛坯尺寸差异化)。
    void initStock(const TriMesh& stock, int maxDepth, int Nz, int Nx, int Ny,
                   double errorK = 0.0);
    void initStock(const TriMesh& stock, int maxDepth, int dexelN, double errorK = 0.0);

    void setTools(std::vector<Tool> tools);
    void setProgram(std::vector<Instruction> program);

    // —— 工件模型 ——
    TriDexelModel& triDexel() { return triDexel_; }
    const TriDexelModel& triDexel() const { return triDexel_; }
    OctreeStock& octree() { return octree_; }
    const OctreeStock& octree() const { return octree_; }
#ifdef CAMX_HAS_OPENVDB
    VdbStockModel& vdb() { return vdb_; }
    const VdbStockModel& vdb() const { return vdb_; }
#endif

    // —— 刀具模型 ——
    ToolLibrary& tools() { return tools_; }
    const ToolLibrary& tools() const { return tools_; }

    // —— 数控指令 ——
    const std::vector<Instruction>& program() const { return program_; }

    // 刀具切换:按 ToolNumber 解析到刀具库索引(ToolNumberToIndex)。
    int toolIndexByNumber(int toolNumber) const { return tools_.indexByNumber(toolNumber); }

    // 工件体积(由 TriDexel Z 向 Dexel 求和)。
    double stockVolume() const { return triDexel_.volume(); }

    const TriMesh& stockMesh() const { return stock_; }
    const Aabb& bounds() const { return bounds_; }

private:
    TriMesh stock_;              // 原始毛坯三角网格(留存)
    Aabb bounds_{};
    TriDexelModel triDexel_;
    OctreeStock octree_;
#ifdef CAMX_HAS_OPENVDB
    VdbStockModel vdb_;
#endif
    ToolLibrary tools_;
    std::vector<Instruction> program_;
};

} // namespace camx::sim
