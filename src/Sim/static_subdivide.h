#pragma once

// 静态细分重构(论文第 4.3.2.1 节「动态低模—静态高模」)。
// 动态仿真用低精度均匀 SDF 网格(SdfGrid);静态观察时把表面单元(窄带)细分为
// N×N×N 微体素(Bricks),逐点重算精确 SDF(毛坯 + 各切削段扫掠体),再逐 Brick
// 运行 marching cubes,得到比基础分辨率更细腻的工件表面。保持 Qt-free / 无 OCCT。

#include "Sim/sdf_grid.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

// 一条已解析的切削段:某把刀具沿直线从 from 扫掠到 to(圆弧已离散为多段)。
// tool 为拷贝(自包含),使切削段不依赖调用方刀具库的生命周期。
struct SweptCut {
    Tool tool;
    Posture from;
    Posture to;

    // 扫掠属性(论文 SweptAttribute = {IDtool, InsIDlast, InsIDend}):
    // toolId    = 刀具在刀具数据模块中的索引 IDtool
    // insIdLast = 上一条指令索引 InsIDlast(其终点位姿 = from)
    // insIdEnd  = 当前指令索引 InsIDend(其终点位姿 = to)
    // 无指令上下文(直接构造扫掠体)时保持 -1。
    int32_t toolId = -1;
    int32_t insIdLast = -1;
    int32_t insIdEnd = -1;
};

// 静态细分:对 baseGrid 的表面单元(8 角 SDF 有正有负)细分为 subdivN×subdivN×subdivN
// 微体素,逐点用 refinedSdf = max(毛坯SDF, max_i(-扫掠体SDF_i)) 重算,再逐 Brick 提取
// 等值面并合并输出。subdivN < 2 时返回空网格。stepSize 为扫掠体离散采样步长,
// slerpDirections 为刀轴插值选项(false=LERP 默认)。
TriMesh staticSubdivide(const SdfGrid& baseGrid, const TriMesh& stock,
                        const std::vector<SweptCut>& cuts, int subdivN,
                        double stepSize, bool slerpDirections = false);

} // namespace camx::sim
