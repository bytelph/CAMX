#pragma once

// Z-MAP 高度场模型（仅用于三轴 +Z 刀轴切削）。
//
// 数据：XY 规则网格上每个节点的材料顶面 Z（height），以及统一的材料底面 zBase。
// 材料沿 -Z 方向填充到 zBase；被刀具扫掠覆盖的节点把高度压低到刀具下表面。
// 不允许倒扣/多区间——这正是三轴（刀轴恒 +Z）可以退化为高度场的条件。
//
// 四轴、3+2、五轴联动刀具姿态/侧刃可能产生悬垂或多区间，必须继续使用 Tri-Dexel。

#include "Sim/Common/sim_types.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

struct ZMapModel {
    int nx = 0;
    int ny = 0;
    double xMin = 0.0;
    double yMin = 0.0;
    double dx = 1.0;
    double dy = 1.0;
    double zBase = 0.0;    // 毛坯底面（材料从 height 向下填充到此）
    double stockTop = 0.0; // 原始毛坯顶面（用于毛坯/切削着色与快速剔除）
    std::vector<double> height; // 每个节点的当前顶面 Z
    std::uint64_t version = 0;

    bool valid() const { return nx > 0 && ny > 0 && dx > 0.0 && dy > 0.0; }
    std::size_t cellIndex(int u, int v) const {
        return static_cast<std::size_t>(v) * static_cast<std::size_t>(nx) +
               static_cast<std::size_t>(u);
    }
    bool inRange(int u, int v) const { return u >= 0 && u < nx && v >= 0 && v < ny; }
    double heightAt(int u, int v) const { return height[cellIndex(u, v)]; }
    double& mutableHeight(int u, int v) { return height[cellIndex(u, v)]; }

    // 世界 XY → 最近节点索引。返回 false 表示网格无效或不在范围。
    bool nearestNode(double x, double y, int& u, int& v) const;
    // 最近节点高度；false 表示越界。
    bool sampleHeight(double x, double y, double& h) const;

    // 原始毛坯 AABB（x/y 为网格节点覆盖范围，z 为 [zBase, stockTop]）。
    Aabb bounds() const;
    std::size_t memoryBytes() const;

    // 创建局部子高度场（保留全局节点间距和世界坐标）。
    ZMapModel copySubGrid(int u0, int v0, int uEnd, int vEnd) const;

    // 全网格初始化：材料顶面统一为 zTop，节点覆盖 [xMin+(nx-1)dx] 等。
    void configureBox(const Aabb& box, double step);
};

// 轴对齐长方体毛坯。
ZMapModel makeBoxZMapStock(const Aabb& box, double step);
// 便捷：矩形毛坯 [0,xMax]×[0,yMax]×[0,zMax]。
ZMapModel makeBoxZMapStock(double xMax, double yMax, double zMax, double step);

struct ZMapStockResult {
    bool ok = false;
    bool axisAlignedBox = false;
    std::string error;
    ZMapModel model;
};

// 从闭合 STL 网格生成 Z-MAP 毛坯：轴对齐长方体直接填顶面；一般网格沿 +Z
// 射线求最上方材料区间的顶面。单方向高度场无法表达倒扣/多区间。
ZMapStockResult makeZMapStockFromMesh(const TriMesh& mesh, double step);

} // namespace camx::sim
