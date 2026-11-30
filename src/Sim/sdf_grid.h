#pragma once

// 均匀 SDF 体素网格(论文「基于离散建模」的仿真内核核心:可变工件场)。
// 存储每个网格点(分辨率 + 1)³ 的有向距离;切除 = 对受影响网格点做 CSG 差集
//   SDF = max(SDF_毛坯, -SDF_扫掠刀具)。
// 自适应八叉树(octree_stock)作为紧凑查询/重建结构,后续从本网格构建(P4/P6)。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <cstddef>
#include <vector>

namespace camx::sim {

class SdfGrid {
public:
    // 由三角网格初始化:每维体素数 = resolution,网格点 = resolution + 1
    void initialize(const TriMesh& mesh, int resolution);

    // 任意点 SDF(三线性插值);越界返回 +inf
    double sampleSdf(const Vec3& p) const;

    // 布尔减:把刀具沿 from→to 的扫掠体从工件中切除(离散采样步长 stepSize)
    void subtractSweptTool(const Tool& tool, const Posture& from, const Posture& to,
                           double stepSize);

    const Aabb& bounds() const { return bounds_; }
    double cellSize() const { return cell_; }
    int resolution() const { return res_; }
    double value(int i, int j, int k) const { return sdf_[index(i, j, k)]; }
    const double* sdfData() const { return sdf_.data(); }  // 底层 SDF 数组(供 MC/细分复用)
    Vec3 gridPoint(int i, int j, int k) const;
    std::size_t index(int i, int j, int k) const;

private:
    Aabb bounds_{};
    int res_ = 0;
    double cell_ = 0.0;
    std::vector<double> sdf_;
};

} // namespace camx::sim
