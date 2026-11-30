#pragma once

// Z 轴 Dexel 网格(论文式 3-7/3-8):沿 +Z 射线统计与网格的交点,奇内偶外,
// 用于快速判定体素角顶点的内外符号(Distance_temp 的符号)。
// n×n 列覆盖 box 的 XY 面;每列存沿 +Z 与三角网格相交的 z 坐标(升序、偶数个,
// 区间 [z0,z1]、[z2,z3]... 为网格内部)。

#include "Sim/sim_types.h"

#include <vector>

namespace camx::sim {

class DexelGrid {
public:
    // 在 box 的 XY 面上建立 n×n 列(n>=2);n 取 (2^maxDepth + 1) 以对齐八叉树角顶点。
    void build(const TriMesh& mesh, const Aabb& box, int n);

    // 列 (a,b) 处、高度 z 是否在网格内部(闭合流形)。越界返回 false。
    bool isInside(int a, int b, double z) const;

    bool empty() const { return n_ <= 0; }
    int n() const { return n_; }

private:
    int n_ = 0;
    Aabb box_{};
    std::vector<std::vector<double>> cols_;  // n_*n_ 列,每列偶数个 z(去重后)
};

} // namespace camx::sim
