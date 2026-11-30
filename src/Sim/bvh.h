#pragma once

// 包围盒层次结构(BVH):加速「点到三角网格最近距离」与「点在网格内外」的射线判定。
// 论文 §5.1 步骤 3/4 用 GPU 计算着色器并行求点-三角距离(23:1);CPU 侧等价手段即
// BVH 空间加速,使 SDF 初始化从 O(点×三角) 降到 O(点×log 三角)。
// 结果与逐三角形暴力计算严格一致:min 运算满足结合律,AABB 距离是子树内所有三角形
// 距离的精确下界,故剪枝不改变最小值;射线判定的奇偶计数不变。
// Qt-free / 无 OCCT / 无 OpenVDB。

#include "Sim/sim_types.h"

#include <cstdint>
#include <limits>
#include <vector>

namespace camx::sim {

class TriangleBvh {
public:
    // 由三角网格构建 BVH。mesh 必须在 bvh 存活期内有效(本类只持指针,不拷贝几何)。
    explicit TriangleBvh(const TriMesh& mesh);

    // 点到最近三角面的最短无向距离(空网格返回 +inf)
    double nearestDistance(const Vec3& p) const;

    // 点在网格内/外(奇偶射线,与 pointInsideMesh 同方向、同语义;空网格恒 false)
    bool isInside(const Vec3& p) const;

    // 有向距离(内负外正)
    double signedDistance(const Vec3& p) const;

    bool empty() const { return nodes_.empty(); }

private:
    struct Node {
        Aabb box;
        int32_t left = -1;      // 子节点索引(叶节点为 -1)
        int32_t right = -1;
        uint32_t triStart = 0;  // 叶节点:重排后三角下标区间 [triStart, triStart+triCount)
        uint32_t triCount = 0;
    };

    int build(int begin, int end, int depth);
    double nearestRecursive(int nodeIdx, const Vec3& p, double best) const;
    int rayCountRecursive(int nodeIdx, const Vec3& o, const Vec3& d) const;

    const TriMesh* mesh_ = nullptr;
    std::vector<Vec3> centroid_;    // 每三角质心(按原三角下标)
    std::vector<uint32_t> triIdx_;  // 重排后的三角下标
    std::vector<Node> nodes_;
    Vec3 rayDir_;
};

} // namespace camx::sim
