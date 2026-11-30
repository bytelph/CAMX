#pragma once

// 八叉树布尔细化 GPU 后端(论文 §4.3.2.1 式 4-26,P2)。
// 把 OctreeStock::refineSdf 的 O(cuts) 扫掠体全历史回放搬到 GPU 计算着色器:后端持久持有
// WGL 4.3 上下文 + 全部已上传扫掠体的密集 float 距离场,每次布尔把「新生最细叶子的 8 角
// 顶点 + 毛坯 SDF」批量上传,一个工作项回放全部 cuts 求 SDF = max(毛坯SDF, max_i(-SV_SDF_i))
// 并输出扫掠属性。绑定调用线程的 GL 上下文(worker 线程独占,惰性创建)。
//
// 无 GL 4.3 / 驱动不支持计算着色器 / 编译失败 → available()==false,调用方回退 CPU
// refineCorners(生产路径不变)。Qt-free / 无 OCCT;仅链接 opengl32 + user32 + gdi32。

#include "Sim/sim_types.h"  // Aabb / Vec3

#include <memory>
#include <vector>

namespace camx::sim::gpu {

class SweptRefineBackend {
public:
    SweptRefineBackend();
    ~SweptRefineBackend();
    SweptRefineBackend(const SweptRefineBackend&) = delete;
    SweptRefineBackend& operator=(const SweptRefineBackend&) = delete;
    SweptRefineBackend(SweptRefineBackend&&) noexcept;
    SweptRefineBackend& operator=(SweptRefineBackend&&) noexcept;

    // 是否成功创建 GL 4.3 核心上下文并编译计算着色器程序。
    bool available() const;

    // 追加一条扫掠体的密集 float 距离场(增量;空扫掠体传 nx==0,着色器跳过该段)。
    //   dense: 行优先 (k*ny+j)*nx+i,背景=wide(正);nodeMin: 网格 (0,0,0) 节点世界坐标;
    //   nx/ny/nz: 网格尺寸;voxelSize: 体素边长;cutBounds: 该扫掠体宽松 AABB(剪枝界)。
    void addSweptVolume(const std::vector<float>& dense, const Vec3& nodeMin,
                        int nx, int ny, int nz, double voxelSize, const Aabb& cutBounds);

    // 清空已上传的扫掠体(OctreeStock::initialize 重置时调用)。
    void clear();

    // 批量细化。points: 每点 4 float (x,y,z,毛坯SDF);out: 每点 2 float (sdf, attr 的 float 化)。
    // 返回 false 表示不可用或读回失败(调用方回退 CPU refineCorners)。
    bool refineBatch(const std::vector<float>& points, std::vector<float>& out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim::gpu
