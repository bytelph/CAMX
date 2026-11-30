#pragma once

// VDB 五轴扫掠体距离场模型(论文 4.3.1.2)。
// 把刀具沿 from→to 的直线扫掠体体素化为 openvdb::DoubleGrid 距离场:
//   · 体素大小与八叉树对齐:VoxelSize = max(maxLen,maxWid,maxHei) / 2^N(式 4-24)
//   · SVboundBox 对齐偏移(式 4-25):节点落在八叉树角顶点格上(见计划 §6.8)
//   · 每节点采样 SV_SDF = min_t Tool_SDF(p, pose(t)),双精度
//   · 窄带跳步(图 4-28 / 算法 4-3):窄带内存精确 sdf,深层内部写 -wide、远场外部靠背景 +wide
// 供 M2.4 八叉树布尔(式 4-26 SDF_new = max(-SDF_SV, SDF_old))与 M3 静态细分查询。
// Qt-free / 无 OCCT;依赖 OpenVDB(仅 CAMX_WITH_OPENVDB=ON 时编译)。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/vdb_library.h"

#include <memory>
#include <vector>

#include <openvdb/openvdb.h>

namespace camx::sim {

namespace gpu { class SweptBuildBackend; }  // P5 GPU 建场后端(完整类型见 Sim/gpu/swept_build.h)

// 单条直线切削段的扫掠体距离场(瞬时,随每次布尔重建)。
class VdbSweptVolume {
public:
    VdbSweptVolume();
    ~VdbSweptVolume();

    VdbSweptVolume(const VdbSweptVolume&) = delete;
    VdbSweptVolume& operator=(const VdbSweptVolume&) = delete;

    // 体素化刀具扫掠体。
    //   stockBounds:工件立方体包围盒(确定体素对齐原点/式 4-24,边长=max 维度)
    //   materialBounds:毛坯网格实际 AABB(未立方化)。非空时把网格裁剪到 materialBounds
    //     +窄带半宽(材料只存在于其中,外伸刀杆/刀柄对布尔无贡献),避免为死区建体素。
    //     传 nullptr 则退化为按 stockBounds 裁剪(测试小盒即 material==stock 的情形)。
    //   maxDepth:八叉树最大层数 N(式 4-24 的 2^N)
    //   stepSize:扫掠体 SV_SDF 离散步长(传给 sweptToolSdf)
    //   narrowBandVoxels:窄带半宽(体素单位,论文 wide);<=0 时回退 dense fill(A/B 对照)
    //   slerpDirections:刀轴插值(false=LERP 默认,true=SLERP)
    //   gpuBuild:P5 —— 复用的 GPU 建场后端(调用方持久持有,避免每段重建 WGL 上下文)。
    //     非空且 narrowBandVoxels>0 且体素总量 <= 1M 时尝试 GPU dense-fill;失败自动回退 CPU 窄带。
    //     传 nullptr 则走 CPU double 逐位一致路径。
    void build(const Tool& tool, const Posture& from, const Posture& to,
               const Aabb& stockBounds, int maxDepth,
               double stepSize = 0.5, double narrowBandVoxels = 3.0,
               bool slerpDirections = false, const Aabb* materialBounds = nullptr,
               gpu::SweptBuildBackend* gpuBuild = nullptr);

    // 世界坐标点采样扫掠体 SDF(三线性插值;窄带外返回背景值,内部为负)。
    double sampleSdf(const Vec3& p) const;

    const openvdb::DoubleGrid& grid() const { return *grid_; }
    openvdb::DoubleGrid::Ptr gridPtr() const { return grid_; }

    bool empty() const { return !grid_; }
    double voxelSize() const { return voxelSize_; }
    // 对齐后的 SVboundBox(式 4-25)。
    const Aabb& bounds() const { return svBounds_; }

    // 导出密集 float 距离场(供 GPU SSBO 上传,P2):
    //   out 填 nx*ny*nz 个 float,行优先 (k*ny+j)*nx+i,背景=wide(窄带外/远场外部);
    //   nodeMin 返回网格 (0,0,0) 节点的世界坐标(角顶点恰对齐该节点格);
    //   nx/ny/nz 返回网格尺寸。失败(无网格)返回 false。
    bool exportDenseFloat(std::vector<float>& out, Vec3& nodeMin,
                          int& nx, int& ny, int& nz) const;

private:
    // P5:GPU dense-fill 快速路径。成功写满 grid_ 并返回 true;失败返回 false(调用方回退 CPU 窄带)。
    bool buildDenseGpu(const Tool& tool, const Posture& from, const Posture& to,
                      double stepSize, bool slerpDirections, gpu::SweptBuildBackend* backend);

    VdbLibrary lib_;
    openvdb::DoubleGrid::Ptr grid_;
    double voxelSize_ = 0.0;
    double wide_ = 0.0;      // 窄带半宽(世界单位)
    Aabb svBounds_{};
    Vec3 nodeMin_{};         // 网格 (0,0,0) 节点世界坐标(式 4-25 对齐后)
    int nx_ = 0, ny_ = 0, nz_ = 0;  // 网格尺寸
};

} // namespace camx::sim
