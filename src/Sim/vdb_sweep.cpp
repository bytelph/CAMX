#include "Sim/vdb_sweep.h"

#include "Sim/sweep.h"
#include "Sim/gpu/swept_build.h"  // P5 GPU 扫掠体建场后端

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

#include <openvdb/tools/Interpolation.h>

namespace camx::sim {

VdbSweptVolume::VdbSweptVolume() = default;
VdbSweptVolume::~VdbSweptVolume() = default;

void VdbSweptVolume::build(const Tool& tool, const Posture& from, const Posture& to,
                           const Aabb& stockBounds, int maxDepth,
                           double stepSize, double narrowBandVoxels,
                           bool slerpDirections, const Aabb* materialBounds,
                           gpu::SweptBuildBackend* gpuBuild) {
    grid_.reset();
    svBounds_ = Aabb{};
    nodeMin_ = Vec3{};
    nx_ = ny_ = nz_ = 0;
    voxelSize_ = 0.0;
    wide_ = 0.0;

    if (tool.diameter <= 0.0 || tool.length <= 0.0) return;

    // 体素大小与八叉树对齐(式 4-24):VoxelSize = max(长,宽,高) / 2^N
    const Vec3 ext = stockBounds.extent();
    const int depth = std::max(1, maxDepth);
    const double maxExtent = std::max({ext.x, ext.y, ext.z});
    if (maxExtent <= 0.0) return;
    voxelSize_ = maxExtent / std::ldexp(1.0, depth);
    wide_ = narrowBandVoxels * voxelSize_;

    // 粗扫掠体包围盒 → 对齐 SVboundBox(式 4-25)。
    // 裁剪到材料实际 AABB + 窄带半宽:材料只存在于 materialBounds 内,超出毛坯的刀具部分
    // (刀杆/刀柄外伸)对布尔 max(stockSdf, -sweptSdf) 无贡献——refineSdf 仅在 stockSdf<0 时
    // 才采 sweptSdf,而 stockSdf<0 ⟹ p∈materialBounds。加 wide 裕量是为了保留材料边界处
    // 三线性插值所需的窄带节点(边界点插值模板跨出材料最多 ~1 体素),确保裁剪逐位等价。
    // sweptToolBounds 仍按完整 tool.length 计算(见 octree_stock.cpp 的 cutBounds_),那是给
    // refineSdf 做 1-Lipschitz 空间剪枝用的宽松界;这里收紧的是 VDB 网格本身,两者独立且都正确。
    Aabb raw = sweptToolBounds(tool, from, to, stepSize, slerpDirections);
    const Aabb* clip = materialBounds ? materialBounds : &stockBounds;
    const double margin = std::max(wide_, voxelSize_);  // 至少 1 体素,覆盖插值模板
    raw.min.x = std::max(raw.min.x, clip->min.x - margin);
    raw.min.y = std::max(raw.min.y, clip->min.y - margin);
    raw.min.z = std::max(raw.min.z, clip->min.z - margin);
    raw.max.x = std::min(raw.max.x, clip->max.x + margin);
    raw.max.y = std::min(raw.max.y, clip->max.y + margin);
    raw.max.z = std::min(raw.max.z, clip->max.z + margin);

    auto axisCounts = [&](double mn, double mx, double origin) {
        const int vMin = int(std::floor((mn - origin) / voxelSize_));
        const int vMax = int(std::ceil((mx - origin) / voxelSize_));
        return std::pair<int, int>{vMin, vMax};
    };
    const auto [vMinX, vMaxX] = axisCounts(raw.min.x, raw.max.x, stockBounds.min.x);
    const auto [vMinY, vMaxY] = axisCounts(raw.min.y, raw.max.y, stockBounds.min.y);
    const auto [vMinZ, vMaxZ] = axisCounts(raw.min.z, raw.max.z, stockBounds.min.z);

    // 对齐后的 SVboundBox:min 向外扩半体素、max 也向外扩半体素,使体素中心落在角顶点格上。
    svBounds_.min = {stockBounds.min.x + (vMinX - 0.5) * voxelSize_,
                     stockBounds.min.y + (vMinY - 0.5) * voxelSize_,
                     stockBounds.min.z + (vMinZ - 0.5) * voxelSize_};
    svBounds_.max = {stockBounds.min.x + (vMaxX + 0.5) * voxelSize_,
                     stockBounds.min.y + (vMaxY + 0.5) * voxelSize_,
                     stockBounds.min.z + (vMaxZ + 0.5) * voxelSize_};

    const int nx = vMaxX - vMinX + 1;
    const int ny = vMaxY - vMinY + 1;
    const int nz = vMaxZ - vMinZ + 1;
    if (nx <= 0 || ny <= 0 || nz <= 0) return;
    nx_ = nx; ny_ = ny; nz_ = nz;

    // 网格变换:节点(i,j,k) → world = nodeMin + (i,j,k)*voxelSize,
    // 使节点恰落在八叉树角顶点 stock.min + k*voxelSize 上(OpenVDB 三线性插值以节点为采样点)。
    const Vec3 nodeMin{stockBounds.min.x + vMinX * voxelSize_,
                       stockBounds.min.y + vMinY * voxelSize_,
                       stockBounds.min.z + vMinZ * voxelSize_};
    nodeMin_ = nodeMin;
    openvdb::math::Transform::Ptr xform =
        openvdb::math::Transform::createLinearTransform(voxelSize_);
    xform->postTranslate(openvdb::Vec3d(nodeMin.x, nodeMin.y, nodeMin.z));

    grid_ = openvdb::DoubleGrid::create(wide_);  // 背景 = 窄带半宽(正,外部)
    grid_->setTransform(xform);

    // P5:GPU dense-fill 快速路径——把逐体素 sweptToolSdf 的粗扫描 + 黄金分割搬到 GPU。
    // 仅当后端非空(调用方持久持有)且窄带模式下尝试;成功则 grid_ 已填好,直接返回。
    if (gpuBuild && narrowBandVoxels > 0.0 &&
        buildDenseGpu(tool, from, to, stepSize, slerpDirections, gpuBuild))
        return;

    // 窄带跳步 + 单维划分子空间并行(论文 §4.3.1.2 图 4-28 / 算法 4-3):
    //   把 SVboundBox 沿最大维度切成互不相交的平板,每线程在自己的平板内独立做窄带跳步
    //   (visited 掩码与球标记均裁剪到本平板),写进线程私有网格,最后 Tree::merge 进主网格。
    //   SV_SDF 是 1-Lipschitz 有向距离场:某节点 sdf(p)=D 时,以 p 为心、(|D|-wide) 为半径的
    //   球内所有节点同号且 |sdf|>wide → 整块跳过,不必逐点黄金分割。
    //   窄带内(|sdf|<wide)存精确 sdf;深层内部写 -wide(负),远场外部靠背景 +wide(正)。
    //   OpenVDB Tree::merge(MERGE_ACTIVE_STATES) 专为「跨不相交区域并行计算后合并」设计(逐体素拷值)。
    const int dims[3] = {nx, ny, nz};
    int splitAxis = 0;
    if (dims[1] > dims[splitAxis]) splitAxis = 1;
    if (dims[2] > dims[splitAxis]) splitAxis = 2;
    const int splitLen = dims[splitAxis];

    const size_t total = size_t(nx) * size_t(ny) * size_t(nz);

    // 单维划分子空间并行(论文 §4.3.1.2)的启动成本——线程 fork/join + 每线程私有网格 +
    // merge/prune——对小网格不划算:quick/演示场景每段扫掠体仅几十~几百体素,多线程反而更慢。
    // 仅当体素总量足够大时才并行,否则 slab 数=1,复用同一条窄带跳步代码(单线程)。
    constexpr size_t kParallelMinVoxels = 8192;
    constexpr int kMinSlabThickness = 6;  // 每平板至少 6 体素厚,否则球跳步(R≈2~3)被平板边界剪碎
    int nSlab = std::max(1, int(std::thread::hardware_concurrency()));
    nSlab = std::min(nSlab, splitLen);
    nSlab = std::min(nSlab, splitLen / kMinSlabThickness);
    if (nSlab < 1) nSlab = 1;
    if (total < kParallelMinVoxels)
        nSlab = 1;

    std::vector<openvdb::DoubleGrid::Ptr> localGrids(nSlab);
    const double invVoxel = 1.0 / voxelSize_;

#pragma omp parallel for schedule(static) num_threads(nSlab)
    for (int s = 0; s < nSlab; ++s) {
        const int lo = int(long(s) * splitLen / nSlab);
        const int hi = int(long(s + 1) * splitLen / nSlab);
        if (lo >= hi) continue;

        // 本平板在三个轴上的 [lo,hi) 范围(非切分轴取全域)。
        int iLo = 0, iHi = nx, jLo = 0, jHi = ny, kLo = 0, kHi = nz;
        if (splitAxis == 0) { iLo = lo; iHi = hi; }
        else if (splitAxis == 1) { jLo = lo; jHi = hi; }
        else { kLo = lo; kHi = hi; }

        auto lg = openvdb::DoubleGrid::create(wide_);
        lg->setTransform(xform);
        auto acc = lg->getAccessor();

        if (narrowBandVoxels > 0.0) {
            std::vector<uint8_t> visited(total, 0);
            const auto vidx = [nx, ny](int i, int j, int k) {
                return (size_t(k) * size_t(ny) + size_t(j)) * size_t(nx) + size_t(i);
            };

            // 以 (ci,cj,ck) 为心、R 体素为半径标记球(裁剪到本平板):置 visited;
            // interior 写 -wide,否则留背景。
            auto markBall = [&](int ci, int cj, int ck, int R, bool interior) {
                const long rsq = long(R) * long(R);
                for (int dk = -R; dk <= R; ++dk) {
                    const int k = ck + dk;
                    if (k < kLo || k >= kHi) continue;
                    for (int dj = -R; dj <= R; ++dj) {
                        const int j = cj + dj;
                        if (j < jLo || j >= jHi) continue;
                        const int djdjk = dj * dj + dk * dk;
                        for (int di = -R; di <= R; ++di) {
                            if (djdjk + di * di > rsq) continue;
                            const int i = ci + di;
                            if (i < iLo || i >= iHi) continue;
                            const size_t id = vidx(i, j, k);
                            if (visited[id]) continue;
                            visited[id] = 1;
                            if (interior)
                                acc.setValueOn(openvdb::Coord(i, j, k), -wide_);
                        }
                    }
                }
            };

            for (int k = kLo; k < kHi; ++k)
                for (int j = jLo; j < jHi; ++j)
                    for (int i = iLo; i < iHi; ++i) {
                        const size_t id = vidx(i, j, k);
                        if (visited[id]) continue;

                        const Vec3 c{nodeMin.x + i * voxelSize_,
                                     nodeMin.y + j * voxelSize_,
                                     nodeMin.z + k * voxelSize_};
                        const double sdf = sweptToolSdf(tool, from, to, stepSize, c, slerpDirections);
                        const double a = std::fabs(sdf);

                        if (a < wide_) {
                            // 窄带内:存精确距离场。
                            visited[id] = 1;
                            acc.setValueOn(openvdb::Coord(i, j, k), sdf);
                        }
                        else {
                            // 窄带外:以 (|sdf|-wide) 为半径整块跳步(内部负 / 外部正)。
                            const int R = int((a - wide_) * invVoxel);  // a>=wide_,R>=0
                            markBall(i, j, k, R, /*interior=*/ sdf < 0.0);
                        }
                    }
        }
        else {
            // 回退:dense fill(无窄带,精确但慢),同样按平板并行;narrowBandVoxels<=0 用于 A/B 对照。
            for (int k = kLo; k < kHi; ++k)
                for (int j = jLo; j < jHi; ++j)
                    for (int i = iLo; i < iHi; ++i) {
                        const Vec3 c{nodeMin.x + i * voxelSize_,
                                     nodeMin.y + j * voxelSize_,
                                     nodeMin.z + k * voxelSize_};
                        acc.setValueOn(openvdb::Coord(i, j, k),
                                       sweptToolSdf(tool, from, to, stepSize, c, slerpDirections));
                    }
        }

        localGrids[s] = lg;
    }

    // 合并各平板私有网格(论文 §4.3.1.2 单维划分子空间后合并)。
    for (auto& lg : localGrids)
        if (lg)
            grid_->tree().merge(lg->tree());
}

bool VdbSweptVolume::buildDenseGpu(const Tool& tool, const Posture& from,
                                   const Posture& to, double stepSize,
                                   bool slerpDirections, gpu::SweptBuildBackend* backend) {
    if (!backend) return false;
    const std::size_t total = std::size_t(nx_) * std::size_t(ny_) * std::size_t(nz_);
    // GPU dense-fill 对全部体素逐点黄金分割,体素量过大时收益被 CPU 窄带跳步(大球整块跳过)
    // 反超;保守上限 1M。网格被裁剪到材料 AABB ± 窄带裕量,常态仅几百~几千体素,远低于上限。
    constexpr std::size_t kGpuMaxVoxels = std::size_t(1) << 20;
    if (total == 0 || total > kGpuMaxVoxels) return false;

    // 逐体素世界坐标(与 exportDenseFloat 同一 (k,j,i) 行优先序)。
    std::vector<Vec3> pts;
    pts.reserve(total);
    for (int k = 0; k < nz_; ++k)
        for (int j = 0; j < ny_; ++j)
            for (int i = 0; i < nx_; ++i)
                pts.push_back({nodeMin_.x + i * voxelSize_,
                               nodeMin_.y + j * voxelSize_,
                               nodeMin_.z + k * voxelSize_});

    if (!backend->available()) return false;
    std::vector<float> sdf;
    if (!backend->computeSweptSdf(tool, from, to, stepSize, slerpDirections, pts, sdf))
        return false;
    if (sdf.size() != total) return false;

    // 与 CPU 窄带跳步同一分类:|sdf|<wide 存精确值;内部(sdf<=-wide)写 -wide;外部靠背景 +wide。
    auto acc = grid_->getAccessor();
    std::size_t idx = 0;
    for (int k = 0; k < nz_; ++k)
        for (int j = 0; j < ny_; ++j)
            for (int i = 0; i < nx_; ++i, ++idx) {
                const double s = double(sdf[idx]);
                if (std::fabs(s) < wide_)
                    acc.setValueOn(openvdb::Coord(i, j, k), s);
                else if (s < 0.0)
                    acc.setValueOn(openvdb::Coord(i, j, k), -wide_);
            }
    return true;
}

double VdbSweptVolume::sampleSdf(const Vec3& p) const {
    if (!grid_) return std::numeric_limits<double>::infinity();
    const openvdb::Vec3d wp(p.x, p.y, p.z);
    const openvdb::Vec3d ip = grid_->transform().worldToIndex(wp);
    return openvdb::tools::BoxSampler::sample(grid_->tree(), ip);
}

bool VdbSweptVolume::exportDenseFloat(std::vector<float>& out, Vec3& nodeMin,
                                      int& nx, int& ny, int& nz) const {
    if (!grid_ || nx_ <= 0 || ny_ <= 0 || nz_ <= 0) return false;
    nodeMin = nodeMin_;
    nx = nx_; ny = ny_; nz = nz_;

    const std::size_t total = std::size_t(nx) * std::size_t(ny) * std::size_t(nz);
    out.resize(total);
    // ConstAccessor::getValue 对 inactive 体素返回背景值(wide),active 返回存值,
    // 故直接逐体素读取即可得到正确密集场(窄带精确 sdf / 内部 -wide / 外部背景 +wide)。
    openvdb::DoubleGrid::ConstAccessor acc = grid_->getConstAccessor();
    std::size_t idx = 0;
    for (int k = 0; k < nz; ++k)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                out[idx++] = float(acc.getValue(openvdb::Coord(i, j, k)));
    return true;
}

} // namespace camx::sim
