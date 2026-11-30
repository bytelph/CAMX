#include "Sim/octree_stock.h"

#include "Sim/marching_cubes.h"
#include "Sim/sweep.h"
#include "Sim/gpu/sdf_compute.h"  // P3 GPU 精确距离场后端(初始化角顶点距离)
#include "Sim/gpu/mc_compute.h"   // P4 GPU marching cubes 后端(全量表面重建)
#ifdef CAMX_HAS_OPENVDB
#include "Sim/vdb_sweep.h"  // VdbSweptVolume 完整类型(析构 sweptVolumes_ 需要)
#include "Sim/gpu/swept_refine.h"  // P2 GPU 布尔细化后端(析构 gpuRefine_ 需要)
#include "Sim/gpu/swept_build.h"   // P5 GPU 建场后端(构造 gpuBuild_ 需要完整类型)
#endif

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>

namespace camx::sim {

namespace {

std::size_t countLeaves(const OctreeNode* n) {
    if (!n) return 0;
    if (n->isLeaf) return 1;
    std::size_t c = 0;
    for (int i = 0; i < 8; ++i) c += countLeaves(n->child[i].get());
    return c;
}

// 两个 AABB 之间的距离(相交/重叠时为 0)。
double distanceBetweenAabbs(const Aabb& a, const Aabb& b) {
    const double dx = std::max(0.0, std::max(a.min.x - b.max.x, b.min.x - a.max.x));
    const double dy = std::max(0.0, std::max(a.min.y - b.max.y, b.min.y - a.max.y));
    const double dz = std::max(0.0, std::max(a.min.z - b.max.z, b.min.z - a.max.z));
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

OctreeStock::OctreeStock() = default;
OctreeStock::~OctreeStock() = default;
OctreeStock::OctreeStock(OctreeStock&&) noexcept = default;
OctreeStock& OctreeStock::operator=(OctreeStock&&) noexcept = default;

void OctreeStock::initialize(const TriMesh& mesh, int maxDepth, double errorK) {
    root_.reset();
    cuts_.clear();
    sweptAttributes_.clear();
    cutBounds_.clear();
#ifdef CAMX_HAS_OPENVDB
    sweptVolumes_.clear();
    gpuRefine_.reset();  // GPU 后端绑定的 GL 上下文属旧线程;initialize 后于当前线程惰性重建
    gpuBuild_.reset();
#endif
    leafCount_ = 0;
    maxDepth_ = std::max(0, maxDepth);
    errorK_ = errorK;
    surfaceCache_.reset();  // 整树重建,表面缓存一并作废(所有新叶子 surfDirty 默认 true)

    bounds_ = mesh.boundingBox();
    materialBounds_ = bounds_;  // 记录未立方化的实际 AABB(VDB 建场用它裁剪外伸刀杆)
    const Vec3 ext = bounds_.extent();
    const double side = std::max({ext.x, ext.y, ext.z});
    if (side <= 0.0) return;  // 退化网格

    // 根取立方体(以 AABB 最小角为原点,边长为最大维度),保证体素为立方(式 4-24 思想)。
    bounds_.max = bounds_.min + Vec3(side, side, side);
    voxelSize_ = side / double(uint64_t(1) << maxDepth_);

    // 拷贝毛坯并构建 BVH。stockMesh_ 用 unique_ptr 堆上存放,使 BVH 的 mesh_ 裸指针在
    // OctreeStock 跨线程 std::move 后仍有效(值成员移动会改变对象地址 → 悬垂指针)。
    stockMesh_ = std::make_unique<TriMesh>(mesh);
    stockBvh_ = std::make_unique<TriangleBvh>(*stockMesh_);

    // Z 轴 Dexel(式 3-7/3-8):(2^maxDepth+1)^2 列,提供角顶点内外符号。
    dexel_.build(*stockMesh_, bounds_, (1 << maxDepth_) + 1);

    root_ = std::make_unique<OctreeNode>();
    root_->box = bounds_;

    // 自适应细分:仅「可能跨表面」的节点细分到最大深度,完全在表面一侧(全内/全外)的
    // 节点直接折叠为叶子。判定用「节点中心到毛坯表面的无向距离 > 外接球半径」——由
    // 距离函数的 1-Lipschitz 性保证整个节点都在表面同侧,是保守且精确的(绝不误折叠
    // 含表面的节点)。这替代了「满细分到 2^(3d) 再合并」,使大深度(细体素)不再内存/时间
    // 爆炸;自底向上的 Empty/Solid/Face(errorK) 合并仍由后续 mergeAll 完成。
    std::function<void(OctreeNode&, int)> buildAdaptive = [&](OctreeNode& node, int depth) {
        const Vec3 c = node.box.center();
        const double d = stockBvh_->nearestDistance(c);          // 无向距离(内/外均为正)
        const double r = (node.box.max - node.box.min).length() * 0.5;  // 外接球半径
        if (depth >= maxDepth_ || d > r) {
            node.isLeaf = true;   // 全内或全外;角点 SDF 符号由下一步 initCorners 统一计算
            return;
        }
        node.isLeaf = false;
        const Vec3 mn = node.box.min;
        const Vec3 mx = node.box.max;
        for (int i = 0; i < 8; ++i) {
            auto child = std::make_unique<OctreeNode>();
            child->box.min =
                Vec3((i & 1) ? c.x : mn.x, (i & 2) ? c.y : mn.y, (i & 4) ? c.z : mn.z);
            child->box.max =
                Vec3((i & 1) ? mx.x : c.x, (i & 2) ? mx.y : c.y, (i & 4) ? mx.z : c.z);
            buildAdaptive(*child, depth + 1);
            node.child[i] = std::move(child);
        }
    };
    buildAdaptive(*root_, 0);

    // 收集全部叶子(满细分 → 2^(3*maxDepth) 个)。
    std::vector<OctreeNode*> leaves;
    std::function<void(OctreeNode&)> collectLeaves = [&](OctreeNode& node) {
        if (node.isLeaf) {
            leaves.push_back(&node);
            return;
        }
        for (int i = 0; i < 8; ++i)
            if (node.child[i]) collectLeaves(*node.child[i]);
    };
    collectLeaves(*root_);

    // 计算角点 SDF(式 3-14):点-三角无向距离(式 3-9~3-13)+ Dexel 符号(式 3-7/3-8)。
    //   P3:GPU 计算着色器批量求「角顶点到毛坯网格所有面片的最短无向距离」,CPU 侧叠加
    //   Dexel 内外符号(符号由 Dexel 决定,与距离量值解耦,仍逐位精确)。无 GL 4.3 / 编译
    //   失败 / 读回不完整 → 回退 OpenMP CPU BVH。叶子互不相交,写回只碰本叶子,OpenMP 安全。
    const int nLeaves = int(leaves.size());
    bool gpuInitOk = false;
    if (nLeaves > 0) {
        // 惰性构造:构造函数在本线程创建 WGL 无头上下文,块末析构即释放(不跨线程存续)。
        gpu::SdfComputeBackend sdfGpu;
        if (sdfGpu.available()) {
            // ① 打包全部叶子 8 角顶点(顺序:i*8 + c 对应 leaves[i] 的 corner(c))。
            std::vector<Vec3> pts;
            pts.reserve(std::size_t(nLeaves) * 8);
            for (int i = 0; i < nLeaves; ++i)
                for (int c = 0; c < 8; ++c)
                    pts.push_back(leaves[std::size_t(i)]->box.corner(c));
            // ② 展平毛坯三角面片顶点(每三角形 3 顶点)。
            std::vector<Vec3> tris;
            tris.reserve(stockMesh_->triangles.size() * 3);
            for (const auto& t : stockMesh_->triangles)
                for (int k = 0; k < 3; ++k)
                    tris.push_back(stockMesh_->vertices[t[std::size_t(k)]]);
            // ③ GPU 求无向距离(式 3-9~3-13),④ CPU 并行叠加 Dexel 符号并写回。
            const std::vector<float> dists = sdfGpu.computeDistances(pts, tris);
            if (dists.size() == pts.size()) {
                #pragma omp parallel for
                for (int i = 0; i < nLeaves; ++i) {
                    double mag[8];
                    for (int c = 0; c < 8; ++c)
                        mag[c] = double(dists[std::size_t(i) * 8 + std::size_t(c)]);
                    applyCorners(*leaves[std::size_t(i)], mag);
                }
                gpuInitOk = true;
            }
            // computeDistances 返回不完整 → gpuInitOk 保持 false,落回下方 CPU BVH。
        }
    }
    if (!gpuInitOk) {
        #pragma omp parallel for
        for (int i = 0; i < nLeaves; ++i) initCorners(*leaves[i]);
    }

    // 自底向上合并(串行;合并节点会重算其角点 SDF)。
    std::function<void(OctreeNode&)> mergeAll = [&](OctreeNode& node) {
        if (node.isLeaf) return;
        for (int i = 0; i < 8; ++i)
            if (node.child[i]) mergeAll(*node.child[i]);
        tryMerge(node, /*useRefine*/ false);
    };
    mergeAll(*root_);

    leafCount_ = countLeaves(root_.get());
}

bool OctreeStock::insideByDexel(const Vec3& p) const {
    const double inv = 1.0 / voxelSize_;
    const int a = int(std::llround((p.x - bounds_.min.x) * inv));
    const int b = int(std::llround((p.y - bounds_.min.y) * inv));
    return dexel_.isInside(a, b, p.z);
}

double OctreeStock::refineSdf(const Vec3& p, int32_t* sweptAttrIdx) const {
    // 完整最终 SDF = max(毛坯SDF, max_i(-扫掠体SDF_i)) = 式 4-26 逐段累积的结果。
    // 毛坯 SDF 用 nearestDistance + insideByDexel(与 initCorners 同源),替代 signedDistance:
    // signedDistance 额外做一次 BVH 奇偶射线判定(isInside),而 initCorners 已用 Dexel 符号,
    // 二者对水密毛坯逐位一致,这里省掉那次射线遍历(Debug 下这是 refineSdf 的一笔大开销)。
    double d = stockBvh_ ? stockBvh_->nearestDistance(p)
                         : std::numeric_limits<double>::infinity();
    if (d != std::numeric_limits<double>::infinity() && insideByDexel(p)) d = -d;
    if (sweptAttrIdx) *sweptAttrIdx = -1;
    // 空/表面外侧(d>=0):切削只减材料,式 4-26 的 max 不可能更负,直接返回(免去全量回放)。
    if (d >= 0.0 || cuts_.empty()) return d;
    // 空间剪枝:扫掠体 SDF >= 点到其包围盒的距离 bd,故若 bd >= -d,则 -sweptSdf <= d,
    // 该段不可能增大 d(精确,非近似),可安全跳过。轴对齐预剪枝:distance >= max(dx,dy,dz),
    // 任一轴间距 >= -d 即跳过,免去对远离 p 的切削段做 sqrt(结果与全量 sqrt 判定逐位一致)。
    const Aabb pb{p, p};
    for (std::size_t i = 0; i < cuts_.size(); ++i) {
        const Aabb& b = cutBounds_[i];
        const double dx = std::max(0.0, std::max(pb.min.x - b.max.x, b.min.x - pb.max.x));
        if (dx >= -d) continue;
        const double dy = std::max(0.0, std::max(pb.min.y - b.max.y, b.min.y - pb.max.y));
        if (dy >= -d) continue;
        const double dz = std::max(0.0, std::max(pb.min.z - b.max.z, b.min.z - pb.max.z));
        if (dz >= -d) continue;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) >= -d) continue;
        const double cut = sweptSdfAt(i, p);
        if (-cut > d) {
            d = -cut;
            if (sweptAttrIdx) *sweptAttrIdx = int32_t(i);  // 索引 cuts_/sweptAttributes_(平行)
        }
    }
    return d;
}

double OctreeStock::refineSdfOver(const Vec3& p, const std::vector<int32_t>& cutIds) const {
    // 静态细分(算法 4-4 步9-12):SDF_micro = max(毛坯SDF, max_i(-SV_SDF(p, SV_i))),
    // 仅遍历叶子 8 顶点 sweptId 去重后的扫掠体,不回放全部 cuts。
    double d = stockBvh_ ? stockBvh_->signedDistance(p)
                         : std::numeric_limits<double>::infinity();
    const Aabb pb{p, p};
    for (const int32_t i : cutIds) {
        if (i < 0 || std::size_t(i) >= cuts_.size()) continue;
        // 空间剪枝:与 refineSdf 同(点到扫掠体包围盒距离 >= -d 则不可能增大 d)。
        if (distanceBetweenAabbs(pb, cutBounds_[std::size_t(i)]) >= -d) continue;
        const double cut = sweptSdfAt(std::size_t(i), p);
        if (-cut > d) d = -cut;
    }
    return d;
}

double OctreeStock::sweptSdfAt(std::size_t i, const Vec3& p) const {
#ifdef CAMX_HAS_OPENVDB
    if (i < sweptVolumes_.size() && sweptVolumes_[i] && !sweptVolumes_[i]->empty()) {
        const VdbSweptVolume& sv = *sweptVolumes_[i];
        // 对齐包围盒之外:该点距扫掠体 > 窄带半宽,扫掠体 SDF 为正且不切此处。
        // VDB 背景值 = wide(小正数),直接用会把 -SDF_SV 抬到 -wide,误切深处材料,故返回 +inf。
        if (!sv.bounds().contains(p)) return std::numeric_limits<double>::infinity();
        return sv.sampleSdf(p);
    }
#endif
    return sweptToolSdf(cuts_[i].tool, cuts_[i].from, cuts_[i].to, stepSize_, p, slerpDirections_);
}

void OctreeStock::initCorners(OctreeNode& node) {
    double mag[8];
    for (int i = 0; i < 8; ++i)
        mag[i] = stockBvh_->nearestDistance(node.box.corner(i));  // 式 3-9~3-13 精确距离
    applyCorners(node, mag);
}

void OctreeStock::applyCorners(OctreeNode& node, const double mag[8]) {
    node.bitState = 0;
    node.sweptId.fill(-1);
    node.bricks.reset();
    for (int i = 0; i < 8; ++i) {
        const bool inside = insideByDexel(node.box.corner(i));  // 式 3-7/3-8 符号
        node.sdf[i] = inside ? -mag[i] : mag[i];                // 式 3-14
        if (node.sdf[i] < 0.0) node.bitState |= uint8_t(1u << i);
    }
}

void OctreeStock::refineCorners(OctreeNode& node) {
    node.bitState = 0;
    node.sweptId.fill(-1);
    node.bricks.reset();
    for (int i = 0; i < 8; ++i) {
        int32_t attr = -1;
        node.sdf[i] = refineSdf(node.box.corner(i), &attr);
        node.sweptId[i] = attr;  // 同步记录改写该顶点的扫掠体索引(论文 ID_Swept)
        if (node.sdf[i] < 0.0) node.bitState |= uint8_t(1u << i);
    }
}

void OctreeStock::buildSubtreeStructure(OctreeNode& node, int depth,
                                        std::vector<OctreeNode*>& toRefine) {
    if (depth >= maxDepth_) {
        node.isLeaf = true;
        toRefine.push_back(&node);  // 角点 SDF 由后续并行 refineCorners 统一计算
        return;
    }

    node.isLeaf = false;
    const Vec3 c = node.box.center();
    const Vec3 mn = node.box.min;
    const Vec3 mx = node.box.max;
    for (int i = 0; i < 8; ++i) {
        auto child = std::make_unique<OctreeNode>();
        child->box.min =
            Vec3((i & 1) ? c.x : mn.x, (i & 2) ? c.y : mn.y, (i & 4) ? c.z : mn.z);
        child->box.max =
            Vec3((i & 1) ? mx.x : c.x, (i & 2) ? mx.y : c.y, (i & 4) ? mx.z : c.z);
        buildSubtreeStructure(*child, depth + 1, toRefine);
        node.child[i] = std::move(child);
    }
}

void OctreeStock::mergeBoolean(OctreeNode& node) {
    if (node.isLeaf) return;
    for (int i = 0; i < 8; ++i)
        if (node.child[i]) mergeBoolean(*node.child[i]);

    bool allEmpty = true, allSolid = true;
    for (int i = 0; i < 8; ++i) {
        const OctreeNode* c = node.child[i].get();
        if (!c || !c->isLeaf) return;
        switch (c->leafState()) {
        case LeafState::Empty: allSolid = false; break;
        case LeafState::Solid: allEmpty = false; break;
        case LeafState::Face:  allEmpty = false; allSolid = false; break;
        }
    }

    if (allEmpty || allSolid || (errorK_ > 0.0 && errorMergeOk(node))) {
        // 父角 i = child[i].sdf[i](见 errorMergeOk 注释),直接从子节点复制,避免 refineCorners
        // 的 O(cuts) 全历史重算;结果与 tryMerge(useRefine=true) 的 refineCorners 逐位一致。
        for (int i = 0; i < 8; ++i) {
            node.sdf[i] = node.child[i]->sdf[i];
            node.sweptId[i] = node.child[i]->sweptId[i];
        }
        node.bitState = 0;
        for (int i = 0; i < 8; ++i)
            if (node.sdf[i] < 0.0) node.bitState |= uint8_t(1u << i);
        for (auto& c : node.child) c.reset();
        node.isLeaf = true;
        node.surfDirty = true;
        node.surfBegin = 0;
        node.surfCount = 0;
        node.bricks.reset();
    }
}

bool OctreeStock::tryMerge(OctreeNode& node, bool useRefine) {
    bool allEmpty = true, allSolid = true;
    for (int i = 0; i < 8; ++i) {
        const OctreeNode* c = node.child[i].get();
        if (!c || !c->isLeaf) return false;  // 只能合并「8 子全为叶子」的节点
        switch (c->leafState()) {
        case LeafState::Empty: allSolid = false; break;
        case LeafState::Solid: allEmpty = false; break;
        case LeafState::Face:  allEmpty = false; allSolid = false; break;
        }
    }

    // Empty/Solid 无条件合并(符号一致,内部/外部量值无需精确);
    // 跨表面节点(含 Face 子节点)仅当三线性重建误差 < errorK 才合并。
    // 注意:不能要求「8 子全为 Face」——单一平面最多只能穿过 2×2×2 块中 6 个子单元,
    // 全 Face 几乎不可能;真正的误差控制是 errorMergeOk(式 3-14)。
    if (allEmpty || allSolid || (errorK_ > 0.0 && errorMergeOk(node))) {
        for (auto& c : node.child) c.reset();
        node.isLeaf = true;
        // 合并出的新叶子表面是全新的,缓存区间作废(旧 8 子叶子的区间随节点销毁一并丢弃)。
        node.surfDirty = true;
        node.surfBegin = 0;
        node.surfCount = 0;
        if (useRefine) refineCorners(node);
        else initCorners(node);
        return true;
    }
    return false;
}

// Face 局部误差 K 合并:父节点 8 角 = child[i].sdf[i](父角点与对应子角点重合);
// 用父 8 角三线性重建子格点(3×3×3)的 SDF,与子角点精确值比较,全部 |误差| < K 才合并。
bool OctreeStock::errorMergeOk(const OctreeNode& node) const {
    std::array<double, 8> parent{};
    for (int i = 0; i < 8; ++i) parent[i] = node.child[i]->sdf[i];

    auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
    auto trilinear = [&](double tx, double ty, double tz) {
        const double c00 = lerp(parent[0], parent[1], tx);
        const double c01 = lerp(parent[2], parent[3], tx);
        const double c10 = lerp(parent[4], parent[5], tx);
        const double c11 = lerp(parent[6], parent[7], tx);
        const double c0 = lerp(c00, c01, ty);
        const double c1 = lerp(c10, c11, ty);
        return lerp(c0, c1, tz);
    };

    for (int c = 0; c < 3; ++c)
        for (int b = 0; b < 3; ++b)
            for (int a = 0; a < 3; ++a) {
                // 子格点 (a/2,b/2,c/2) 的真实 SDF = 对应子节点的角顶点。
                const int ci = (a >= 1 ? 1 : 0) | (b >= 1 ? 2 : 0) | (c >= 1 ? 4 : 0);
                const int corner = (a >> 1) | ((b >> 1) << 1) | ((c >> 1) << 2);
                const double truth = node.child[ci]->sdf[corner];
                const double approx = trilinear(0.5 * a, 0.5 * b, 0.5 * c);
                if (std::fabs(truth - approx) > errorK_) return false;
            }
    return true;
}

void OctreeStock::subtractSweptTool(const Tool& tool, const Posture& from,
                                    const Posture& to, double stepSize, bool slerpDirections) {
    SweptCut cut;
    cut.tool = tool;
    cut.from = from;
    cut.to = to;
    // toolId/insIdLast/insIdEnd 保持 -1(无指令上下文,直接构造扫掠体)。
    subtractSweptTool(cut, stepSize, slerpDirections);
}

void OctreeStock::subtractSweptTool(const SweptCut& cut, double stepSize, bool slerpDirections) {
    if (!root_) return;
    const int32_t sweptAttrId = int32_t(sweptAttributes_.size());
    sweptAttributes_.push_back({cut.toolId, cut.insIdLast, cut.insIdEnd});
    cuts_.push_back(cut);
    stepSize_ = stepSize;
    slerpDirections_ = slerpDirections;
    const Aabb cb = sweptToolBounds(cut.tool, cut.from, cut.to, stepSize, slerpDirections);
    cutBounds_.push_back(cb);
#ifdef CAMX_HAS_OPENVDB
    // P2+P5:先惰性创建 GPU 布尔细化后端(worker 线程独占,GL 上下文在此线程)以确定 GPU 可用性,
    // 再用同一判断决定是否 GPU 建场(P5)与 GPU 布尔细化(P2),二者共用 float 精度,符号一致。
    if (!gpuRefine_)
        gpuRefine_ = std::make_unique<gpu::SweptRefineBackend>();
    const bool gpuAvailable = gpuRefine_->available();
    // P5 建场后端同样惰性创建并持久复用(否则每段切削重建 WGL 上下文,~10ms 纯 CPU 开销)。
    if (gpuAvailable && !gpuBuild_)
        gpuBuild_ = std::make_unique<gpu::SweptBuildBackend>();

    // 论文 §4.3.1:把当前切削段的刀具扫掠体预建为 VDB 距离场,布尔/细化走 O(1) 三线性采样,
    // 替代逐角点黄金分割求极值。VDB 节点恰对齐八叉树角顶点(build 内 nodeMin=stock.min+k*voxelSize)。
    //   gpuBuild 非空(P5)时走 GPU dense-fill(float,~1e-6 相对误差);否则 CPU 窄带(double)。
    auto sv = std::make_unique<VdbSweptVolume>();
    sv->build(cut.tool, cut.from, cut.to, bounds_, maxDepth_, stepSize, 3.0, slerpDirections,
              &materialBounds_, /*gpuBuild=*/ gpuAvailable ? gpuBuild_.get() : nullptr);

    // 增量上传本段扫掠体的密集 float 距离场。后端持久持有全部扫掠体,后续 refineBatch 一次回放所有 cuts。
    if (gpuAvailable) {
        std::vector<float> dense;
        Vec3 nodeMin;
        int nx = 0, ny = 0, nz = 0;
        if (!sv->empty())
            sv->exportDenseFloat(dense, nodeMin, nx, ny, nz);  // 失败→nx=0,着色器跳过该段
        gpuRefine_->addSweptVolume(dense, nodeMin, nx, ny, nz, sv->voxelSize(), cb);
    }
    sweptVolumes_.push_back(std::move(sv));
#endif
    // P1+P2:「collect → 并行 refine(OpenMP 或 GPU)→ merge」三阶段布尔细化。
    //   ① 串行:结构细分 + 当前切削段角点更新,收集本次新生的最细叶子(只做 cheap 的
    //      当前段 max 更新与结构细分,不碰 O(cuts) 的 refineSdf);
    //   ② 并行:对新生叶子算最终 SDF = max(毛坯SDF, max_i(-SV_SDF_i)) = 式 4-26。
    //      - GPU 路径(P2):initCorners 算毛坯 SDF(纯 double,与 refineSdf 同源)→ GPU 回放
    //        全部 cuts 的密集距离场(float,~1e-6 相对误差,符号安全);
    //      - CPU 回退(P1):refineCorners 全量 double refineSdf(逐位一致)。
    //      OpenMP 4 线程:CPU 路径内存延迟受限(BVH nearestDistance 与 VDB BoxSampler 都是
    //      指针追逐),实测 20 逻辑核机器上 ~4 线程最优(8+ 线程 L3 抖动反慢);GPU 路径的
    //      initCorners 同受此约束,固定 4 线程。
    //   ③ 串行:自底向上 mergeBoolean,合并出的新叶子直接从 8 子节点复制角点(父角 i =
    //      child[i].sdf[i]),不再 O(cuts) 重算。
    std::vector<OctreeNode*> toRefine;
    toRefine.reserve(leafCount_);
    applyCutStructure(*root_, cb, 0, sweptAttrId, toRefine);

    const int nRefine = int(toRefine.size());
    bool refined = false;  // 是否已由 GPU 完成细化(否则走 CPU 回退)
#ifdef CAMX_HAS_OPENVDB
    if (gpuRefine_ && gpuRefine_->available() && nRefine > 0) {
        // ① initCorners 算毛坯 SDF(纯 double,与 CPU refineSdf 同源)。
#pragma omp parallel for schedule(static) num_threads(4)
        for (int i = 0; i < nRefine; ++i)
            initCorners(*toRefine[std::size_t(i)]);

        // ② 打包角顶点 (x,y,z,毛坯SDF)。
        std::vector<float> pts;
        pts.reserve(std::size_t(nRefine) * 8 * 4);
        for (int i = 0; i < nRefine; ++i) {
            const OctreeNode& nd = *toRefine[std::size_t(i)];
            for (int c = 0; c < 8; ++c) {
                const Vec3 p = nd.box.corner(c);
                pts.push_back(float(p.x));
                pts.push_back(float(p.y));
                pts.push_back(float(p.z));
                pts.push_back(float(nd.sdf[c]));  // 毛坯 SDF(initCorners 已算)
            }
        }

        // ③ GPU 回放 cuts + ④ 写回叶子(sdf/attr/bitState)。
        std::vector<float> res;
        const bool gpuOk = gpuRefine_->refineBatch(pts, res) &&
                           res.size() == std::size_t(nRefine) * 8 * 2;
        if (gpuOk) {
            for (int i = 0; i < nRefine; ++i) {
                OctreeNode& nd = *toRefine[std::size_t(i)];
                nd.bitState = 0;
                for (int c = 0; c < 8; ++c) {
                    const std::size_t o = std::size_t(i) * 16 + std::size_t(c) * 2;
                    nd.sdf[c] = double(res[o + 0]);
                    nd.sweptId[c] = int32_t(res[o + 1]);
                    if (nd.sdf[c] < 0.0) nd.bitState |= uint8_t(1u << c);
                }
            }
            refined = true;
        }
        // refineBatch 失败/读回不完整 → refined 保持 false,落回下方 CPU refineCorners 补算。
    }
#endif
    if (!refined) {
#pragma omp parallel for schedule(static) num_threads(4)
        for (int i = 0; i < nRefine; ++i)
            refineCorners(*toRefine[std::size_t(i)]);
    }

    mergeBoolean(*root_);
    leafCount_ = countLeaves(root_.get());
}

void OctreeStock::applyCutStructure(OctreeNode& node, const Aabb& cb, int depth,
                                    int32_t sweptAttrId, std::vector<OctreeNode*>& toRefine) {
    if (node.isLeaf) {
        // 窄带裁剪:节点整体在扫掠体包围盒外,且最深内角也不被切到 → 可安全跳过(精确)。
        const double bd = distanceBetweenAabbs(cb, node.box);
        double minSdf = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 8; ++i) minSdf = std::min(minSdf, node.sdf[i]);
        if (bd > 0.0 && bd >= -minSdf) return;

        const std::size_t cur = cuts_.size() - 1;  // 当前切削段(subtractSweptTool 先 push 再 applyCutStructure)
        bool sdfChanged = false;
        for (int i = 0; i < 8; ++i) {
            const Vec3 p = node.box.corner(i);
            const double sv = sweptSdfAt(cur, p);
            const double ns = std::max(node.sdf[i], -sv);  // 式 4-26
            if (ns != node.sdf[i]) {
                node.sdf[i] = ns;
                node.sweptId[i] = sweptAttrId;  // 同步保存扫掠体索引 ID_Swept
                sdfChanged = true;
            }
        }
        node.bitState = 0;
        for (int i = 0; i < 8; ++i)
            if (node.sdf[i] < 0.0) node.bitState |= uint8_t(1u << i);
        if (sdfChanged)
            node.surfDirty = true;  // 角点 SDF 变化 → 表面贡献失效,增量重建时重提取

        // 表面落进粗叶子 → 细分到最大深度,重算角点 SDF(含当前切除),自适应解析新表面。
        // 另:细扫掠体可能完全穿过 Solid 叶子内部而不触及 8 角点(interior-cut 丢失)——
        // 角点不变号、叶子保持 Solid,若不细分则该切屑被静默丢弃。判断条件用「叶子 AABB 与
        // 扫掠体 AABB 相交(bd<=0)」而非中心点 SDF:中心点可能落在细通道之外,造成漏判。
        // 相交即强制细分到 maxDepth,新生最细叶子交由后续并行 refineCorners 精确重算,
        // 未真正切除的子节点由 mergeBoolean 合并回(自底向上、从子节点复制角点)。
        const LeafState ls = node.leafState();
        const bool interiorCut = (ls == LeafState::Solid && depth < maxDepth_ && bd <= 0.0);
        if (depth < maxDepth_ && (ls == LeafState::Face || interiorCut)) {
            node.isLeaf = false;
            const Vec3 c = node.box.center();
            const Vec3 mn = node.box.min;
            const Vec3 mx = node.box.max;
            for (int i = 0; i < 8; ++i) {
                auto child = std::make_unique<OctreeNode>();
                child->box.min = Vec3((i & 1) ? c.x : mn.x, (i & 2) ? c.y : mn.y,
                                      (i & 4) ? c.z : mn.z);
                child->box.max = Vec3((i & 1) ? mx.x : c.x, (i & 2) ? mx.y : c.y,
                                      (i & 4) ? mx.z : c.z);
                buildSubtreeStructure(*child, depth + 1, toRefine);
                node.child[i] = std::move(child);
            }
        }
        return;
    }

    for (int i = 0; i < 8; ++i)
        if (node.child[i])
            applyCutStructure(*node.child[i], cb, depth + 1, sweptAttrId, toRefine);
}

void OctreeStock::staticSubdivide(int nBrick) {
    if (!root_ || nBrick < 2) return;
    // 先串行收集窄带叶子(只读 sdf/leafState,无共享写),再对叶子列表 OpenMP 并行算 bricks。
    std::vector<OctreeNode*> leaves;
    leaves.reserve(leafCount_);
    collectSubdivLeaves(*root_, leaves);

    const int n = int(leaves.size());
#pragma omp parallel for schedule(static)
    for (int i = 0; i < n; ++i)
        subdivideLeaf(*leaves[std::size_t(i)], nBrick);
}

void OctreeStock::collectSubdivLeaves(OctreeNode& node, std::vector<OctreeNode*>& out) {
    if (node.isLeaf) {
        // 窄带判定:Face 叶子,或 min|sdf| <= 叶子尺寸(窄带内 Empty/Solid)。
        const double cell = node.box.max.x - node.box.min.x;
        double minAbs = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 8; ++i) minAbs = std::min(minAbs, std::fabs(node.sdf[i]));
        const bool narrow = (node.leafState() == LeafState::Face) || (minAbs <= cell);
        if (narrow) out.push_back(&node);
        return;
    }
    for (int i = 0; i < 8; ++i)
        if (node.child[i]) collectSubdivLeaves(*node.child[i], out);
}

void OctreeStock::subdivideLeaf(OctreeNode& node, int nBrick) {
    // M3(算法 4-4 步9):叶子 8 顶点 sweptId 去重,静态细分只回放这些扫掠体,
    // 不再回放全部 cuts,消除单次细分随累计 cuts 的 O(N²)(修掉 D3/D5)。
    std::vector<int32_t> ids;
    for (int i = 0; i < 8; ++i) {
        const int32_t sid = node.sweptId[i];
        if (sid < 0) continue;
        if (std::find(ids.begin(), ids.end(), sid) == ids.end()) ids.push_back(sid);
    }

    const int np = nBrick + 1;
    auto bricks = std::make_unique<Bricks>();
    bricks->nBrick = nBrick;
    bricks->sdf.assign(std::size_t(np) * std::size_t(np) * std::size_t(np), 0.0);
    const double micro = (node.box.max.x - node.box.min.x) / double(nBrick);
    bool allOutside = true;
    // 微体素角顶点(式 4-28:p = LeafVertex_min + (nx,ny,nz) * VoxelSize/N)。
    for (int nz = 0; nz <= nBrick; ++nz)
        for (int ny = 0; ny <= nBrick; ++ny)
            for (int nx = 0; nx <= nBrick; ++nx) {
                const Vec3 p = node.box.min +
                    Vec3(double(nx) * micro, double(ny) * micro, double(nz) * micro);
                // 与 marchingCubes 一致:索引 ((nx*np + ny)*np + nz),首维是 x。
                const double v = refineSdfOver(p, ids);
                bricks->sdf[(std::size_t(nx) * np + ny) * np + nz] = v;
                if (v <= 0.0) allOutside = false;
            }

    // 算法 4-4 步14-15:全部微体素 > 0 → 标 Empty,删除该叶子的表面贡献(不挂 bricks)。
    if (allOutside) {
        node.bricks.reset();
        node.bitState = 0;  // 转 Empty;collectSurface 据此跳过
        node.surfDirty = true;  // 表面贡献消失,增量重建时重提取(结果为空)
        return;
    }
    node.bricks = std::move(bricks);
    node.surfDirty = true;  // 挂上 Bricks → 表面细化,增量重建时按 Bricks 重提取
}

void OctreeStock::clearSubdivision() {
    if (!root_) return;
    std::function<void(OctreeNode&)> rec = [&](OctreeNode& n) {
        if (n.isLeaf) {
            bool changed = false;
            if (n.bricks) {
                n.bricks.reset();
                changed = true;  // 丢弃高模 Bricks → 表面回到粗模
            }
            const uint8_t bs = [&] {
                uint8_t b = 0;
                for (int i = 0; i < 8; ++i)
                    if (n.sdf[i] < 0.0) b |= uint8_t(1u << i);
                return b;
            }();
            if (bs != n.bitState) {
                n.bitState = bs;
                changed = true;
            }
            // 播放中 bricks 恒为空、bitState 已正确 → changed=false,叶子保持干净缓存,
            // 增量重建才不会退化成每帧全量 MC(这是 #2 生效的关键)。
            if (changed) n.surfDirty = true;
            return;
        }
        for (int i = 0; i < 8; ++i)
            if (n.child[i]) rec(*n.child[i]);
    };
    rec(*root_);
}

TriMesh OctreeStock::reconstructSurface() const {
    TriMesh out;
    if (root_) {
        // P4:GPU 批量 MC 优先(局部后端,无 GL / 失败自动回退 CPU 逐叶子 MC)。
        if (reconstructSurfaceGpu(out)) return out;
        // 粗估容量:粗模每叶子约 1 三角形(3 顶点);Bricks 高模会超额,由 vector 自增长兜底。
        // reserve 免去全量重建时 ~17 次几何翻倍的整段 memcpy。
        out.vertices.reserve(leafCount_ * 3);
        out.triangles.reserve(leafCount_);
        collectSurface(*root_, out);
    }
    return out;
}

bool OctreeStock::reconstructSurfaceGpu(TriMesh& out) const {
    gpu::McComputeBackend mc;
    if (!mc.available()) return false;  // 快速回退,不收集描述符

    // 收集全部 Face/Bricks 叶子,展平成一批规则网格(与 appendLeafSurface 的
    // 网格序/角点序逐位一致,保证 cubeIndex → 三角拓扑与 CPU 相同)。
    std::vector<float> sdfFlat;   // 着色器交点插值用(float,~1e-6 差异)
    std::vector<double> sdfDbl;   // host 分类 cubeIndex 用(double,与 CPU 增量重建逐位一致)
    std::vector<gpu::McVoxelDesc> descs;

    auto gather = [&](const auto& self, const OctreeNode& n) -> void {
        if (n.isLeaf) {
            const double cell = n.box.max.x - n.box.min.x;
            if (n.bricks && n.bricks->nBrick >= 2) {
                const int nb = n.bricks->nBrick;
                const int np = nb + 1;
                const int32_t base = int32_t(sdfFlat.size());
                for (double v : n.bricks->sdf) {
                    sdfFlat.push_back(float(v));
                    sdfDbl.push_back(v);
                }
                const double micro = cell / double(nb);
                for (int i = 0; i < nb; ++i)
                    for (int j = 0; j < nb; ++j)
                        for (int k = 0; k < nb; ++k) {
                            gpu::McVoxelDesc d;
                            d.sdfBase = base + (i * np + j) * np + k;
                            d.np = np;
                            d.ox = float(n.box.min.x + double(i) * micro);
                            d.oy = float(n.box.min.y + double(j) * micro);
                            d.oz = float(n.box.min.z + double(k) * micro);
                            d.cell = float(micro);
                            descs.push_back(d);
                        }
            } else if (n.leafState() == LeafState::Face) {
                // 2×2×2:网格序 s[x*4 + y*2 + z] = node.sdf[x | (y<<1) | (z<<2)]。
                const int32_t base = int32_t(sdfFlat.size());
                for (int x = 0; x < 2; ++x)
                    for (int y = 0; y < 2; ++y)
                        for (int z = 0; z < 2; ++z) {
                            const double v = n.sdf[x | (y << 1) | (z << 2)];
                            sdfFlat.push_back(float(v));
                            sdfDbl.push_back(v);
                        }
                gpu::McVoxelDesc d;
                d.sdfBase = base;
                d.np = 2;
                d.ox = float(n.box.min.x);
                d.oy = float(n.box.min.y);
                d.oz = float(n.box.min.z);
                d.cell = float(cell);
                descs.push_back(d);
            }
            return;
        }
        for (int i = 0; i < 8; ++i)
            if (n.child[i]) self(self, *n.child[i]);
    };
    gather(gather, *root_);

    if (descs.empty()) return true;  // 无表面叶子 → 空网格(无需 GPU,与 CPU 一致)

    const bool ok = mc.extract(out, sdfFlat, sdfDbl, descs, 0.0);
    return ok;
}

std::shared_ptr<const TriMesh> OctreeStock::reconstructSurfaceIncremental() {
    TriMesh out;
    if (root_) {
        if (surfaceCache_) {
            out.vertices.reserve(surfaceCache_->vertices.size());
            out.triangles.reserve(surfaceCache_->triangles.size());
        }
        collectSurfaceCached(*root_, out);
    }
    // 用 move 更新缓存(旧缓存 shared_ptr 若仍被 GUI 快照持有,引用计数自会维持其存活)。
    surfaceCache_ = std::make_shared<const TriMesh>(std::move(out));
    return surfaceCache_;
}

void OctreeStock::appendLeafSurface(const OctreeNode& node, TriMesh& out) const {
    const double cell = node.box.max.x - node.box.min.x;
    if (node.bricks && node.bricks->nBrick >= 2) {
        marchingCubesAppend(out, node.bricks->sdf.data(), node.bricks->nBrick, node.box.min,
                            cell / double(node.bricks->nBrick), 0.0);
    } else if (node.leafState() == LeafState::Face) {
        // marchingCubes 的 8 个角点按网格索引 s[x*4 + y*2 + z] 读取,
        // 网格点 (x,y,z) 世界坐标 = box.min + cell*(x,y,z)。
        // 该点恰是 Aabb 角点 (bit0=x,bit1=y,bit2=z),即 node.sdf[x | (y<<1) | (z<<2)]。
        // 用栈上数组替代 std::vector(8),免去粗模 Face 叶子每片一次堆分配。
        double s[8];
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z)
                    s[x * 4 + y * 2 + z] = node.sdf[x | (y << 1) | (z << 2)];
        marchingCubesAppend(out, s, 1, node.box.min, cell, 0.0);
    }
}

void OctreeStock::collectSurface(const OctreeNode& node, TriMesh& out) const {
    if (node.isLeaf) {
        appendLeafSurface(node, out);
        return;
    }
    for (int i = 0; i < 8; ++i)
        if (node.child[i]) collectSurface(*node.child[i], out);
}

void OctreeStock::collectSurfaceCached(OctreeNode& node, TriMesh& out) {
    if (node.isLeaf) {
        const uint32_t vb = uint32_t(out.vertices.size());
        if (node.surfDirty) {
            // 脏叶子:重提取,并登记新缓存区间。
            appendLeafSurface(node, out);
            node.surfBegin = vb;
            node.surfCount = uint32_t(out.vertices.size()) - vb;
            node.surfDirty = false;
        } else {
            // 干净叶子:从上一帧缓存复制顶点区间,并把三角形顶点索引整体平移 (vb - surfBegin)
            // 到新快照位置(MC 每三角形 3 顶点,故三角形区间 = 顶点区间 / 3)。
            const uint32_t v0 = node.surfBegin;
            const uint32_t vc = node.surfCount;
            const int64_t delta = int64_t(vb) - int64_t(v0);
            const TriMesh& cache = *surfaceCache_;
            for (uint32_t i = 0; i < vc; ++i)
                out.vertices.push_back(cache.vertices[v0 + i]);
            const uint32_t tc = vc / 3;
            const uint32_t t0 = v0 / 3;
            for (uint32_t i = 0; i < tc; ++i) {
                const std::array<uint32_t, 3>& t = cache.triangles[t0 + i];
                out.triangles.push_back({uint32_t(int64_t(t[0]) + delta),
                                         uint32_t(int64_t(t[1]) + delta),
                                         uint32_t(int64_t(t[2]) + delta)});
            }
            node.surfBegin = vb;  // 更新到新快照位置;surfCount 不变
        }
        return;
    }
    for (int i = 0; i < 8; ++i)
        if (node.child[i]) collectSurfaceCached(*node.child[i], out);
}

const OctreeNode* OctreeStock::locateLeaf(const Vec3& p) const {
    if (!root_) return nullptr;
    const OctreeNode* n = root_.get();
    while (n && !n->isLeaf) {
        const Vec3 c = n->box.center();
        const int idx = (p.x >= c.x ? 1 : 0) | (p.y >= c.y ? 2 : 0) |
                        (p.z >= c.z ? 4 : 0);
        n = n->child[idx].get();
    }
    return n;
}

double OctreeStock::sampleSdf(const Vec3& p) const {
    if (!root_ || !bounds_.contains(p))
        return std::numeric_limits<double>::infinity();  // 越界视为外部(空)
    const OctreeNode* leaf = locateLeaf(p);
    if (!leaf) return std::numeric_limits<double>::infinity();

    const Vec3 mn = leaf->box.min;
    const Vec3 mx = leaf->box.max;
    const double sx = mx.x - mn.x, sy = mx.y - mn.y, sz = mx.z - mn.z;
    double tx = 0.0, ty = 0.0, tz = 0.0;
    if (sx > 0.0) tx = (p.x - mn.x) / sx;
    if (sy > 0.0) ty = (p.y - mn.y) / sy;
    if (sz > 0.0) tz = (p.z - mn.z) / sz;
    tx = std::clamp(tx, 0.0, 1.0);
    ty = std::clamp(ty, 0.0, 1.0);
    tz = std::clamp(tz, 0.0, 1.0);

    auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
    const double c00 = lerp(leaf->sdf[0], leaf->sdf[1], tx);
    const double c01 = lerp(leaf->sdf[2], leaf->sdf[3], tx);
    const double c10 = lerp(leaf->sdf[4], leaf->sdf[5], tx);
    const double c11 = lerp(leaf->sdf[6], leaf->sdf[7], tx);
    const double c0 = lerp(c00, c01, ty);
    const double c1 = lerp(c10, c11, ty);
    return lerp(c0, c1, tz);
}

} // namespace camx::sim
