#pragma once

// 基于自适应八叉树 + 有向距离场(SDF)的工件模型 —— 论文主路线 1:1 复现。
//   初始化(§3.3.2.1):
//     Z 轴 Dexel 判内外(式 3-7/3-8)→ 满细分八叉树 + 自底向上合并(Empty/Solid 及 Face 局部误差 K)
//     → 角顶点用 BVH 求精确点-三角距离(式 3-9~3-13 的 CPU 等价,替代 GPU 计算着色器)
//     → SDF = sign(Distance_temp) * Distance_map(式 3-14)。
//   布尔减(§4.3.2.1):式 4-26 SDF_new = max(-SDF_SV, SDF_old),SVboundBox 投影裁剪,
//     Empty/Solid/Face 重分类,表面自适应细分,记录扫掠属性 SweptAttribute。
//   静态细分(§4.3.2.1):Bricks 微体素(式 4-27/4-28)。
// Qt-free / 无 OCCT;扫掠体 SDF 在 CAMX_HAS_OPENVDB 时用 OpenVDB 网格采样(论文 §4.3.1)。
// 此头**不** #include OpenVDB——仅前向声明 VdbSweptVolume,完整类型收在 octree_stock.cpp,
// 避免把 openvdb 头拉进 GUI(Qt/OCCT 上下文)造成宏冲突。

#include "Sim/bvh.h"
#include "Sim/dexel.h"
#include "Sim/instruction.h"
#include "Sim/octree_node.h"
#include "Sim/static_subdivide.h"  // SweptCut
#include "Sim/tool_profile.h"

#include <cstddef>
#include <memory>
#include <vector>

namespace camx::sim {

class VdbSweptVolume;  // 前向声明(完整类型见 octree_stock.cpp / Sim/vdb_sweep.h)
namespace gpu { class SweptRefineBackend; }  // P2 GPU 布尔细化后端(完整类型见 Sim/gpu/swept_refine.h)
namespace gpu { class SweptBuildBackend; }   // P5 GPU 建场后端(完整类型见 Sim/gpu/swept_build.h)

class OctreeStock {
public:
    // 析构/默认构造/移动在 octree_stock.cpp 定义(前向声明的 VdbSweptVolume 需要完整类型才能销毁)。
    OctreeStock();
    ~OctreeStock();
    OctreeStock(OctreeStock&&) noexcept;
    OctreeStock& operator=(OctreeStock&&) noexcept;
    OctreeStock(const OctreeStock&) = delete;
    OctreeStock& operator=(const OctreeStock&) = delete;

    // 从三角网格初始化:构建自适应八叉树,叶子 8 角顶点存精确 SDF(式 3-14)。
    // errorK:Face 局部误差合并阈值(<=0 关闭,仅 Empty/Solid 合并)。
    void initialize(const TriMesh& mesh, int maxDepth, double errorK = 0.0);

    // 查询任意点 SDF:定位包含点的叶子,三线性插值 8 角顶点;越界返回 +inf。
    double sampleSdf(const Vec3& p) const;

    // 布尔减(式 4-26):把刀具沿 from→to 的扫掠体从工件中切除。
    // slerpDirections:刀轴插值(false=LERP 式3-20 默认,true=SLERP)。
    void subtractSweptTool(const Tool& tool, const Posture& from, const Posture& to,
                           double stepSize, bool slerpDirections = false);
    // 布尔减(带扫掠属性):与上等价,并把 cut 的 {toolId, insIdLast, insIdEnd}
    // 写入 SweptAttributeArray(论文 4.3.2.1 的扫掠体铣削数据保存)。
    void subtractSweptTool(const SweptCut& cut, double stepSize, bool slerpDirections = false);

    // 静态细分(式 4-27/4-28):窄带叶子细分为 nBrick×nBrick×nBrick 微体素。
    void staticSubdivide(int nBrick);

    // 丢弃所有叶子的 Bricks(静态细分结果),并把 bitState 恢复为 8 角 SDF 推导值
    // (subdivideLeaf 会把「细分辨全外」的叶子 bitState 置 0,这里还原到粗 SDF 状态)。
    // 供 GUI「播放低模 / 停驻高模」:停驻时 staticSubdivide+高模重建,播放前清除以回到粗模。
    void clearSubdivision();

    // 重建表面(MC):Face/窄带叶子按 Bricks(若有)或 8 角顶点提取等值面。
    TriMesh reconstructSurface() const;

    // 增量重建表面(优化 #2 / dirty-leaf 集合):维护持久表面缓存 surfaceCache_,
    // 每次布尔只重提取「脏叶子」(SDF/位态变化、细分、合并),其余叶子直接复制缓存区间
    // 拼成新快照。返回内部缓存的 shared_ptr 快照(零拷贝移交,供 GUI 线程异步上传;
    // 旧快照被 GUI 持有时仍存活)。几何与 reconstructSurface() 一致(三角形顺序可能不同)。
    // 只在 worker 线程调用(八叉树由 worker 独占)。
    std::shared_ptr<const TriMesh> reconstructSurfaceIncremental();

    int maxDepth() const { return maxDepth_; }
    double voxelSize() const { return voxelSize_; }
    const Aabb& bounds() const { return bounds_; }
    std::size_t leafCount() const { return leafCount_; }

private:
    // 布尔路径结构细分:满细分到 maxDepth,把新生最细叶子收集到 toRefine(角点由后续并行 refineCorners 算)。
    void buildSubtreeStructure(OctreeNode& node, int depth, std::vector<OctreeNode*>& toRefine);
    void initCorners(OctreeNode& node);    // 初始化:sign(Dexel) * BVH 精确距离(式 3-14)
    // 用已算好的 8 角无向距离 + Dexel 符号写回 SDF(式 3-14)并重建 bitState;
    // initCorners(BVH 距离)与 GPU 路径(计算着色器距离)共用,保证写回语义一致。
    void applyCorners(OctreeNode& node, const double mag[8]);
    void refineCorners(OctreeNode& node);  // 布尔细化:max(毛坯SDF, max_i(-扫掠体SDF_i))
    bool tryMerge(OctreeNode& node, bool useRefine);
    bool errorMergeOk(const OctreeNode& node) const;  // Face 局部误差 K 合并判定
    bool insideByDexel(const Vec3& p) const;
    // 布尔细化 SDF(式 4-26):max(毛坯SDF, max_i(-SV_SDF_i))。对全部 cuts_ 做 1-Lipschitz
    // 空间剪枝(轴对齐预剪枝免 sqrt,见实现);深 Solid 叶子的角点仍需远距离切削段定值,
    // 故此处**不**用 sweptId 去重(那只对静态细分的窄带叶子成立,对布尔路径会欠采样)。
    double refineSdf(const Vec3& p, int32_t* sweptAttrIdx = nullptr) const;
    // 静态细分专用(论文 算法 4-4 步9-12):仅对 cutIds 子集(叶子 8 顶点 sweptId 去重)
    // 重算精确 SDF = max(毛坯SDF, max_i(-扫掠体SDF_i)),不回放全部 cuts,修掉 O(N²)。
    double refineSdfOver(const Vec3& p, const std::vector<int32_t>& cutIds) const;

    void applyCutStructure(OctreeNode& node, const Aabb& cb, int depth, int32_t sweptAttrId,
                           std::vector<OctreeNode*>& toRefine);
    // 布尔路径自底向上合并:合并出的新叶子 8 角直接从 8 子节点复制(父角 i = child[i].sdf[i]),
    // 不做 refineCorners 的 O(cuts) 重算,与 tryMerge(useRefine=true) 逐位一致。
    void mergeBoolean(OctreeNode& node);
    // 采样第 i 条切削段的扫掠体 SDF(内负外正):CAMX_HAS_OPENVDB 时走 VDB 三线性网格
    // (论文 §4.3.1),否则回退精确 sweptToolSdf。包围盒外返回 +inf(该处不受此扫掠体切除)。
    double sweptSdfAt(std::size_t i, const Vec3& p) const;
    // M3 并行静态细分:先串行收集窄带叶子,再对叶子列表 OpenMP 并行算 bricks。
    // 每片叶子只写自己的 node.bricks/bitState,refineSdfOver 仅读 cuts_/sweptVolumes_(只读 VDB
    // 采样线程安全),故并行结果与串行逐位一致。
    void collectSubdivLeaves(OctreeNode& node, std::vector<OctreeNode*>& out);
    void subdivideLeaf(OctreeNode& node, int nBrick);
    // 把单叶子的表面贡献(按 Bricks 或 8 角点)MC 追加到 out;Empty/Solid 无贡献。
    void appendLeafSurface(const OctreeNode& node, TriMesh& out) const;
    void collectSurface(const OctreeNode& node, TriMesh& out) const;
    // P4:GPU 批量 MC 全量重建——把全部 Face/Bricks 叶子展平成一批规则网格,交
    // gpu::McComputeBackend 一次性提取等值面(局部后端,本线程建 WGL 上下文、块末析构)。
    // 成功返回 true(out 已填);无 GPU / 失败返回 false(out 不变),调用方回退 collectSurface。
    bool reconstructSurfaceGpu(TriMesh& out) const;
    // 增量重建的递归:脏叶子重提取并登记新缓存区间,干净叶子从 surfaceCache_ 复制并
    // 平移三角形顶点索引到新快照位置(就地更新 node.surfBegin/surfCount/surfDirty)。
    void collectSurfaceCached(OctreeNode& node, TriMesh& out);
    const OctreeNode* locateLeaf(const Vec3& p) const;

    std::unique_ptr<OctreeNode> root_;
    int maxDepth_ = 0;
    double voxelSize_ = 0.0;
    double errorK_ = 0.0;
    Aabb bounds_{};        // 立方体根包围盒(边长=max 维度,体素对齐原点)
    Aabb materialBounds_{};  // 毛坯网格实际 AABB(未立方化,供 VDB 建场裁剪外伸刀杆)
    std::size_t leafCount_ = 0;

    std::unique_ptr<TriMesh> stockMesh_;        // 毛坯拷贝(自包含)。堆上稳定地址:BVH 持指向它的裸指针,
                                                // 而 OctreeStock 会被跨线程移动(std::move),值成员会被搬移
                                                // 导致悬垂;unique_ptr 移动只转移所有权、对象地址不变。
    std::unique_ptr<TriangleBvh> stockBvh_;    // 毛坯 BVH
    DexelGrid dexel_;                          // 初始化阶段的内外符号网格(式 3-7/3-8)
    std::vector<SweptCut> cuts_;               // 已应用切削段(供布尔细化/静态细分重算)
    std::vector<SweptAttribute> sweptAttributes_;  // 扫掠属性数组(论文 SweptAttributeArray;与 cuts_ 平行)
    std::vector<Aabb> cutBounds_;              // 与 cuts_ 平行:每条切削段的扫掠体包围盒(供 refineSdf 空间剪枝)
#ifdef CAMX_HAS_OPENVDB
    std::vector<std::unique_ptr<VdbSweptVolume>> sweptVolumes_;  // 与 cuts_ 平行:每条切削段的 VDB 扫掠体距离场
    // P2 GPU 布尔细化后端:worker 线程惰性创建,持久持有全部扫掠体密集距离场。
    // 跨线程 std::move 前为 nullptr(惰性),move 后首次布尔在 worker 线程创建 GL 上下文。
    std::unique_ptr<gpu::SweptRefineBackend> gpuRefine_;
    // P5 GPU 建场后端:worker 线程惰性创建,持久复用(避免每段切削重建 WGL 上下文)。
    // 与 gpuRefine_ 各自持有独立 GL 上下文;使用时各自 wglMakeCurrent 重新绑定。
    std::unique_ptr<gpu::SweptBuildBackend> gpuBuild_;
#endif
    double stepSize_ = 0.5;                    // 扫掠体离散步长(与 cuts_ 配套)
    bool slerpDirections_ = false;             // 刀轴插值选项(LERP 默认 / SLERP),随每次布尔写入

    // 持久表面缓存(优化 #2):上一帧完整表面。叶子节点记录各自占用的顶点区间(见 OctreeNode)。
    // shared_ptr 使旧快照在被 GUI 持有时仍存活;worker 独占写,reconstructSurfaceIncremental 替换。
    std::shared_ptr<const TriMesh> surfaceCache_;
};

} // namespace camx::sim
