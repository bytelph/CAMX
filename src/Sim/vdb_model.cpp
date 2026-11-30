#include "Sim/vdb_model.h"

#include "Sim/vdb_sweep.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <openvdb/tools/Interpolation.h>
#include <openvdb/tools/MeshToVolume.h>
#include <openvdb/tools/VolumeToMesh.h>

namespace camx::sim {

namespace {
// 扫掠属性网格背景值:{-1,-1,-1} 表示"无扫掠属性"(与 SweptCut 的 -1 缺省一致)。
inline openvdb::Vec3i sweptAttrBackground() { return openvdb::Vec3i(-1, -1, -1); }
} // namespace

VdbStockModel::VdbStockModel() = default;
VdbStockModel::~VdbStockModel() = default;

void VdbStockModel::initialize(const TriMesh& mesh, double voxelSize, double halfWidth) {
    grid_.reset();
    sweptGrid_.reset();
    staticGrid_.reset();
    cuts_.clear();

    stockMesh_ = mesh;
    voxelSize_ = voxelSize > 0.0 ? voxelSize : 0.5;
    staticVoxelSize_ = 0.0;
    bounds_ = mesh.boundingBox();
    wide_ = halfWidth * voxelSize_;

    const Vec3 ext = bounds_.extent();
    const double maxExtent = std::max({ext.x, ext.y, ext.z});
    maxDepth_ = (maxExtent > 0.0 && voxelSize_ > 0.0)
                    ? int(std::lround(std::log2(maxExtent / voxelSize_)))
                    : 0;

    if (mesh.vertices.empty() || mesh.triangles.empty()) return;

    buildStockGrid(halfWidth);
    buildSweptGrid();
}

void VdbStockModel::initialize(const TriMesh& mesh, int maxDepth, double halfWidth) {
    grid_.reset();
    sweptGrid_.reset();
    staticGrid_.reset();
    cuts_.clear();

    stockMesh_ = mesh;
    bounds_ = mesh.boundingBox();
    maxDepth_ = std::max(1, maxDepth);

    const Vec3 ext = bounds_.extent();
    const double maxExtent = std::max({ext.x, ext.y, ext.z});
    if (maxExtent <= 0.0) return;
    voxelSize_ = maxExtent / std::ldexp(1.0, maxDepth_);  // 式 4-24
    staticVoxelSize_ = 0.0;
    wide_ = halfWidth * voxelSize_;

    if (mesh.vertices.empty() || mesh.triangles.empty()) return;

    buildStockGrid(halfWidth);
    buildSweptGrid();
}

void VdbStockModel::buildStockGrid(double halfWidth) {
    grid_.reset();
    if (stockMesh_.vertices.empty() || stockMesh_.triangles.empty()) return;

    std::vector<openvdb::Vec3s> points;
    points.reserve(stockMesh_.vertices.size());
    for (const Vec3& v : stockMesh_.vertices)
        points.emplace_back(float(v.x), float(v.y), float(v.z));

    std::vector<openvdb::Vec3I> triangles;
    triangles.reserve(stockMesh_.triangles.size());
    for (const auto& t : stockMesh_.triangles)
        triangles.emplace_back(openvdb::Vec3I(int(t[0]), int(t[1]), int(t[2])));

    // 对齐八叉树角顶点:indexToWorld = bounds.min + index * voxelSize
    // (meshToLevelSet 把 points 当作世界坐标,经 transform.worldToIndex 体素化)。
    openvdb::math::Transform::Ptr xform =
        openvdb::math::Transform::createLinearTransform(voxelSize_);
    xform->postTranslate(openvdb::Vec3d(bounds_.min.x, bounds_.min.y, bounds_.min.z));

    grid_ = openvdb::tools::meshToLevelSet<openvdb::DoubleGrid>(
        *xform, points, triangles, std::vector<openvdb::Vec4I>{}, float(halfWidth));
}

void VdbStockModel::buildSweptGrid() {
    sweptGrid_.reset();
    if (!grid_) return;
    sweptGrid_ = openvdb::Vec3IGrid::create(sweptAttrBackground());
    sweptGrid_->setTransform(grid_->transform().copy());
}

void VdbStockModel::subtractSweptTool(const SweptCut& cut, double stepSize,
                                      bool slerpDirections) {
    if (!grid_ || cut.tool.diameter <= 0.0) return;

    stepSize_ = stepSize;
    slerpDirections_ = slerpDirections;
    cuts_.push_back(cut);
    const openvdb::Vec3i attr(cut.toolId, cut.insIdLast, cut.insIdEnd);

    // 扫掠体 VDB 距离场(与工件同体素大小、同角顶点对齐,式 4-24/4-25)。
    VdbSweptVolume sv;
    sv.build(cut.tool, cut.from, cut.to, bounds_, maxDepth_, stepSize,
             /*narrowBandVoxels*/ 3.0, slerpDirections);
    if (sv.empty()) return;

    auto stockAcc = grid_->getAccessor();
    auto sweptAcc = sweptGrid_->getAccessor();
    const auto& svTree = sv.grid().tree();
    const auto& svXform = sv.grid().transform();

    // 遍历扫掠体所有活跃体素(密集覆盖 SVboundBox,深层内部为负),映射到工件同角顶点。
    for (auto leaf = svTree.cbeginLeaf(); leaf; ++leaf) {
        for (auto it = leaf->cbeginValueOn(); it; ++it) {
            const openvdb::Vec3d world = svXform.indexToWorld(it.getCoord());
            const openvdb::Coord sc =
                openvdb::Coord::round(grid_->transform().worldToIndex(world));
            const double sdfOld = stockAcc.getValue(sc);  // 不活跃 → 背景(内部负/外部正)
            const double sdfNew = std::max(-it.getValue(), sdfOld);  // 式 4-26
            if (sdfNew > sdfOld + 1e-9) {  // 有材料被切除
                stockAcc.setValueOn(sc, sdfNew);
                sweptAcc.setValueOn(sc, attr);
            }
        }
    }
}

int VdbStockModel::findCut(int toolId, int insIdLast, int insIdEnd) const {
    for (std::size_t i = 0; i < cuts_.size(); ++i) {
        if (cuts_[i].toolId == toolId && cuts_[i].insIdLast == insIdLast &&
            cuts_[i].insIdEnd == insIdEnd)
            return int(i);
    }
    return -1;
}

void VdbStockModel::staticSubdivide(double staticVoxelSize) {
    staticGrid_.reset();
    staticVoxelSize_ = 0.0;
    if (!grid_ || stockMesh_.vertices.empty() || staticVoxelSize <= 0.0) return;
    staticVoxelSize_ = staticVoxelSize;
    if (staticVoxelSize_ >= voxelSize_) staticVoxelSize_ = voxelSize_;

    // 1) 构建 StaticStockGrid:高精度毛坯表面窄带距离场(对齐 bounds.min)。
    std::vector<openvdb::Vec3s> points;
    points.reserve(stockMesh_.vertices.size());
    for (const Vec3& v : stockMesh_.vertices)
        points.emplace_back(float(v.x), float(v.y), float(v.z));
    std::vector<openvdb::Vec3I> triangles;
    triangles.reserve(stockMesh_.triangles.size());
    for (const auto& t : stockMesh_.triangles)
        triangles.emplace_back(openvdb::Vec3I(int(t[0]), int(t[1]), int(t[2])));

    openvdb::math::Transform::Ptr sxform =
        openvdb::math::Transform::createLinearTransform(staticVoxelSize_);
    sxform->postTranslate(openvdb::Vec3d(bounds_.min.x, bounds_.min.y, bounds_.min.z));
    openvdb::DoubleGrid::Ptr staticGrid =
        openvdb::tools::meshToLevelSet<openvdb::DoubleGrid>(
            *sxform, points, triangles, std::vector<openvdb::Vec4I>{}, /*halfWidth*/ 3.0f);

    // 2) 结果网格:背景 = 外部正值(空气),逐微体素写入重算 SDF。
    openvdb::DoubleGrid::Ptr result =
        openvdb::DoubleGrid::create(staticGrid->background());
    result->setTransform(staticGrid->transform().copy());
    auto resultAcc = result->getAccessor();

    // 3) 遍历毛坯包围盒内的高精度体素(静态网格索引域),逐点重算
    //    SDF_micro = max(毛坯SDF, max_i(-SV_SDF_i))(式 4-26)。
    const openvdb::Vec3d minIp =
        staticGrid->transform().worldToIndex(openvdb::Vec3d(bounds_.min.x, bounds_.min.y, bounds_.min.z));
    const openvdb::Vec3d maxIp =
        staticGrid->transform().worldToIndex(openvdb::Vec3d(bounds_.max.x, bounds_.max.y, bounds_.max.z));
    const openvdb::Coord mn = openvdb::Coord::floor(minIp);
    const openvdb::Coord mx = openvdb::Coord::ceil(maxIp);

    const openvdb::Vec3i bg = sweptAttrBackground();
    const auto& sweptTree = sweptGrid_->tree();
    const auto& stockTree = grid_->tree();
    const auto& stockXform = grid_->transform();

    for (int k = mn.z(); k <= mx.z(); ++k) {
        for (int j = mn.y(); j <= mx.y(); ++j) {
            for (int i = mn.x(); i <= mx.x(); ++i) {
                const openvdb::Coord mc(i, j, k);
                const openvdb::Vec3d world = staticGrid->transform().indexToWorld(mc);

                // 毛坯 SDF:高精度窄带(表面附近精确);深内部/外部为 flood-filled 背景符号。
                double d = staticGrid->tree().getValue(mc);

                // 微体素世界坐标 → 低精度 StockGrid 体素索引 StockVoxelIndex(floor)。
                const openvdb::Coord base =
                    openvdb::Coord::floor(stockXform.worldToIndex(world));

                // 3×3×3=27 邻域 swept 属性去重。
                std::vector<openvdb::Vec3i> attrs;
                for (int dz = -1; dz <= 1; ++dz) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dx = -1; dx <= 1; ++dx) {
                            const openvdb::Vec3i a = sweptTree.getValue(
                                openvdb::Coord(base.x() + dx, base.y() + dy, base.z() + dz));
                            if (a == bg) continue;
                            if (std::find(attrs.begin(), attrs.end(), a) == attrs.end())
                                attrs.push_back(a);
                        }
                    }
                }

                // 式 4-26:对每个去重后的扫掠体重算精确 SDF 并取 max。
                for (const openvdb::Vec3i& a : attrs) {
                    const int ci = findCut(a[0], a[1], a[2]);
                    if (ci < 0) continue;
                    const Vec3 wp(world.x(), world.y(), world.z());
                    const double sv = sweptToolSdf(cuts_[ci].tool, cuts_[ci].from,
                                                   cuts_[ci].to, stepSize_, wp,
                                                   slerpDirections_);
                    if (-sv > d) d = -sv;
                }

                // 仅写入与毛坯有差异的微体素,压缩纯空气/纯材料背景。
                if (d > 1e-9 || d < -1e-9) resultAcc.setValueOn(mc, d);
                // (d≈0 的边界由静态网格窄带主动保留;此处跳过避免刷掉精确表面值)
            }
        }
    }

    staticGrid_ = std::move(result);
}

double VdbStockModel::sampleSdf(const Vec3& p) const {
    if (!grid_) return std::numeric_limits<double>::infinity();
    const openvdb::Vec3d wp(p.x, p.y, p.z);
    if (staticGrid_)
        return openvdb::tools::BoxSampler::sample(staticGrid_->tree(),
                                                  staticGrid_->transform().worldToIndex(wp));
    return openvdb::tools::BoxSampler::sample(grid_->tree(),
                                              grid_->transform().worldToIndex(wp));
}

double VdbStockModel::sampleStaticSdf(const Vec3& p) const {
    if (!staticGrid_) return std::numeric_limits<double>::infinity();
    const openvdb::Vec3d wp(p.x, p.y, p.z);
    return openvdb::tools::BoxSampler::sample(staticGrid_->tree(),
                                              staticGrid_->transform().worldToIndex(wp));
}

TriMesh VdbStockModel::vdbToTriMesh(const openvdb::DoubleGrid& g) {
    TriMesh out;
    std::vector<openvdb::Vec3s> pts;
    std::vector<openvdb::Vec3I> tris;
    std::vector<openvdb::Vec4I> quads;
    openvdb::tools::volumeToMesh(g, pts, tris, quads, 0.0, 0.0, true);

    out.vertices.reserve(pts.size());
    for (const openvdb::Vec3s& p : pts)
        out.vertices.push_back({double(p.x()), double(p.y()), double(p.z())});
    for (const openvdb::Vec3I& t : tris)
        out.triangles.push_back({uint32_t(t[0]), uint32_t(t[1]), uint32_t(t[2])});
    for (const openvdb::Vec4I& q : quads) {
        out.triangles.push_back({uint32_t(q[0]), uint32_t(q[1]), uint32_t(q[2])});
        out.triangles.push_back({uint32_t(q[0]), uint32_t(q[2]), uint32_t(q[3])});
    }
    return out;
}

TriMesh VdbStockModel::reconstructSurface() const {
    if (staticGrid_) return vdbToTriMesh(*staticGrid_);
    if (grid_) return vdbToTriMesh(*grid_);
    return TriMesh{};
}

} // namespace camx::sim
