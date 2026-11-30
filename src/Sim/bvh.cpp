#include "Sim/bvh.h"

#include "Sim/distance_field.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

constexpr int kLeafSize = 8;   // 叶节点最多三角数
constexpr int kMaxDepth = 64;  // 递归深度上限(防退化)

// 点到 AABB 的距离(点在盒内为 0),是盒内任意三角距离的精确下界
double distanceToAabb(const Aabb& b, const Vec3& p) {
    const double dx = std::max(0.0, std::max(b.min.x - p.x, p.x - b.max.x));
    const double dy = std::max(0.0, std::max(b.min.y - p.y, p.y - b.max.y));
    const double dz = std::max(0.0, std::max(b.min.z - p.z, p.z - b.max.z));
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void growPoint(Aabb& b, const Vec3& p) {
    b.min.x = std::min(b.min.x, p.x);
    b.min.y = std::min(b.min.y, p.y);
    b.min.z = std::min(b.min.z, p.z);
    b.max.x = std::max(b.max.x, p.x);
    b.max.y = std::max(b.max.y, p.y);
    b.max.z = std::max(b.max.z, p.z);
}

void growAabb(Aabb& b, const Aabb& o) {
    b.min.x = std::min(b.min.x, o.min.x);
    b.min.y = std::min(b.min.y, o.min.y);
    b.min.z = std::min(b.min.z, o.min.z);
    b.max.x = std::max(b.max.x, o.max.x);
    b.max.y = std::max(b.max.y, o.max.y);
    b.max.z = std::max(b.max.z, o.max.z);
}

Aabb triAabb(const TriMesh& m, const std::array<uint32_t, 3>& t) {
    Aabb b;
    b.min = b.max = m.vertices[t[0]];
    growPoint(b, m.vertices[t[1]]);
    growPoint(b, m.vertices[t[2]]);
    return b;
}

// 保守射线-AABB 相交(slab 法):仅当射线确定不可能命中盒内任何点时返回 false。
// 命中点必落在三角形所在 AABB 内,故不会误剪掉真正被射线命中的三角形(无假负)。
bool rayIntersectsAabb(const Aabb& b, const Vec3& o, const Vec3& d) {
    double tmin = 0.0, tmax = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; ++axis) {
        const double oa = o[axis];
        const double da = d[axis];
        if (std::fabs(da) < 1e-12) {
            if (oa < b.min[axis] || oa > b.max[axis]) return false;
            continue;
        }
        double t1 = (b.min[axis] - oa) / da;
        double t2 = (b.max[axis] - oa) / da;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) return false;
    }
    return tmax >= 0.0;
}

} // namespace

TriangleBvh::TriangleBvh(const TriMesh& mesh) : mesh_(&mesh) {
    // 与 pointInsideMesh 相同的通用方向,保持奇偶性语义一致
    rayDir_ = Vec3(1.0, 0.37413, 0.61258).normalized();

    const std::size_t n = mesh.triangles.size();
    if (n == 0) return;
    centroid_.reserve(n);
    for (const auto& t : mesh.triangles)
        centroid_.push_back(
            (mesh.vertices[t[0]] + mesh.vertices[t[1]] + mesh.vertices[t[2]]) /
            3.0);
    triIdx_.resize(n);
    for (std::size_t i = 0; i < n; ++i) triIdx_[i] = uint32_t(i);
    nodes_.reserve(2 * n);
    build(0, int(n), 0);
}

int TriangleBvh::build(int begin, int end, int depth) {
    // 本节点内所有三角的 AABB(用于剪枝)与质心 AABB(用于选择分割轴)
    Aabb box{}, cbox{};
    bool first = true;
    for (int i = begin; i < end; ++i) {
        const auto& tri = mesh_->triangles[triIdx_[i]];
        const Aabb tb = triAabb(*mesh_, tri);
        const Vec3 c = centroid_[triIdx_[i]];
        if (first) {
            box = tb;
            cbox.min = cbox.max = c;
            first = false;
        } else {
            growAabb(box, tb);
            growPoint(cbox, c);
        }
    }

    const int nodeIdx = int(nodes_.size());
    nodes_.push_back(Node{});
    nodes_[nodeIdx].box = box;

    const int count = end - begin;
    if (count <= kLeafSize || depth >= kMaxDepth) {
        nodes_[nodeIdx].triStart = uint32_t(begin);
        nodes_[nodeIdx].triCount = uint32_t(count);
        return nodeIdx;
    }

    // 沿质心 AABB 最长轴做中分
    const Vec3 e = cbox.extent();
    int axis = 0;
    if (e[1] > e[0]) axis = 1;
    if (e[2] > e[axis]) axis = 2;
    std::sort(triIdx_.begin() + begin, triIdx_.begin() + end,
              [&](uint32_t a, uint32_t b) {
                  return centroid_[a][axis] < centroid_[b][axis];
              });

    const int mid = (begin + end) / 2;
    const int l = build(begin, mid, depth + 1);
    const int r = build(mid, end, depth + 1);
    nodes_[nodeIdx].left = l;
    nodes_[nodeIdx].right = r;
    return nodeIdx;
}

double TriangleBvh::nearestDistance(const Vec3& p) const {
    if (nodes_.empty()) return std::numeric_limits<double>::infinity();
    return nearestRecursive(0, p, std::numeric_limits<double>::infinity());
}

double TriangleBvh::nearestRecursive(int nodeIdx, const Vec3& p,
                                     double best) const {
    const Node& n = nodes_[nodeIdx];
    if (distanceToAabb(n.box, p) >= best) return best;  // 精确下界剪枝
    if (n.left < 0) {
        for (uint32_t t = n.triStart; t < n.triStart + n.triCount; ++t) {
            const auto& tri = mesh_->triangles[triIdx_[t]];
            const double d = pointTriangleDistance(p, mesh_->vertices[tri[0]],
                                                   mesh_->vertices[tri[1]],
                                                   mesh_->vertices[tri[2]]);
            if (d < best) best = d;
        }
        return best;
    }
    // 先访问更近的子节点,尽快收紧 best
    const double dl = distanceToAabb(nodes_[n.left].box, p);
    const double dr = distanceToAabb(nodes_[n.right].box, p);
    if (dl < dr) {
        best = nearestRecursive(n.left, p, best);
        best = nearestRecursive(n.right, p, best);
    } else {
        best = nearestRecursive(n.right, p, best);
        best = nearestRecursive(n.left, p, best);
    }
    return best;
}

bool TriangleBvh::isInside(const Vec3& p) const {
    if (nodes_.empty()) return false;
    return (rayCountRecursive(0, p, rayDir_) & 1) != 0;
}

int TriangleBvh::rayCountRecursive(int nodeIdx, const Vec3& o,
                                   const Vec3& d) const {
    const Node& n = nodes_[nodeIdx];
    if (!rayIntersectsAabb(n.box, o, d)) return 0;
    if (n.left < 0) {
        int hits = 0;
        for (uint32_t t = n.triStart; t < n.triStart + n.triCount; ++t) {
            const auto& tri = mesh_->triangles[triIdx_[t]];
            double tt = 0.0;
            if (rayTriangleIntersect(o, d, mesh_->vertices[tri[0]],
                                     mesh_->vertices[tri[1]],
                                     mesh_->vertices[tri[2]], &tt))
                ++hits;
        }
        return hits;
    }
    return rayCountRecursive(n.left, o, d) + rayCountRecursive(n.right, o, d);
}

double TriangleBvh::signedDistance(const Vec3& p) const {
    const double d = nearestDistance(p);
    if (d == std::numeric_limits<double>::infinity()) return d;
    return isInside(p) ? -d : d;
}

} // namespace camx::sim
