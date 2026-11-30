#include "Sim/tri_dexel.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace camx::sim {

namespace {

// Dir → 深度轴 + 两个网格轴(循环约定:Z→(X,Y)、X→(Y,Z)、Y→(X,Z))。
void gridAxes(Dir d, int& depthAxis, int& axisA, int& axisB) {
    switch (d) {
        case Dir::Z: depthAxis = 2; axisA = 0; axisB = 1; break;
        case Dir::X: depthAxis = 0; axisA = 1; axisB = 2; break;
        case Dir::Y: depthAxis = 1; axisA = 0; axisB = 2; break;
    }
}

// 二维叉积(有向面积):(ax,ay) × (bx,by)。
double cross2(double ax, double ay, double bx, double by) {
    return ax * by - ay * bx;
}

// 点 p 是否在三角形 (v1,v2,v3) 投影到 (axisA,axisB) 平面内的三角形中(式 3-2~3-4)。
// 三个叉积符号一致(含 0,即点在边界上)视为在内部。
bool pointInTriangle2D(const Vec3& p, const Vec3& v1, const Vec3& v2, const Vec3& v3,
                       int axisA, int axisB) {
    const double v12a = v2[axisA] - v1[axisA], v12b = v2[axisB] - v1[axisB];
    const double v23a = v3[axisA] - v2[axisA], v23b = v3[axisB] - v2[axisB];
    const double v31a = v1[axisA] - v3[axisA], v31b = v1[axisB] - v3[axisB];

    const double p1a = p[axisA] - v1[axisA], p1b = p[axisB] - v1[axisB];
    const double p2a = p[axisA] - v2[axisA], p2b = p[axisB] - v2[axisB];
    const double p3a = p[axisA] - v3[axisA], p3b = p[axisB] - v3[axisB];

    const double c1 = cross2(v12a, v12b, p1a, p1b);
    const double c2 = cross2(v23a, v23b, p2a, p2b);
    const double c3 = cross2(v31a, v31b, p3a, p3b);

    const bool pos = (c1 >= 0.0) && (c2 >= 0.0) && (c3 >= 0.0);
    const bool neg = (c1 <= 0.0) && (c2 <= 0.0) && (c3 <= 0.0);
    return pos || neg;
}

// 射线(起点 p,沿 depthAxis 正方向)与三角形平面交点深度(式 3-5/3-6 泛化):
//   depth = p[depthAxis] - n·(p - v1) / n[depthAxis]
// 对 n 齐次(与法向量是否归一化无关),且与面片绕向无关。
double rayDepth(const Vec3& p, const Vec3& v1, const Vec3& n, int depthAxis) {
    const double nd = n[depthAxis];
    const double dot = n.x * (p.x - v1.x) + n.y * (p.y - v1.y) + n.z * (p.z - v1.z);
    return p[depthAxis] - dot / nd;
}

// 构建单个方向的 Dexel 数组。
DexelArray buildArray(const TriMesh& mesh, const Aabb& box, double dexelLength,
                      int N, Dir dir) {
    DexelArray arr;
    arr.dir = dir;
    arr.N = N;
    arr.unitLength = dexelLength / double(N);
    arr.origin = box.min;
    arr.heads.assign(std::size_t(N) * std::size_t(N), nullptr);

    int depthAxis = 0, axisA = 0, axisB = 0;
    gridAxes(dir, depthAxis, axisA, axisB);

    const double ul = arr.unitLength;
    // 共享边/顶点被相邻三角形重复计数时,同一交点会重复出现,去重用容差。
    const double dedup = 1e-9 * dexelLength * 16.0;

    // 二维交点深度缓存 ModelHeightArray[N][N](论文 3.2.2 步骤 2)。
    std::vector<std::vector<double>> cache(std::size_t(N) * std::size_t(N));

    for (const auto& tri : mesh.triangles) {
        const Vec3& v1 = mesh.vertices[tri[0]];
        const Vec3& v2 = mesh.vertices[tri[1]];
        const Vec3& v3 = mesh.vertices[tri[2]];
        const Vec3 n = (v2 - v1).cross(v3 - v1);

        // 面片平行于采样射线 → 无交点(式 3-6: zn == 0 跳过)。
        if (std::fabs(n[depthAxis]) <= 1e-30) continue;

        const double triMinA = std::min({v1[axisA], v2[axisA], v3[axisA]});
        const double triMaxA = std::max({v1[axisA], v2[axisA], v3[axisA]});
        const double triMinB = std::min({v1[axisB], v2[axisB], v3[axisB]});
        const double triMaxB = std::max({v1[axisB], v2[axisB], v3[axisB]});

        // 式 3-1:由 TriBox 投影范围求索引区间。
        const int minA = std::max(int(std::floor((triMinA - box.min[axisA]) / ul)), 0);
        const int minB = std::max(int(std::floor((triMinB - box.min[axisB]) / ul)), 0);
        const int maxA = std::min(int(std::ceil((triMaxA - box.min[axisA]) / ul)), N - 1);
        const int maxB = std::min(int(std::ceil((triMaxB - box.min[axisB]) / ul)), N - 1);

        for (int i = minA; i <= maxA; ++i) {
            for (int j = minB; j <= maxB; ++j) {
                Vec3 p = box.min;
                p[axisA] = box.min[axisA] + double(i) * ul;
                p[axisB] = box.min[axisB] + double(j) * ul;
                // p[depthAxis] = box.min[depthAxis](即模型沿采样轴的最小角)。

                if (!pointInTriangle2D(p, v1, v2, v3, axisA, axisB)) continue;

                const double depth = rayDepth(p, v1, n, depthAxis);
                cache[std::size_t(i) * N + j].push_back(depth);
            }
        }
    }

    // 每格升序排序 + 去重 + 两两配对建 Dexel 链表(论文 3.2.2 步骤 3)。
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            auto& zs = cache[std::size_t(i) * N + j];
            std::sort(zs.begin(), zs.end());

            std::size_t m = 0;
            for (std::size_t k = 0; k < zs.size(); ++k) {
                if (m == 0 || zs[k] - zs[m - 1] > dedup) zs[m++] = zs[k];
            }
            zs.resize(m);

            DexelNode* head = nullptr;
            DexelNode* tail = nullptr;
            for (std::size_t k = 0; k + 1 < zs.size(); k += 2) {
                auto node = std::make_unique<DexelNode>(DexelNode{zs[k], zs[k + 1], nullptr});
                DexelNode* raw = node.get();
                if (!head) head = raw; else tail->next = raw;
                tail = raw;
                arr.owned.push_back(std::move(node));
            }
            arr.heads[std::size_t(i) * N + j] = head;
        }
    }

    return arr;
}

} // namespace

DexelNode* DexelArray::head(int i, int j) const {
    if (i < 0 || j < 0 || i >= N || j >= N) return nullptr;
    return heads[std::size_t(i) * N + j];
}

Vec3 DexelArray::rayOrigin(int i, int j) const {
    int depthAxis = 0, axisA = 0, axisB = 0;
    gridAxes(dir, depthAxis, axisA, axisB);
    Vec3 p = origin;
    p[axisA] = origin[axisA] + double(i) * unitLength;
    p[axisB] = origin[axisB] + double(j) * unitLength;
    return p;
}

bool DexelArray::isInside(int i, int j, double depth) const {
    const DexelNode* n = head(i, j);
    while (n) {
        if (depth >= n->start && depth <= n->end) return true;
        n = n->next;
    }
    return false;
}

void DexelArray::clear() {
    heads.assign(std::size_t(N) * std::size_t(N), nullptr);
    owned.clear();
}

const DexelArray& TriDexelModel::array(Dir d) const {
    switch (d) {
        case Dir::Z: return z;
        case Dir::X: return x;
        case Dir::Y: return y;
    }
    return z;
}

DexelArray& TriDexelModel::array(Dir d) {
    switch (d) {
        case Dir::Z: return z;
        case Dir::X: return x;
        case Dir::Y: return y;
    }
    return z;
}

const DexelNode* TriDexelModel::node(Dir d, int i, int j) const {
    return array(d).head(i, j);
}

bool TriDexelModel::isInside(Dir d, int i, int j, double depth) const {
    return array(d).isInside(i, j, depth);
}

void TriDexelModel::init(const TriMesh& mesh, int Nz, int Nx, int Ny) {
    box_ = mesh.boundingBox();
    const Vec3 e = box_.max - box_.min;
    const double dexelLength = std::max({e.x, e.y, e.z});
    z = buildArray(mesh, box_, dexelLength, Nz, Dir::Z);
    x = buildArray(mesh, box_, dexelLength, Nx, Dir::X);
    y = buildArray(mesh, box_, dexelLength, Ny, Dir::Y);
}

double TriDexelModel::volume() const {
    double v = 0.0;
    for (int i = 0; i < z.N; ++i) {
        for (int j = 0; j < z.N; ++j) {
            for (const DexelNode* n = z.head(i, j); n; n = n->next) {
                v += (n->end - n->start);
            }
        }
    }
    return v * z.unitLength * z.unitLength;
}

} // namespace camx::sim
