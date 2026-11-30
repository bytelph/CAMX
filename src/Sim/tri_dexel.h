#pragma once

// TriDexel 三向离散矢量工件模型(论文 3.2)。
// 由三个互相垂直且独立的单向 Dexel 链表网格叠加组成:每条采样射线沿一个坐标轴,
// 记录其与实体表面相交得到的一串 (start, end) 深度区间(升序链表)。
// 三向互补,弥补单向 Dexel 在垂直边缘处的信息缺失(图 3-2/3-6/3-7)。

#include "Sim/sim_types.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace camx::sim {

// 采样方向
enum class Dir : uint8_t { Z = 0, X = 1, Y = 2 };

// Dexel 节点:沿采样方向的一段实体内部区间 [start, end],next 构成升序链表。
struct DexelNode {
    double start = 0.0;
    double end = 0.0;
    DexelNode* next = nullptr;
};

// 单向 Dexel 数组:N×N 二维网格,网格覆盖除采样轴外的另外两轴,
// 每条采样射线沿 dir 轴正方向,起点基准为模型 AABB 最小角 origin。
struct DexelArray {
    Dir dir = Dir::Z;
    int N = 0;                // 网格分辨率
    double unitLength = 0.0;  // 采样间距 = DexelLength / N

    // 模型 AABB 最小角(所有射线起点基准)。
    Vec3 origin{};

    // N*N 链表头;空指针 = 该射线不与实体相交。
    std::vector<DexelNode*> heads;
    // 所有 Dexel 节点的所有权(next 为指向 owned 内节点的裸指针)。
    std::vector<std::unique_ptr<DexelNode>> owned;

    int index(int i, int j) const { return i * N + j; }
    DexelNode* head(int i, int j) const;
    // 射线 (i,j) 起点:i 沿第一网格轴、j 沿第二网格轴(循环约定 Z→(X,Y)、X→(Y,Z)、Y→(X,Z))。
    Vec3 rayOrigin(int i, int j) const;
    // (i,j) 处深度 depth 是否在实体内部(奇偶配对判定)。
    bool isInside(int i, int j, double depth) const;
    void clear();
};

// TriDexel 模型:三个方向的单向 Dexel 数组叠加。
struct TriDexelModel {
    DexelArray z, x, y;

    // 由三角网格初始化三个方向(三个方向分辨率可不同,论文允许按毛坯尺寸差异化)。
    void init(const TriMesh& mesh, int Nz, int Nx, int Ny);
    void init(const TriMesh& mesh, int N) { init(mesh, N, N, N); }

    const DexelArray& array(Dir d) const;
    DexelArray& array(Dir d);
    const DexelNode* node(Dir d, int i, int j) const;
    bool isInside(Dir d, int i, int j, double depth) const;

    // 实体体积:由 Z 向 Dexel 求和 Σ(end-start)·unitLength²(水密模型下三向近似一致)。
    double volume() const;

    // 毛坯 AABB(建模范围)。
    const Aabb& bounds() const { return box_; }

private:
    Aabb box_{};
};

} // namespace camx::sim
