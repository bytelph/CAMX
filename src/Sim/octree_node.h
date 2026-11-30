#pragma once

// 八叉树节点结构(论文第 3.3.2.1 / 4.1 节)。
// Leaf: 8 角顶点精确 SDF + 内外位 + 扫掠属性 + 静态细分 Bricks。
// Inter: 8 子节点 + AABB。
// 角顶点位编码与 Aabb::corner(i) 一致:bit0=x 侧,bit1=y 侧,bit2=z 侧。

#include "Sim/sim_types.h"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace camx::sim {

// 叶子节点状态(由 8 顶点内外位推导)
enum class LeafState : uint8_t { Empty, Solid, Face };

// 静态细分 Bricks(论文 4.3.2.1 式 4-27/4-28)。
// nBrick = 每维微体素数;sdf 存 (nBrick+1)^3 个微体素角顶点的 SDF(内负外正),
// 索引 ((nz*(nBrick+1)+ny)*(nBrick+1)+nx),世界坐标 = box.min + (nx,ny,nz)*cell/nBrick。
struct Bricks {
    int nBrick = 0;
    std::vector<double> sdf;
};

// 扫掠属性(论文 SweptAttribute = {IDtool, InsIDlast, InsIDend},图 4-33)。
// 记录改写某顶点 SDF 的刀具扫掠体的三个索引,存入全局 SweptAttributeArray,
// 叶节点顶点仅保存指向该数组的 ID_Swept(见 OctreeNode::sweptId)。
struct SweptAttribute {
    int32_t toolId = -1;     // IDtool:刀具在刀具数据模块中的索引
    int32_t insIdLast = -1;  // InsIDlast:上一条指令索引(提供扫掠体起始位姿)
    int32_t insIdEnd = -1;   // InsIDend:当前指令索引(提供扫掠体终止位姿)
};

// 八叉树节点
struct OctreeNode {
    bool isLeaf = true;
    Aabb box;  // 本节点管理的空间

    // —— leaf 字段 ——
    std::array<double, 8> sdf{};      // 8 角顶点有向距离(内负外正)
    uint8_t bitState = 0;             // 8 顶点内外位(bit=1 表示内部)
    // 扫掠属性索引(论文 ID_Swept):每顶点记录最后一次改写该顶点的刀具扫掠体在
    // OctreeStock::sweptAttributes_(SweptAttributeArray)中的索引,-1 = 无。
    std::array<int32_t, 8> sweptId{};
    std::unique_ptr<Bricks> bricks;   // 静态细分结果(可空)

    // —— 增量表面缓存(OctreeStock::reconstructSurfaceIncremental 维护)——
    // surfDirty=true:本叶子表面未缓存/已失效,下次重建需重新 MC 提取;
    // surfDirty=false:表面已缓存在 OctreeStock::surfaceCache_,占顶点区间
    // [surfBegin, surfBegin+surfCount)(MC 每三角形恰好 3 顶点,故三角形区间
    // [surfBegin/3, (surfBegin+surfCount)/3))。surfCount==0 表示无表面贡献(Empty/Solid)。
    bool surfDirty = true;
    uint32_t surfBegin = 0;
    uint32_t surfCount = 0;

    // —— internal 字段 ——
    std::array<std::unique_ptr<OctreeNode>, 8> child{};

    // 由 bitState 推导节点类型:0=Empty(全外), 0xFF=Solid(全内), 其余=Face(含表面)
    LeafState leafState() const {
        if (bitState == 0x00) return LeafState::Empty;
        if (bitState == 0xFF) return LeafState::Solid;
        return LeafState::Face;
    }
};

} // namespace camx::sim
