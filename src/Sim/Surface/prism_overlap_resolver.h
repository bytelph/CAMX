#pragma once

// 共面四棱柱面片重叠处理(技术方案 §9.4 / Phase 4「重叠/交叠面处理」)。
//
// 三向补片在方向交界处可能产生共面重叠(部分覆盖)的三角形。完全重复面由焊接后的
// 索引去重处理,但部分重叠必须显式裁剪,否则并集表面会出现重复覆盖 / 深度冲突。
//
// 算法(仅处理共面同向面):
//   - 按输入顺序处理:第 i 个面减去所有 j<i 的共面同向面,重叠区由更早的面拥有,
//     保证并集内每个点只保留一份;反向法线(薄壁两侧)与非共面面原样保留。
//   - 平面内用凸多边形差集(对覆盖面每条边取外侧半平面片段),再扇形三角化。
//   - 无法判定(退化)的面丢弃,不生成猜测面。

#include "Sim/Common/sim_types.h"

#include <cstddef>
#include <string>
#include <vector>

namespace camx::sim {

struct PrismTriangle {
    Vec3 a, b, c;
};

struct OverlapResolveResult {
    std::vector<PrismTriangle> faces;
    std::size_t fullyRemoved = 0; // 被完全覆盖而删除的面数
    std::size_t fragmented = 0;   // 部分重叠、被拆成剩余片段的面数
    std::vector<std::string> warnings;
};

// coplanarEps:点到平面距离容差(mm);areaEps:退化三角形面积阈值(mm²)。
OverlapResolveResult resolvePrismOverlaps(const std::vector<PrismTriangle>& faces,
                                          double coplanarEps, double areaEps);

} // namespace camx::sim
