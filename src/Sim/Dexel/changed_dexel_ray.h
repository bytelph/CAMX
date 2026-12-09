#pragma once

// 实际发生变化的 Dexel 射线记录(技术方案 §8.4)。
// 布尔差前后区间集合相同(在容差内)的射线不算变化;据此可将后续 Chunk 更新范围
// 从扫掠 AABB 候选范围收窄到真正受影响的射线(§10.4)。

#include "Sim/Common/dexel_axis.h"

#include <cstdint>

namespace camx::sim {

struct ChangedDexelRay {
    DexelAxis axis;
    std::uint32_t u;
    std::uint32_t v;
};

} // namespace camx::sim
