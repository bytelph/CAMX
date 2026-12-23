#pragma once

// 三轴 Z-MAP 材料去除：把一段 3 轴运动（刀轴 +Z）扫掠到高度场。
//
// 只接受刀轴为 +Z 的位姿；四轴/3+2/五轴联动无法用单值高度场表达，必须走 Tri-Dexel。

#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/ZMap/zmap_model.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace camx::sim {

class TaskPool;
class ChunkManager;

enum class ZMapSweepStatus {
    NoInteraction, // 扫掠包围盒与毛坯 XY/顶面不相交，模型未变
    Applied,       // 事务提交成功（版本自增）
    Rejected,      // 非三轴 +Z 运动 / 非法输入，模型未变
    Error
};

struct ZMapSweepResult {
    ZMapSweepStatus status = ZMapSweepStatus::Error;
    std::string message;
    std::uint64_t beforeVersion = 0;
    std::uint64_t afterVersion = 0;
    Aabb changedRegion; // 变化节点的 XY 外扩一个网格的 AABB（供 dirty chunk 标记）
    std::size_t changedCells = 0;
};

class ZMapSweepProcessor {
public:
    explicit ZMapSweepProcessor(TaskPool* pool = nullptr) : pool_(pool) {}

    // chunks 非空时，Applied 且高度有变化会自动 markDirtyZMap（2.5D XY tile）。
    ZMapSweepResult process(ZMapModel& model, const ToolProfile& profile,
                            const ToolPose& start, const ToolPose& end,
                            std::uint64_t segmentId = 0,
                            ChunkManager* chunks = nullptr) const;

    ZMapSweepResult processPoses(ZMapModel& model, const ToolProfile& profile,
                                 const std::vector<ToolPose>& poses,
                                 std::uint64_t segmentId = 0,
                                 ChunkManager* chunks = nullptr) const;

    // 仅检查运动是否属于三轴 +Z（高度场可表达）。
    static bool isThreeAxisZ(const ToolPose& pose, double eps = 1e-6);

private:
    TaskPool* pool_ = nullptr;
};

} // namespace camx::sim
