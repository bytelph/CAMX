#pragma once
#include "Sim/Collision/collision.h"

// 机床仿真材料去除 job（Qt-free / OCCT-free）。
//
// 输入为工件坐标系内的刀具位姿段序列（由机床运动学 sampled 轴值经 FK 变换到
// 工件坐标系得到）以及工件坐标系内的闭合毛坯网格；材料去除原理与普通仿真一致：
//   - 全部位姿刀轴竖直 +Z 且选择 Z-MAP 时走 ZMapModel + ZMapSweepProcessor；
//   - 含旋转/倾斜刀轴或选择 Tri-Dexel 时走 TriDexelModel + MotionSegmentProcessor。
// 输出分页显示增量（ChunkPageBatch），供 GUI 同步刷新机床上的毛坯；不涉及机床
// 部件运动本身。

#include "Sim/Common/sim_types.h"
#include "Sim/Common/simulation_mode.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/chunk_page_builder.h"
#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace camx::sim {

// 切削刀具几何（工件坐标系/刀尖原点约定与 ToolPose 一致）。
struct MachineCutToolSpec {
    double diameter = 6.0;      // mm
    double length = 8.0;        // mm 切削部分长度
    double cornerRadius = 0.0;  // mm 0=平底刀，D/2=球头刀
};

// 一段刀具运动（start → end）。
struct MachineCutSegment {
    ToolPose start;
    ToolPose end;
    MachineCutToolSpec tool;
    bool cutting = true;
    int toolNumber = 1;
    std::uint32_t line = 0;
};

struct MachineCuttingJob {
    CollisionOptions collision;
    std::shared_ptr<const TriMesh> stockMesh; // 工件坐标系内闭合毛坯网格
    std::vector<MachineCutSegment> segments;
    // 与 segments 对齐的轨迹采样下标（用于进度/机床动画同步）；为空时按段序号。
    std::vector<int> segmentSamples;
    int totalSamples = 0; // 轨迹采样总数（进度总步数 = max(1, totalSamples-1)）
    double dexelStep = 1.0;
    double chunkSize = 20.0;
    // 三轴可选 ZMap；五轴/非竖直位姿自动回退 TriDexel。
    SimulationModelKind dataModel = SimulationModelKind::ZMap;
    bool finalOnly = false;    // 只显示最终结果：中间帧只报进度，不重建/上传页面
    bool fitInitial = false;   // 首帧是否 FitAll（机床模式保持机床相机）
    bool buildDisplayChunks = true; // 保留最终显示 Chunk 供导出简化
};

struct MachineCuttingProgress {
    int step = 0;       // 已达轨迹采样下标
    int totalSteps = 0; // 总步数
    int percent = 0;
};

struct MachineCuttingCallbacks {
    std::function<void(const std::string&)> onStatus;
    std::function<void(const MachineCuttingProgress&)> onProgress;
    // 返回 false 表示取消。finalOnly 模式下，中间帧以空 pageBatch（replaceAll=false、
    // pages/removals 为空）作为进度心跳回调。
    std::function<bool(const MachineCuttingProgress&, const ChunkPageBatch&)>
        onPreviewPages;
    std::function<bool()> cancelled;
    std::function<void(const CollisionReport&, double)> onContacts;
};

struct MachineCuttingSummary {
    CollisionReport collisions;
    bool ok = false;
    bool cancelled = false;
    std::string message;
    bool usedTriDexel = false;
    std::size_t totalSegments = 0;
    std::size_t processedSegments = 0;
    std::size_t appliedSegments = 0;
    std::size_t rejectedSegments = 0;
    double effectiveDexelStep = 0.0;
    int finalStep = 0;
    Aabb stockBounds{};
    bool exportTwoPointFiveAxis = false;
    Vec3 exportChunkOrigin{0.0, 0.0, 0.0};
    double exportChunkSize = 20.0;
    Aabb exportLayoutBounds{};
    std::map<ChunkCoord, ChunkMesh> displayChunks;
};

MachineCuttingSummary runMachineCuttingJob(const MachineCuttingJob& job,
                                           const MachineCuttingCallbacks& callbacks = {});

} // namespace camx::sim
