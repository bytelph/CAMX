#pragma once
#include "Sim/Collision/collision.h"

// NC 文件材料去除仿真 job（Qt-free / OCCT-free）。
//
// 三轴 NC 使用 Z-MAP 高度场数据模型（刀轴恒 +Z）：
// 流程：解析 NC → 读取 STL → Z-MAP 毛坯 → 每帧 8 ms 时间预算内尽量多处理 NC 块
//       （只压低高度场并标记 dirty，圆弧按弦高切分为共线小段）→ 帧末统一重建一次
//       dirty 2.5D Chunk 并回调一次预览 → 最终重建/预览。
//
// 说明：
//   - 四轴/3+2/五轴联动会含非 +Z 刀轴或旋转轴，不进入本 job，改用 Tri-Dexel 引擎；
//   - 运行中不做逐段动画/时间轴缓存；进度按 NC 运动块计；
//   - G0 在毛坯顶面以上时跳过材料去除（刀轴 +Z）；
//   - 单段 Rejected/Error 计入 rejectedMoves 并继续，首个错误写入 message；
//   - 取消在每块 / 每个圆弧小段检查；取消后不做最终重建，保留最后预览。

#include "Sim/Common/sim_types.h"
#include "Sim/Precision/precision_planner.h"
#include "Sim/Common/simulation_mode.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/nc_program.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Render/chunk_page_builder.h"

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <string>

namespace camx::sim {

struct NcToolSpec {
    double diameter = 33.0;    // mm
    double length = 50.0;      // mm
    double cornerRadius = 0.0; // mm 底部圆角
};

struct NcMillingJob {
    CollisionOptions collision;
    double cutTolerance = 0; // mm，0 保留手动配置，仅三轴 Tri-Dexel 使用
    double gridBudgetMiB = 2048;
    std::string ncPath;
    std::string blankStlPath;

    double dexelStep = 1.0;          // mm
    double toolDiameter = 33.0;      // mm 刀具直径 D
    double toolLength = 50.0;        // mm 刀具长度 L（圆柱长度）
    double toolCornerRadius = 0.0;   // mm 底部圆角 R（圆柱下端）；0=平底刀，D/2=球头刀
    // 按 T 号配置的刀具表（T1/T2…）；缺失的刀号回落到上面的默认 D/L/R。
    std::map<int, NcToolSpec> tools;
    // 小刀具自动细化网格（受 maxAdaptiveGridNodes 预算限制），避免一格宽槽壁出现明显台阶。
    bool adaptGridToSmallTool = true;
    double maxAdaptiveGridNodes = 250000.0;
    double chunkSize = 20.0;         // mm
    // 圆弧离散弦高(mm);<=0 时取 max(0.05, dexelStep * 0.5)。
    double arcSagittaTolerance = 0.0;
    double arcMaxAngleDeg = 10.0;
    // 0 = 解析整个 NC;>0 时只读取前 N 行(调试/截断测试)。
    std::size_t maxNcLines = 0;
    std::size_t maxBlocks = 0;       // 0 = 全量;>0 时只跑前 N 块(调试/基准)
    bool includeRapids = true;
    double previewPercentStep = 10.0; // 兼容保留（Z-MAP 路径按 8 ms 帧预算刷新预览）
    bool finalOnlyBatch = false;  // 只显示最终结果：跳过中间帧预览
    bool batchPerPreview = false; // 兼容选项（Z-MAP 路径统一按帧预算处理）
    // 三轴数据模型：ZMap（默认，2.5D 高度场）或 TriDexel（三向 Dexel）。
    SimulationModelKind dataModel = SimulationModelKind::ZMap;
    // 测试/调试用:保留最终模型 / 最终网格。GUI 均设为 false 以省内存。
    bool retainStock = false;
    bool retainFinalMesh = true;
    // 导出用：由最终真值模型整模型重建水密表面网格写入 summary.exportMesh。
    bool buildExportMesh = false;
    // 显示用：保留最终显示 Chunk 网格供最终帧局部密集区域简化。
    bool buildDisplayChunks = false;
};

struct NcMillingProgress {
    std::size_t block = 0;
    std::size_t totalBlocks = 0;
    int percent = 0;
};

struct NcMillingSummary {
    CollisionReport collisions;
    PrecisionPlan precision;
    bool ok = false;
    bool cancelled = false;
    std::string message;

    std::size_t totalBlocks = 0;
    std::size_t processedBlocks = 0;
    std::size_t appliedMoves = 0;   // Applied + NoInteraction 的 process 调用数
    std::size_t rejectedMoves = 0;  // Rejected / Error
    std::size_t skippedRapids = 0;  // 毛坯上方快速移动
    std::size_t analyticArcs = 0;
    std::size_t analyticRoundedLines = 0;
    std::size_t arcChords = 0;      // 圆弧切分后的共线小段数
    std::size_t initialChunks = 0;  // 初始标记的毛坯表面 Chunk 数
    std::size_t finalChunks = 0;    // 最终重建的可见 Chunk 数

    bool gpuAvailable = false;
    // 实际生效的采样步长（job.dexelStep 经 adaptGridToSmallTool 自适应后的值），
    // 供导出简化自动容限使用。
    double effectiveDexelStep = 0.0;
    // 实际显示 Chunk 网格布局（导出块内简化按同一网格切块）。
    Vec3 exportChunkOrigin{0.0, 0.0, 0.0};
    double exportChunkSize = 20.0;
    Aabb exportLayoutBounds{};
    bool exportTwoPointFiveAxis = false;
    double stockBuildSeconds = 0.0;
    double simulationSeconds = 0.0;
    double rebuildSeconds = 0.0;

    // 分阶段累计(来自 MotionSegmentResult.stats),用于性能诊断。
    std::size_t processCalls = 0;
    std::size_t poseSamples = 0;
    std::size_t gpuAxisCalls = 0;
    std::size_t fallbackAxisCalls = 0;
    double interpSeconds = 0.0;
    double samplingSeconds[3] = {0.0, 0.0, 0.0};
    double validateSeconds = 0.0;
    double booleanSeconds = 0.0;
    double chunkMarkSeconds = 0.0;

    TriMesh toolMesh;
    TriMesh finalMesh;
    TriMesh exportMesh;          // buildExportMesh=true 时由真值整模型重建
    std::map<ChunkCoord, ChunkMesh> displayChunks; // buildDisplayChunks=true 时有效
    ZMapModel stock;             // ZMap 模式且 retainStock=true 时有效
    TriDexelModel triDexelStock; // TriDexel 模式且 retainStock=true 时有效
};

struct NcMillingCallbacks {
    std::function<void(const std::string&)> onStatus;
    std::function<void(const NcMillingProgress&)> onProgress;
    // 返回 false 表示取消。网格用 shared_ptr 传递，GUI 可直接交给视口，避免大网格复制。
    std::function<bool(const NcMillingProgress&, const std::shared_ptr<const TriMesh>&)>
        onPreview;
    // 分页预览：设置后不再构建整模型 TriMesh；返回 false 取消。
    std::function<bool(const NcMillingProgress&, const ChunkPageBatch&)> onPreviewPages;
    std::function<void(const TriMesh&)> onToolMesh;
    std::function<void(int)> onToolNumber;
    std::function<void(const ToolPose&)> onToolPose;
    // 原始毛坯 STL 网格（读取后立即回调一次）：供显示层区分毛坯面/切削面颜色。
    std::function<void(const TriMesh&)> onStockMesh;
    std::function<bool()> cancelled;
    std::function<void(const CollisionReport&, double)> onContacts;
    // After model selection (including collision-driven promotion), before the first preview.
    std::function<void(const std::vector<NcMove>&, double, bool, SimulationModelKind)> onPath;
    std::function<void(const TriDexelModel&, const Aabb&)> onTriStock;
    // [first,end] in NC step coordinates. A sweep may cover several moves or part of an arc.
    std::function<void(const TriDexelModel&,const std::vector<ChangedDexelRay>&,const Aabb&,
                       double first,double end,const NcMove*,size_t,const NcToolSpec&)> onTriChange;
    std::function<void(const PrecisionPlan&)> onPrecision;
};

NcMillingSummary runNcMillingJob(const NcMillingJob& job,
                                 const NcMillingCallbacks& callbacks = {});

} // namespace camx::sim
