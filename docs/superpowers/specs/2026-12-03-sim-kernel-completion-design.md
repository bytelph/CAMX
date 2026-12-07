# CAMX 仿真内核补齐设计（批次 1–3）

- 日期：2026-12-03
- 依据：`docs/TriDexel_五轴切削仿真_边界重建与Chunk局部显示技术方案.md` §6–§18；`reference/` 两篇论文
- 范围：仅 `src/Sim/` 与 `tests/sim/`，Qt-free / OCCT-free / 无 GUI
- 已确认决策：路线 A（显式单/多区间分类 + CPU 精确多区间 fallback）；按批次 1→2→3 推进

## 1. 目标与完成标准

目标：让仿真内核在正确性上满足方案书的硬性规则（尤其规则 #7：不得静默用 Bottom/Top 填满中间空隙），并提供一条可端到端执行的 `processMotionSegment` 流水线，使后续集成测试与真实性能测量成为可能。

完成标准（映射 §17.5）：

1. 三方向 Tri-Dexel、每条射线支持多区间；布尔差前后实际变化射线可记录。
2. 扫掠结果能显式区分「已证明单区间」与「可能多区间」；后者必须走 CPU 精确多区间路径，并在结果中标记 `fallbackUsed`，不得静默填洞。
3. GPU 单区间结果与 CPU 参考在容差内一致；X/Y/Z 三方向都有端到端测试。
4. 一个运动段的采样、校验、三方向事务布尔、变化区域、Dirty Chunk 标记可一次调用完成；任一步失败不改变 Tri-Dexel。
5. 异步 Chunk 重建 worker 可用；过期结果丢弃；重建失败保留旧 front。
6. 相机变化不触发几何重建（内核无相机输入，此条以「ChunkManager 不接收相机状态」保证）。
7. 可从 Tri-Dexel 全量重建所有显示网格（已有 `rebuildAll`，补异步路径测试）。

非目标（本轮不做）：

- GUI 仿真面板、`SimulationController`、OCCT/OpenGL 视口接入。
- 全局 Voxel / OpenVDB 替代 Tri-Dexel。
- 用显示网格反向修改 Tri-Dexel。
- 论文 B 的 VDB 分层模型。

## 2. 现状与差距（已核对）

- `SweepDepthResult` 只有 `bottom[]/top[]` 与恒为 `true` 的 `singleInterval`；`toSweepGrid()` 只生成一个区间。
- `SweepDepthSampler`、`SweepGpuSampler`、`SweepGpuCorrectedSampler` 全部按 min/max 单区间输出；`AnalyticSweepDepthSampler` 依赖该单区间种子。
- `TriDexelBoolean` 已支持多区间；`DexelSurfaceReconstructor` 已按端点深度聚类处理多区间端点（cap 面）。
- `ChunkManager` 已有 dirty/快照/版本/front-back 原语，但没有 worker 执行器。
- `SweepAsync` 只有 `pboSlot`，没有 segmentId/baseVersion/ROI/格式元数据，也没有过期判定。
- 没有 `processMotionSegment`。
- 基线：`CAMX_BUILD_TESTS=ON` 后 16 个测试全部通过（2.41 s）。

## 3. 批次划分

| 批次 | 内容 | 产出 |
|---|---|---|
| 1 正确性闭环 | #1 多区间、#4 PBO 元数据、#5 orchestrator、结果校验 | 内核能正确跑一条刀路 |
| 2 异步 Chunk 内核 | #6 worker 线程池、#10 X/Y/多姿态/多区间测试 | 局部网格异步重建闭环 |
| 3 性能与质量 | #2 instancing+SSBO、#8 多段批处理、#9 Chunk 尺寸基准、#3 误差报告、#7 部分重叠面 | 性能与可量化质量 |

---

# 批次 1：正确性闭环

## 4. `SweepDepthResult` 多区间化

文件：`src/Sim/Sweep/sweep_depth_result.h`

```cpp
struct SweepDepthResult {
    DexelAxis axis = DexelAxis::Z;
    int u0 = 0, v0 = 0, width = 0, height = 0;

    // 与 modelGrid 一致的采样参数（校验用）
    double uMin = 0.0, vMin = 0.0, du = 0.0, dv = 0.0;
    double depthMin = 0.0, depthMax = 0.0; // ROI 深度范围（校验用）

    // 行主序，size = width*height；空 vector 表示该射线无扫掠覆盖。
    std::vector<DexelIntervals> rays;

    // 元数据（§6.8）
    std::uint64_t motionSegmentId = 0;
    std::uint64_t triDexelBaseVersion = 0;

    // 分类与 fallback 显式标记（规则 #7）
    bool singleIntervalVerified = false; // 输入已由分类器证明单区间
    bool fallbackUsed = false;           // 走了 CPU 精确多区间
    std::string fallbackReason;          // 例如 "non-convex profile"
    std::vector<std::string> warnings;   // 不闭合网格、未配对的进入/离开等

    bool hasCoverage(int px, int py) const;
    const DexelIntervals& intervalsAt(int px, int py) const;
    bool bottomAt(int px, int py, double& out) const; // 最小 begin
    bool topAt(int px, int py, double& out) const;    // 最大 end

    // 把全部区间复制到与 modelGrid 同采样的扫掠网格。
    DexelGrid toSweepGrid(const DexelGrid& modelGrid, const GeometryTolerance& tol) const;
};
```

要点：

- 移除 `bottom/top` 数组与 `singleInterval` 常量。GPU 内部仍用 float 哨兵纹理，读回后转成区间。
- `toSweepGrid()` 对每条射线 `sortAndMerge` 后整体复制，不再只取 `[bottom,top]`。
- `kNoDepth` 仅保留给 GPU 内部纹理哨兵；结果层用空区间表示无覆盖。
- 迁移所有使用点：两个 GPU 采样器、CPU 采样器、解析修正采样器、测试。

## 5. 单/多区间分类器

新文件：`src/Sim/Sweep/sweep_interval_classifier.h/.cpp`

```cpp
struct SweepIntervalAnalysis {
    bool singleIntervalProven = false;
    bool profileConvex = false;
    bool orientationConstant = false;
    std::string reason;
};

// 仅对 ToolPoseInterpolator 生成的一段位姿集有效。
SweepIntervalAnalysis analyzeSweepIntervals(
    const ToolProfile& profile,
    const std::vector<ToolPose>& poses,
    double angleEpsilon = 1e-6);

// 回转母线凸性：把母线按弧段细分后与轴闭合，检查所有转角符号一致。
bool isProfileConvex(const ToolProfile& profile, double turnTolerance = 1e-9);
```

判定规则（保守，宁多勿漏）：

- `orientationConstant`：所有 `pose.toolAxis` 与首姿态夹角 ≤ `angleEpsilon`。
- `profileConvex`：母线点列（含圆弧细分，默认 128/段）与轴 `(0,L)→(0,0)` 闭合成简单多边形；统一为正向绕序后，所有相邻边叉积 ≥ `-turnTolerance`，且所有半径 ≥ 0。
- `singleIntervalProven = profileConvex && orientationConstant && !poses.empty()`。

正确性依据：凸刀具 + 姿态不变时，连续扫掠体是凸体沿直线段的 Minkowski 和，仍为凸体，任一射线交为单区间。离散位姿并集可能出现的微小“腰部”不参与语义；GPU 的跨位姿 min/max 恰好还原连续扫掠的区间包络。

不证明的情形（一律走 CPU fallback）：非凸母线（如 T 型槽、倒扣）、任何姿态变化（五轴）、空位姿。

测试：5 种标准刀具（平底/球头/圆角/锥度/锥度圆角）应判为凸；构造 T 型槽母线应判为非凸；姿态变化应使 `singleIntervalProven=false`。

## 6. CPU 精确多区间采样

文件：`src/Sim/Sweep/sweep_depth_sampler.h/.cpp`（改造现有实现）

算法（逐射线）：

1. 对每个位姿，将射线变换到刀具局部坐标，遍历刀具网格三角形求交（Möller–Trumbore，双面）。
2. 每个命中记录：世界深度（沿采样轴分量）、朝向 `sign(n_world · rayDir)`；`|sign| ≤ tangentEps` 视为相切，丢弃。
3. 命中按深度排序，在 `hitClusterEpsilon` 内聚簇：
   - 簇内同时出现进入与离开 → 相切/共享边，丢弃该簇；
   - 否则簇朝向为进入或离开。
4. 按簇配对：进入开区间、离开闭区间；连续两个进入/离开视为重复命中，忽略第二个；区间短于 `minIntervalLength` 丢弃。
5. 单位姿结果 `sortAndMerge`；跨位姿把所有区间合并后再 `sortAndMerge`（离散扫掠并集近似）。
6. 出现未配对进入/离开 → 记 `warnings`（刀具网格不闭合或数值问题），不猜测补面。

配置新增（默认值可调）：

```cpp
struct Config {
    int angularSubdiv = 48;
    double hitClusterEpsilon = 1e-7; // mm
    double tangentEpsilon = 1e-9;    // |n·d| 下限
};
```

`AnalyticSweepDepthSampler` 迁移：从 `intervalsAt(p)` 取唯一区间作为 bottom/top 种子；若某覆盖射线区间数 ≠ 1，保留栅格结果并计入 `skippedMultiIntervalRays` 统计。该采样器只用于已证明单区间的 GPU 路径。

## 7. GPU 单区间路径与 PBO 元数据

文件：`src/Sim/Sweep/sweep_gpu.h/.cpp`、`sweep_gpu_corrected.h/.cpp`

- `submit()`/`sample()` 增加可选提交信息：

```cpp
struct SweepSubmitInfo {
    std::uint64_t motionSegmentId = 0;
    std::uint64_t triDexelBaseVersion = 0;
};
```

- 读回后：覆盖像素且 `top-bottom > minIntervalLength` → 填一个区间；只有一个哨兵 → 记 warning，不填。`singleIntervalVerified = true`（调用方在分类通过后才调用）。
- `SweepDepthResult` 的 `uMin/vMin/du/dv/depthMin/depthMax` 由采样器从 `modelGrid` / ROI 填入。
- `SweepAsync` 保留 `result` + `pboSlot`；元数据在 `result` 中。
- 过期判定：

```cpp
bool complete(SweepAsync&, std::uint64_t timeoutNanos = ~0ull,
              std::optional<std::uint64_t> currentTriDexelVersion = std::nullopt);
```

传入当前版本时，若 `result.triDexelBaseVersion != currentTriDexelVersion`，清空 `rays`、追加 warning、返回 false。默认参数保持现有测试可编译。

**范围澄清（评审决定）：** 本阶段只有 `SweepGpuSampler` 具备 `submit/complete` 的 PBO 异步路径；`SweepGpuCorrectedSampler` 保持同步 `sample()`，不新增 PBO/fence，只接受 `SweepSubmitInfo` 以填写结果元数据。orchestrator 对两条路径统一补齐 `motionSegmentId/baseVersion`。

## 8. 结果校验

新文件：`src/Sim/Sweep/sweep_result_validation.h/.cpp`

```cpp
struct SweepValidationReport {
    bool ok = true;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    std::size_t coveredRays = 0;
    std::size_t maxIntervalsPerRay = 0;
};

SweepValidationReport validateSweepDepthResult(
    const SweepDepthResult& result,
    const DexelGrid& modelGrid,
    std::uint64_t currentTriDexelVersion,
    const GeometryTolerance& tol);
```

校验项：

- `axis` / ROI 索引在 `modelGrid` 范围内；`rays.size() == width*height`。
- 采样参数与 `modelGrid` 一致（容差内）。
- `triDexelBaseVersion == currentTriDexelVersion`，否则过期（error）。
- 每区间有限、`begin < end`、按 begin 升序、互不重叠、长度 ≥ `minIntervalLength`。
- 区间端点落在 `[depthMin, depthMax]`（含容差）之外 → error。
- `singleIntervalVerified && 任一射线区间数 > 1` → error（违反分类假设）。
- 任一射线区间数 > 1 且 `!fallbackUsed` → warning（提示调用方未标记 fallback）。
- 统计覆盖射线数与最大区间数。

## 9. orchestrator：`MotionSegmentProcessor`

新目录/文件：`src/Sim/Pipeline/motion_segment_processor.h/.cpp`、`src/Sim/Pipeline/motion_segment_types.h`

```cpp
enum class MotionSegmentStatus { NoInteraction, Applied, Rejected, Error };

struct MotionSegmentOptions {
    InterpolationConfig interpolation;
    double sweptAabbMargin = 0.0;
    bool useGpu = true;
    bool preferAnalyticCorrection = true;
    double roiMargin = 1e-3;
};

struct MotionSegmentStats {
    std::size_t poseCount = 0;
    double interpolateMs = 0.0, aabbMs = 0.0;
    double samplingMs[3] = {0, 0, 0}; // X/Y/Z
    double validateMs = 0.0, booleanMs = 0.0, chunkMarkMs = 0.0;
    std::size_t changedRayCount = 0;
    std::size_t dirtyChunkCount = 0;
    bool gpuPath[3] = {false, false, false};
    bool fallback[3] = {false, false, false};
};

struct MotionSegmentResult {
    MotionSegmentStatus status = MotionSegmentStatus::Error;
    std::string message;
    std::uint64_t beforeVersion = 0, afterVersion = 0;
    std::vector<ChangedDexelRay> changedRays;
    Aabb changedRegion;
    SweepValidationReport validation[3];
    MotionSegmentStats stats;
};

class MotionSegmentProcessor {
public:
    explicit MotionSegmentProcessor(const GeometryTolerance& tol = {},
                                    const MotionSegmentOptions& options = {});

    // 调用线程 = Sim 线程。GPU 采样器首次需要时惰性创建。
    MotionSegmentResult process(TriDexelModel& model,
                                const ToolProfile& profile,
                                const ToolMesh& tool,
                                const ToolPose& start,
                                const ToolPose& end,
                                std::uint64_t segmentId,
                                ChunkManager* chunks = nullptr);

    // 事务阶段单独暴露（供测试与后续异步批量结果使用）：
    // 对已采样的三方向结果做校验 → 事务布尔 → 变化区域 → Dirty Chunk。
    // 任一方向校验失败返回 Rejected 且 model 不变。
    MotionSegmentResult applySweepResults(TriDexelModel& model,
                                          const std::array<SweepDepthResult, 3>& results,
                                          std::uint64_t segmentId,
                                          ChunkManager* chunks = nullptr);

    bool gpuAvailable();
    SweepGpuStats gpuStats();
};
```

流程（对应 §15.1）：

1. `poses = ToolPoseInterpolator::interpolate(start, end, options.interpolation)`。
2. `swept = computeSweptAabb(tool.bounds, poses, options.sweptAabbMargin)`。
3. `modelAabb = triDexelModelAabb(model)`；`roi = swept ∩ modelAabb`；空 → `NoInteraction`。
4. `analysis = analyzeSweepIntervals(profile, poses)`。
5. 对 X/Y/Z 三方向：
   - 若 `analysis.singleIntervalProven && options.useGpu`：优先 `SweepGpuCorrectedSampler`（可用、段数 ≤ 8、位姿数 ≤ 64），否则 `SweepGpuSampler`；GPU 不可用或结果校验失败 → CPU fallback 并记 warning。
   - 否则：`SweepDepthSampler`（精确多区间），`fallbackUsed=true`，`fallbackReason=analysis.reason`。
   - 统一写入 `motionSegmentId`、`triDexelBaseVersion=model.version`。
6. 三方向结果全部 `validateSweepDepthResult`；任一 error → `Rejected`，Tri-Dexel 不变。
7. 构造 `TriDexelModel sweepModel`：三方向 `toSweepGrid(model.grid(a), tol)`。
8. `TriDexelBoolean::subtract(model, sweepModel)`：失败（不应发生）→ `Error`；成功则 version 自增。
9. `changedRegion = computeChangedRegion(model, changedRays)`（新增 helper）。
10. 若 `chunks != nullptr`：`chunks->markDirty(model, changedRays, model.version)`。
11. 返回 `Applied`（即使 `changedRays` 为空，也表示事务成功；由调用方看计数）。

异常安全：采样不修改 model；布尔在副本上执行；任何 `std::exception` 转为 `Error`。

新增 helper：`src/Sim/Dexel/changed_region.h/.cpp`

```cpp
Aabb computeChangedRegion(const TriDexelModel& model,
                          const std::vector<ChangedDexelRay>& rays);
```

复用 `axisDepthExtent` 与 `changedRayWorldAabb`，对三方向各扫描一次后并集；空 → 哨兵空盒。

## 10. 批次 1 测试

新增/修改：

- `tests/sim/test_sweep_interval_classifier.cpp`
  - 5 种标准刀具 → `profileConvex=true`；T 型槽 → false。
  - 常姿态 + 凸刀具 → proven；姿态变化 → 非 proven。
- `tests/sim/test_sweep_depth_multi_interval.cpp`
  - 手工构造两个分离的闭合盒体组成一个 `ToolMesh`，单条射线穿两者 → 2 个区间。
  - 构造 T 型槽回转刀具 → 单射线多区间。
  - 与解析/期望区间逐值比较；未配对命中产生 warning。
- `tests/sim/test_sweep_result_validation.cpp`
  - 过期版本、越界 ROI、乱序/重叠区间、`singleIntervalVerified` 但多区间 → 各自报错。
- `tests/sim/test_motion_segment_processor.cpp`
  - 立方体毛坯 + 平底刀开槽：status=Applied、version+1、changedRays 非空、chunks dirty。
  - 刀具远离 → NoInteraction，version 不变。
  - 五轴姿态变化段 → `fallbackUsed=true` 且材料去除正确。
  - 校验失败注入（构造过期结果）→ Rejected，model 不变。
- `tests/sim/test_sweep_axis_xyz.cpp`
  - 同一刀具/位姿分别沿 X/Y/Z 采样，覆盖像素与深度符合几何预期（审计 #10）。
- 现有测试迁移到 `rays` API；`test_sweep_gpu_corrected` 增加 X/Y 方向对照。
- `tests/sim/CMakeLists.txt` 与 `src/Sim/CMakeLists.txt` 添加上新文件。

---

# 批次 2：异步 Chunk 重建内核

## 11. `AsyncChunkBuilder`

新文件：`src/Sim/Chunk/async_chunk_builder.h/.cpp`

```cpp
struct ChunkBuildOutput {
    ChunkCoord coord;
    ChunkMesh mesh;
    std::uint64_t sourceVersion = 0;
    bool ok = true;
    std::string error;
};

struct AsyncChunkConfig {
    int workerCount = 2;
    std::size_t maxPending = 1024;
};

class AsyncChunkBuilder {
public:
    // rebuildFn 必须线程安全且只读快照；通常传 [&manager](snap){ return manager.rebuild(snap); }
    explicit AsyncChunkBuilder(std::function<ChunkMesh(const ChunkSnapshot&)> rebuildFn,
                               const AsyncChunkConfig& cfg = {});
    ~AsyncChunkBuilder();

    bool submit(ChunkSnapshot snapshot);           // 队列满/已停止返回 false
    std::vector<ChunkBuildOutput> tryCollect();    // 非阻塞
    std::vector<ChunkBuildOutput> waitCollect(std::uint64_t timeoutMs); // 超时返回空
    void waitIdle();
    std::size_t pending() const;
    void stop(); // 幂等；析构自动调用
};
```

线程模型：

- Sim 线程：`consumeDirtyChunks()` → 对每个请求 `createSnapshot(model, coord)` → `submit(snap)`。
- Worker：只调用 `rebuildFn(snapshot)`，不触碰 `ChunkManager` 可变状态。
- Sim 线程：`tryCollect()` → `manager.publish(coord, mesh, sourceVersion)`；
  - `Stale`：manager 已重新置 Dirty，不重试当前结果；
  - `ok=false`：`manager.markFailed(coord)`；
  - 发布成功后由渲染线程/上传逻辑调用 `markUploaded`（批次 2 只提供 API，不接 GPU 上传）。

测试：`test_async_chunk_builder.cpp`

- 合成快照 + 简单 rebuildFn：提交 N 个、全部收集、版本正确。
- 构建期间再次标记同 Chunk 新版本 → 旧结果 `publish` 返回 `Stale`，重新排队后得到新版本。
- **模型版本推进但该 Chunk 内容未变**（快照 `sourceVersion` 大于 `requestedVersion`）→ `publish` 必须接受并把 `requestedVersion` 提升到 `sourceVersion`，随后 `markUploaded` 置 Clean；不得留下永久 Stale。
- rebuildFn 抛异常 → `ok=false` → `markFailed`，旧 front 保留。
- `stop()` 后不再接受任务，析构不悬挂。

**评审决定（版本语义）：** `ChunkManager::publish` 接受 `sourceVersion >= requestedVersion`：

```text
if sourceVersion < requestedVersion: Stale（已有更新的变化）
else: requestedVersion = max(requestedVersion, sourceVersion); 接受并交换
```

理由：快照永远基于当前 Tri-Dexel 真值构建；模型版本推进但该 Chunk 材料未变时，用更新版本构建的网格仍正确，且比请求版本更新。`AsyncChunkBuilder` 的输出只需携带 `sourceVersion`，不需要 `requestedVersion`；`consumeDirtyChunks` 语义不变。

## 12. 批次 2 测试扩展（审计 #10）

- 刀具类型：锥度刀、圆角刀、锥度圆角刀直线运动（CPU 参考 + GPU）。
- 五轴倾斜姿态、刀轴连续变化：断言走 fallback 且材料去除正确。
- 刀具进入/离开工件：ROI 裁剪、无交互/部分交互。
- 单射线多扫掠区间路径：至少一个 5 轴/非凸用例。
- X/Y GPU 采样端到端：与 CPU 参考逐像素对照。

---

# 批次 3：性能与质量

## 13. Instanced Rendering + SSBO（#2、#8）

- `WglContext` 请求 OpenGL 4.3 core；失败时回退 3.3 + 现有 UBO/合并 VBO 路径。
- 4.3 路径：
  - 刀具模板网格（顶点 + 每顶点 segmentId）上传一次，VAO/VBO/EBO 持久。
  - 位姿逆矩阵写入 SSBO（`std430 buffer PoseBlock { mat4 invPose[]; }`），母线段也写 SSBO。
  - `glDrawArraysInstanced`/`glDrawElementsInstanced`，`gl_InstanceID` 取矩阵。
  - 修正着色器按 `segmentId + instanceId` 解析求交。
- 未修正采样器同样改为 instanced；不再逐位姿展开顶点。
- 多段批处理：`SweepBatch` 是 `Pipeline` 层的**事务批量入口**，不是新的 GPU 采样器。仅在「同一刀具 + 姿态不变 + 各段刀尖位置共线且首尾相接（容差内）」时启用；把这些段的位姿拼接成一个位姿集，用一次采样（单区间 GPU 或 CPU fallback）+ 一次 `TriDexelBoolean::subtract` + 一次 version 自增完成。
  - **结果粒度（评审决定）：** 只产出所有段并集的一个 `SweepDepthResult`，不保留每段独立结果；段归属仅用于统计。减材是并集运算，逐段应用与并集一次应用对最终模型等价。
  - 合并不满足条件时由调用方逐段调用 `process()`。
  - 验收：同一组运动段「批量一次」与「逐段顺序」得到的最终 Tri-Dexel 逐射线区间一致（版本号允许不同）。
- 验收：显存/顶点数不再随位姿数线性膨胀（统计 `uploadedVertexBytes`）；多段批处理与逐段结果一致。

## 14. Chunk 尺寸基准（#9）

新可执行文件 `tests/sim/bench_chunk_size.cpp`（`add_test` 或单独 target）：

- 基准模型（立方体 + 台阶 + 孔）上扫描 `chunkSize ∈ {4,8,16,32,64}`，调用 `measureStats`，输出每档 chunk 数、空/非空数、三角形 min/max/avg、总三角形。
- 依据「单 chunk 三角形适中、总数不暴涨」选择默认值；若与现有 8 不同，更新 `ChunkManagerConfig` 默认并在设计/测试中记录依据。

## 15. 修正前后误差报告（#3）

新可执行文件 `tests/sim/bench_sweep_error.cpp`：

- 对 5 种刀具 × 直线运动，以 CPU 双精度解析求交为参考。
- 统计三组误差：离散网格采样、GPU 未修正、GPU 解析修正；输出 mean/max/P95/P99 与无效采样比例。
- 断言修正后平均误差显著低于未修正（阈值按实测设定，不放宽已有测试）。
- 生成 `docs/sim-sweep-error-report.md`（由程序打印，人工归档；不要求自动写文件）。

## 16. 部分重叠面处理（#7）

新文件：`src/Sim/Surface/prism_overlap_resolver.h/.cpp`

```cpp
struct OverlapResolveResult {
    std::vector<RawTri> faces;
    std::size_t fullyRemoved = 0;
    std::size_t fragmented = 0;
    std::vector<std::string> warnings;
};
OverlapResolveResult resolvePrismOverlaps(const std::vector<RawTri>& faces,
                                          double coplanarEps, double areaEps);
```

- 检测共面（法线夹角 + 平面距离）且投影重叠的三角面；用 Sutherland–Hodgman 在平面内裁剪。
- 完全被覆盖的面删除；部分重叠的面拆成剩余片段；保留绕序与朝外法向。
- 无法判定（数值退化/非共面相交）→ 保留原面并记 warning，不生成猜测面。
- 集成到 `DexelSurfaceReconstructor::reconstruct()`（跨方向合并后、焊接前）；`reconstructAxis` 不变。
- 测试：两个共面部分重叠三角形 → 并集面积保持且无重复覆盖；完全重合 → 去重；薄壁两侧接近但不相连 → 不被误合并。

---

# 17. 风险与缓解

| 风险 | 缓解 |
|---|---|
| `SweepDepthResult` API 变更波及所有测试 | 一次性迁移；保留 `bottomAt/topAt` 便利函数减少改动 |
| 凸性判定过严导致大量 fallback | 5 种标准刀具单测必须判凸；非凸才对；保守失败只影响性能 |
| CPU fallback 在五轴上慢 | 显式标记与统计；批次 3 的 GPU 多层/instancing 再优化 |
| 网格不闭合导致配对失败 | 记录 warning；不猜测填洞；测试覆盖 |
| SSBO 需 GL 4.3 | 回退 3.3 路径；测试在无 4.3 环境跳过 4.3 用例并保留 3.3 覆盖 |
| 部分重叠裁剪数值退化 | 退化时保留原面 + warning；测试阈值集中配置 |
| 事务复制整个 Tri-Dexel 的开销 | 先保正确性；批次 3 再考虑脏区副本 |

# 18. 留给实现者的决定

- `hitClusterEpsilon`、`tangentEpsilon`、凸性 `turnTolerance` 的具体默认值（先按上述，测试后调）。
- 批次 3 多段批处理的合并条件（ROI 重叠阈值、最大位姿数）。
- 是否在批次 3 为 CPU fallback 增加解析多根求交（当前用离散网格，精度与 GPU 未修正路径一致）。

# 19. 验收清单（批次 1 结束）

- [ ] 16 个既有测试全部通过（迁移后）。
- [ ] 新增分类器、多区间、校验、orchestrator、X/Y 测试通过。
- [ ] 5 种标准刀具 `profileConvex=true`。
- [ ] 非凸/五轴段 `fallbackUsed=true`，结果多区间正确。
- [ ] 过期/非法结果被拒绝且 model 不变。
- [ ] 一条运动段端到端：version+1、changedRays、changedRegion、dirty chunks 正确。
- [ ] 规则 #7 在代码中可追踪：不存在「恒为单区间」的常量或默认填洞路径。
