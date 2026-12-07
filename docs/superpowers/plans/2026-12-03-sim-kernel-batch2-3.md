# CAMX 仿真内核批次 2–3 实现计划（含批次 1 收尾）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 补齐方案书 §6–§18 剩余内核交付：端到端 `MotionSegmentProcessor`、异步 Chunk 重建、instanced rendering + 位姿 GPU 缓冲、多段批处理、共面重叠面处理，以及可量化的误差/Chunk 尺寸基准；全部限定 `src/Sim/` 与 `tests/sim/`。

**Architecture:** 沿用已批准设计 `docs/superpowers/specs/2026-12-03-sim-kernel-completion-design.md`。批次 1 的 Task 1–5 已落地（多区间、分类器、校验、PBO 元数据）；本计划先补 Task 5/6/7（changedRegion、orchestrator、XYZ 测试），再做批次 2（AsyncChunkBuilder + 刀具/五轴/进出件测试），最后做批次 3（instancing/SSBO、SweepBatch、重叠面、两个 bench）。

**Tech Stack:** C++17（MSVC 2022 x64）、CMake + Visual Studio 17 2022、OpenGL 3.3 core（4.3 可用时启用 SSBO）、自包含轻量测试 `tests/sim/test_runner.h`。

**Spec:** `docs/superpowers/specs/2026-12-03-sim-kernel-completion-design.md`

## Global Constraints

- 仅修改 `src/Sim/`、`tests/sim/`、`src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`；Sim 内核保持 Qt-free、OCCT-free、无第三方依赖（不引入 Eigen/OpenVDB）。
- 头文件包含约定：`#include "Sim/<目录>/<文件>.h"`。
- 所有源文件 UTF-8；MSVC 已有 `/utf-8`。
- 不得删除测试或放宽容差来“修复”算法失败（方案 §19.20）。
- 规则 #7：不得存在“恒为单区间”的常量或静默填洞路径；多区间必须显式 `fallbackUsed`。
- 容差集中在 `GeometryTolerance` 或各 `Config`，不散落魔法数。
- **不提交 git**：本会话用户未要求提交；全部改动留在工作区。
- 构建/测试命令（已存在 `build/`）：
  - 构建：`"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --parallel 8`
  - 全量：`"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release --output-on-failure`
  - 单测 exe：`build/tests/sim/Release/test_sim_<name>.exe`

## Review Focus

1. **事务原子性**：三方向任一校验失败时 `TriDexelModel` 必须逐字节不变（version 也不变）→ Task 2 拒绝路径。
2. **过期异步网格**：worker 构建期间模型版本前进，旧网格不得覆盖新 front，也不得永久卡在 Stale → Task 4。
3. **位姿缓冲不随位姿数线性膨胀**：instanced 路径的模板顶点字节数必须与位姿数无关 → Task 7。
4. **共面部分重叠**：并集面积保持、重叠区只保留一份、薄壁两侧（反向法线）不得互相删除 → Task 6。
5. **五轴/非凸回退**：姿态变化或非凸母线必须走 CPU 精确多区间且材料去除正确，不得静默单区间 → Task 2/5。

---

### Task 1: `computeChangedRegion` 变化区域 helper

**Files:**
- Create: `src/Sim/Dexel/changed_region.h`
- Create: `src/Sim/Dexel/changed_region.cpp`
- Create: `tests/sim/test_changed_region.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TriDexelModel`、`ChangedDexelRay`、`axisDepthExtent`、`changedRayWorldAabb`（`Sim/Chunk/chunk_mapping.h`）。
- Produces:
  ```cpp
  // 三方向各扫描一次深度范围后，对每条变化射线取 changedRayWorldAabb 并并集。
  // 无变化射线 / 无材料 → 空盒（min > max）。
  Aabb computeChangedRegion(const TriDexelModel& model,
                            const std::vector<ChangedDexelRay>& rays);
  ```

- [ ] **Step 1: 写失败测试 `tests/sim/test_changed_region.cpp`**

构造三方向均为 `[0,10]³` 的实心模型（每方向网格 2×2，`uMin=vMin=0`，`du=dv=5`，所有射线 `{{0,10}}`）。断言：
```cpp
CHECK(computeChangedRegion(model, {}).empty());
const Aabb a = computeChangedRegion(model, {{DexelAxis::Z, 0, 0}});
CHECK_NEAR(a.min.x, -5.0, 1e-12);
CHECK_NEAR(a.max.x, 5.0, 1e-12);
CHECK_NEAR(a.min.y, -5.0, 1e-12);
CHECK_NEAR(a.max.y, 5.0, 1e-12);
CHECK_NEAR(a.min.z, 0.0, 1e-12);
CHECK_NEAR(a.max.z, 10.0, 1e-12);
// 与 changedRayWorldAabb 手工结果逐字段一致
const Aabb b = changedRayWorldAabb({DexelAxis::Z, 0u, 0u}, model.zGrid);
CHECK(b.min.x == a.min.x && b.max.z == a.max.z);
// 三方向各一条 → 并集仍是 [以两条 X/Z 为例] 非空且包含两个源盒
CHECK(!computeChangedRegion(model, {{DexelAxis::X,0,0},{DexelAxis::Y,0,0}}).empty());
```

- [ ] **Step 2: 运行确认失败**

`cmake --build build --config Release --target test_sim_changed_region` → 编译失败（头文件/目标不存在）。

- [ ] **Step 3: 实现**

`changed_region.h/.cpp`：先对 X/Y/Z 各调用一次 `axisDepthExtent`；遍历 `rays`，按 `r.axis` 取对应网格与深度范围调 `changedRayWorldAabb`；非空则并入结果（首个赋值，其余逐字段 min/max）；空输入或全部空盒返回空盒。

- [ ] **Step 4: 注册并运行**

`tests/sim/CMakeLists.txt` 增加 target `test_sim_changed_region`（加入 `/utf-8` 列表与 `add_test(NAME sim.changed_region ...)`）。该测试 PASS，全量 PASS（20 个）。

---

### Task 2: `MotionSegmentProcessor` 端到端流水线

**Files:**
- Create: `src/Sim/Pipeline/motion_segment_types.h`
- Create: `src/Sim/Pipeline/motion_segment_processor.h`
- Create: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Create: `tests/sim/test_motion_segment_processor.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1 的 `computeChangedRegion`；`ToolPoseInterpolator::interpolate`；`computeSweptAabb`；`triDexelModelAabb`；`analyzeSweepIntervals`；`SweepDepthSampler`；`SweepGpuSampler`；`SweepGpuCorrectedSampler`；`validateSweepDepthResult`；`TriDexelBoolean::subtract`；`ChunkManager::markDirty`。
- Produces（`motion_segment_types.h`）：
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
      double samplingMs[3] = {0, 0, 0};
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
  ```
  以及 `motion_segment_processor.h`：
  ```cpp
  class MotionSegmentProcessor {
  public:
      explicit MotionSegmentProcessor(const GeometryTolerance& tol = {},
                                      const MotionSegmentOptions& options = {});

      MotionSegmentResult process(TriDexelModel& model, const ToolProfile& profile,
                                  const ToolMesh& tool, const ToolPose& start,
                                  const ToolPose& end, std::uint64_t segmentId,
                                  ChunkManager* chunks = nullptr);

      // 供 SweepBatch / 测试直接喂已离散位姿。
      MotionSegmentResult processPoses(TriDexelModel& model, const ToolProfile& profile,
                                       const ToolMesh& tool,
                                       const std::vector<ToolPose>& poses,
                                       std::uint64_t segmentId,
                                       ChunkManager* chunks = nullptr);

      MotionSegmentResult applySweepResults(TriDexelModel& model,
                                            const std::array<SweepDepthResult, 3>& results,
                                            std::uint64_t segmentId,
                                            ChunkManager* chunks = nullptr);

      bool gpuAvailable();
      SweepGpuStats gpuStats();
  };
  ```

- [ ] **Step 1: 写失败测试**

本地 helper `makeSolidCube(lo, hi, step)`（三方向实心，采样中心约定；参考 `test_chunk_manager.cpp` 的 `buildGrid/makeModel`，本文件自包含）。用例：
1. **开槽**：立方体 `[0,20]³`、`makeFlatEndProfile(6,20)`、`start={10,10,15},{0,0,1}`、`end={12,10,15},{0,0,1}`、`useGpu=false`。断言 `Applied`、`afterVersion==beforeVersion+1`、`!changedRays.empty()`、`!changedRegion.empty()`、`stats.fallback[0..2]` 全 true、`stats.fallbackReason` 不重要。
2. **无交互**：刀具 `(100,100,100)` → `NoInteraction`、version 不变、changedRays 空。
3. **五轴回退**：`start` 轴 `{0,0,1}`、`end` 轴 `{1,0,0}`、`useGpu=true` → `Applied` 且三方向 `fallback=true`。
4. **Dirty Chunk**：用例 1 传 `ChunkManagerConfig{Vec3{0,0,0},8.0,1}`，process 后 `consumeDirtyChunks()` 非空。
5. **拒绝**：CPU 采样三方向合法结果，把 X 的 `triDexelBaseVersion` 改为 `model.version-1`；`applySweepResults` → `Rejected`，且 model 三方向 `rays` 与 `version` 全部不变。

- [ ] **Step 2: 运行确认失败**

`--target test_sim_motion_segment_processor` → 编译失败（类型不存在）。

- [ ] **Step 3: 实现 `processPoses` 采样阶段**

1. 空 poses → `NoInteraction`。
2. `swept = computeSweptAabb(tool.bounds, poses, options.sweptAabbMargin)`；`roi = swept ∩ triDexelModelAabb(model)`；空 → `NoInteraction`（version 不变）。
3. `analysis = analyzeSweepIntervals(profile, poses)`；`subdivide = roi` 按 `options.roiMargin` 外扩后与模型 AABB 再交（`computeSweepRoi` 本身有 margin，传原 roi 即可）。
4. 三方向循环：
   - `useGpuPath = analysis.singleIntervalProven && options.useGpu`。
   - `useGpuPath` 时：若 `preferAnalyticCorrection && corrected.available() && profile.segments.size()<=8 && poses.size()<=64` → `SweepGpuCorrectedSampler::sample`；否则 `SweepGpuSampler::sample`；结果为空（`rays` 全空）或 `validateSweepDepthResult` 失败 → CPU fallback 重采并 `fallbackUsed=true`。
   - 否则 `SweepDepthSampler::sample`，`fallbackUsed=true`、`fallbackReason=analysis.reason`（空则 `"gpu disabled"`）。
   - 所有路径写 `motionSegmentId=segmentId`、`triDexelBaseVersion=model.version`。
   - `std::chrono::steady_clock` 填 `samplingMs[axis]`、`gpuPath/fallback`。
5. 转调 `applySweepResults`。

- [ ] **Step 4: 实现 `applySweepResults` 事务阶段**

1. 三方向逐项 `validateSweepDepthResult(result[i], model.grid(axis_i), model.version, tol_)` 存入 `validation[i]`；任一 `!ok` → `Rejected`，`message` 拼首个 error，model 不变。
2. 构造 `TriDexelModel sweepModel`，`sweepModel.grid(a) = results[i].toSweepGrid(model.grid(a), tol_)`。
3. `TriDexelBoolean(tol_).subtract(model, sweepModel)`；`!ok` → `Error`。
4. `computeChangedRegion(model, changedRays)`；`chunks` 非空 → `chunks->markDirty(model, changedRays, model.version)`。
5. `stats.changedRayCount/dirtyChunkCount`；返回 `Applied`。
6. 整个 `process*` 用 `try/catch(const std::exception&)` 转 `Error`。

`process()` = `interpolate(start,end,options.interpolation)` 后转调 `processPoses`。

- [ ] **Step 5: 注册、构建、运行**

全量 PASS（21 个）。

---

### Task 3: X/Y/Z 三方向扫掠采样端到端测试

**Files:**
- Create: `tests/sim/test_sweep_axis_xyz.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SweepDepthSampler`、`SweepGpuSampler`、`makeFlatEndProfile`、`revolveProfile`、`axisProjection`、`computeSweepRoi`。

- [ ] **Step 1: 写测试**

平底刀 `D=10, L=20`、单位姿 `makeToolPose({0,0,0},{0,0,1})`、`ToolMesh = revolveProfile(profile,48,1)`、`swept = mesh.bounds`：
- **Z**：网格 11×11，`uMin=vMin=-5, du=dv=1`；射线 `(x=0,y=0)` → `intervalsAt` 单区间 `[0,20]`（容差 1e-6）。
- **X**：网格 u=Y、v=Z，11×21，`uMin=-5, vMin=0`；`(y=0,z=5)` → `[-5,5]`。
- **Y**：网格 u=X、v=Z，11×21，`uMin=-5, vMin=0`；`(x=0,z=5)` → `[-5,5]`。
- helper：`px = (worldU - result.uMin)/result.du - result.u0`，`py` 同理（`worldU=worldComp(p,uAxis)`）。
- 若 `SweepGpuSampler::available()`：同参数再采样，逐覆盖像素比较 `bottomAt/topAt` 差 ≤ 1e-3，覆盖集合一致（允许 GPU 边界 1 像素差异：比较交集）。

- [ ] **Step 2: 注册、构建、运行**

新 target `test_sim_sweep_axis_xyz`；PASS；全量 PASS（22 个）。

---

### Task 4: `AsyncChunkBuilder` 异步网格重建

**Files:**
- Create: `src/Sim/Chunk/async_chunk_builder.h`
- Create: `src/Sim/Chunk/async_chunk_builder.cpp`
- Create: `tests/sim/test_async_chunk_builder.cpp`
- Modify: `src/Sim/Chunk/chunk_manager.cpp`（`publish` 版本语义）
- Modify: `tests/sim/test_chunk_manager.cpp`（补 version 语义用例）
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct ChunkBuildOutput {
      ChunkCoord coord;
      ChunkMesh mesh;
      std::uint64_t sourceVersion = 0;
      bool ok = true;
      std::string error;
  };
  struct AsyncChunkConfig { int workerCount = 2; std::size_t maxPending = 1024; };

  class AsyncChunkBuilder {
  public:
      explicit AsyncChunkBuilder(std::function<ChunkMesh(const ChunkSnapshot&)> rebuildFn,
                                 const AsyncChunkConfig& cfg = {});
      ~AsyncChunkBuilder();
      bool submit(ChunkSnapshot snapshot);
      std::vector<ChunkBuildOutput> tryCollect();
      std::vector<ChunkBuildOutput> waitCollect(std::uint64_t timeoutMs);
      void waitIdle();
      std::size_t pending() const;
      void stop();
  };
  ```
- 修改 `ChunkManager::publish`（设计 §11 评审决定）：
  ```text
  if sourceVersion < requestedVersion: state=Dirty; return Stale
  else: requestedVersion = max(requestedVersion, sourceVersion); 接受并交换
  ```

- [ ] **Step 1: 写失败测试 `test_async_chunk_builder.cpp`**

用 `std::function` 返回一个固定 3 顶点网格（可加 `sleep_for(1ms)` 制造并发）。断言：
1. 提交 8 个不同 `coord`（snapshot 可用 `createChunkSnapshot(cube, coord, ...)`），`waitCollect(2000)` 收齐 8 个、`ok`、`sourceVersion` 等于快照版本、`waitIdle()` 后 `pending()==0`。
2. `rebuildFn` 抛 `std::runtime_error` → 对应输出 `ok=false` 且 `error` 非空，其它仍成功。
3. `config.maxPending=1`：提交第 2 个时（不消费）返回 false（或阻塞后成功——实现选“阻塞直到有空位”，测试接受 true；选“立即 false”，测试断言 false。**实现选：阻塞直到空位**，测试断言两个都 true 且 `waitCollect` 收齐 2 个）。
4. `stop()` 后 `submit` 返回 false；析构不悬挂（测试正常退出）。
5. `test_chunk_manager.cpp` 增加：`requestedVersion=5` 时 `publish(mesh, sourceVersion=7)` → `Accepted`，`find(...)->requestedVersion==7`，随后 `markUploaded(7)` → Clean。

- [ ] **Step 2: 运行确认失败**

编译失败（头文件不存在）。

- [ ] **Step 3: 实现**

`std::thread` worker 池 + `std::mutex` + `std::condition_variable`：
- `submit` 在 `mu_` 下等待 `queue_.size() < maxPending && !stopping_`，入队 `snapshot`，`notify_one`。
- worker：等待任务 → 拷出 snapshot → 解锁 → `try { rebuildFn(snap) } catch` → 加锁写 `results_` → `notify_all`（用于 `waitCollect`）。
- `tryCollect` 交换 `results_`；`waitCollect` 等待 `results_` 非空或超时；`waitIdle` 等待 `pending_==0`。
- `stop`：置 `stopping_`，`join` 所有线程；幂等。

- [ ] **Step 4: 注册、构建、运行**

新 target `test_sim_async_chunk_builder`；PASS；全量 PASS（23 个）。

---

### Task 5: 刀具类型 / 五轴 / 进出件扫掠测试（审计 #10）

**Files:**
- Create: `tests/sim/test_sweep_tool_types.cpp`
- Create: `tests/sim/test_sweep_five_axis.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SweepDepthSampler`、`AnalyticSweepDepthSampler`、`ToolProfile` 工厂、`revolveProfile`、`analyzeSweepIntervals`、`MotionSegmentProcessor`。

- [ ] **Step 1: 写 `test_sweep_tool_types.cpp`**

对 `makeBallEndProfile / makeCornerRadiusProfile / makeTaperProfile / makeTaperCornerProfile`，单位姿 Z 向、网格 21×21 `du=dv=0.5`、`uMin=vMin=-5`：
- 覆盖中心像素，断言 `AnalyticSweepDepthSampler` 与 `SweepDepthSampler` 的 `bottomAt/topAt` 差 ≤ 0.05 mm（离散网格弦误差上限）。
- 断言分类器 `isProfileConvex(profile) == true`。
- 刀具进入/离开：位姿平移到 `x=100`（远离网格）→ 结果 `rays` 全空；平移到 `x=4.9` → 覆盖像素数明显小于中心位姿（ROI 只覆盖部分）。

- [ ] **Step 2: 写 `test_sweep_five_axis.cpp`**

- 倾斜姿态（`toolAxis={1,0,1}` 归一化、tip=0）单姿态：分类器 `singleIntervalProven=false`（旋转/倾斜？单姿态 axis 一致；这里用两姿态 `{0,0,1}`→`{1,0,1}` 使 `orientationConstant=false`）；CPU 采样覆盖非空、无崩溃。
- 连续刀轴变化（5 个位姿绕 Y 轴 0→45°）：`MotionSegmentProcessor{useGpu=true}` 处理 `applySweepResults` 路径（直接喂 CPU 结果）→ `fallbackUsed[axis]` 为 true；`Applied`。
- 刀具从工件外进入并退出：模型 `[0,20]³`，`start tip=(-10,10,10)`、`end=(10,10,10)`，平底刀 → `Applied`；只去除进入路径覆盖区域（用 `changedRegion.min.x < 0.5` 与 `changedRegion.max.x <= 10.5` 近似断言）。

- [ ] **Step 3: 注册、构建、运行**

两个新 target；PASS；全量 PASS（25 个）。

---

### Task 6: 共面部分重叠面处理（Phase 4 交付项）

**Files:**
- Create: `src/Sim/Surface/prism_overlap_resolver.h`
- Create: `src/Sim/Surface/prism_overlap_resolver.cpp`
- Create: `tests/sim/test_prism_overlap_resolver.cpp`
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.cpp`（跨方向合并后、焊接前调用）
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct PrismTriangle { Vec3 a, b, c; };

  struct OverlapResolveResult {
      std::vector<PrismTriangle> faces;
      std::size_t fullyRemoved = 0;
      std::size_t fragmented = 0;
      std::vector<std::string> warnings;
  };

  // faces 按输入顺序处理：第 i 个面减去所有 j<i 的共面同向面，保证并集内每个点只保留
  // 一份（前序面优先）。反向法线 / 非共面 → 保留并可选 warning。
  OverlapResolveResult resolvePrismOverlaps(const std::vector<PrismTriangle>& faces,
                                            double coplanarEps, double areaEps);
  ```

- [ ] **Step 1: 写失败测试**

单位面（+Z）：
1. 完全重合两个三角形 → 输出 1 个（`fullyRemoved==1`），面积 = 原面积。
2. 部分重叠（第二个顶点落在第一个内部）→ 输出 ≥3 个（`fragmented==1`），总面积 ≈ `area(A∪B)`（±1e-6），且输出面之间互不重叠（对每个输出面质心检查只被一个输出面包含）。
3. 共面但反向法线（薄壁两侧）→ 两个都保留。
4. 非共面（平行偏移 1e-3 > coplanarEps）→ 两个都保留。
5. 退化三角形（面积 0）→ 丢弃，不计 fragmented。

- [ ] **Step 2: 运行确认失败**

编译失败（头文件不存在）。

- [ ] **Step 3: 实现**

- 平面判定：两三角形单位法线点积 ≥ `1-coplanarEps` 且任一点到另一平面距离 ≤ `coplanarEps`。
- 建立平面内 2D 基（取法线最小分量轴构造正交基），把三角形投影成 2D 凸多边形。
- 对第 i 个面：`polys={Ai}`；对每个 `j<i` 共面同向：`polys = { p \ B_j }`，其中 `p \ B_j` 用「对 B 每条边依次取外侧半平面片段」算法（最多 3 片凸多边形）；面积 ≤ `areaEps` 的片段丢弃。
- 输出：每个 fragment 扇形三角化回 3D；若绕向与输入法线相反则交换顶点；`fullyRemoved` 统计原面被减为空；`fragmented` 统计输出片段数 >1 的原面。
- 非共面 / 反向 → 原样保留，不 warning（合法邻面）。

- [ ] **Step 4: 集成**

`dexel_surface_reconstructor.cpp`：把内部 `RawTri` 改为 `PrismTriangle`；`reconstruct()` 在 `all` 之后调用 `resolvePrismOverlaps(all, tol_.vertexWeldEpsilon, tol_.degenerateTriangleArea)`，用 `res.faces` 焊接；`reconstructAxis` 不调用（单方向 cap 不重叠）。把 `OverlapResolveResult::warnings` 追加到 `ReconstructionResult::warnings`。

- [ ] **Step 5: 注册、构建、运行**

新 target `test_sim_prism_overlap_resolver`；PASS；原有 `test_sim_surface_reconstruction` 仍 PASS；全量 PASS（26 个）。

---

### Task 7: Instanced Rendering + 位姿 GPU 缓冲（SSBO / 3.3 fallback）

**Files:**
- Modify: `src/Sim/Sweep/gl_wgl.h`、`src/Sim/Sweep/gl_wgl.cpp`
- Modify: `src/Sim/Sweep/sweep_shaders.h`
- Modify: `src/Sim/Sweep/sweep_corrected_shaders.h`
- Modify: `src/Sim/Sweep/sweep_gpu.h`、`src/Sim/Sweep/sweep_gpu.cpp`
- Modify: `src/Sim/Sweep/sweep_gpu_corrected.h`、`src/Sim/Sweep/sweep_gpu_corrected.cpp`
- Create: `tests/sim/test_sweep_instancing.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- `WglContext` 新增：
  ```cpp
  int contextMajor() const; int contextMinor() const;
  bool supportsSsbo() const; // 上下文 >= 4.3
  ```
  构造时先尝试 4.3 core，失败回退 3.3 core；仍失败则 `valid()==false`。
- `GlProc` 新增函数指针并 LOAD：
  `glDrawElementsInstanced`、`glDrawArraysInstanced`、`glVertexAttribDivisor`。
  新增常量：`GL_SHADER_STORAGE_BUFFER 0x90D2`。
- `SweepGpuStats` 新增：
  ```cpp
  std::size_t templateVertexBytes = 0; // 模板网格顶点字节数（与位姿数无关）
  std::size_t instanceCount = 0;
  std::size_t drawCalls = 0;
  bool ssboPath = false;
  bool instanced = false;
  ```
  `sweep_gpu.h` 的 `SweepGpuStats` 与 corrected 各返回同一结构（corrected 的 `stats()` 新增）。
- `SweepGpuCorrectedSampler::stats()` 新增。

- [ ] **Step 1: 写失败测试 `test_sweep_instancing.cpp`**

平底刀 `D=6, L=20`、8 个沿 X 平移的位姿、Z 网格。若 GPU 不可用 → 仅断言 `available()==false` 后返回（保持现有跳过策略）。可用时：
```cpp
SweepGpuSampler s(tol);
auto r = s.sample(DexelAxis::Z, grid, swept, tool, poses, {});
SweepGpuStats st = s.stats();
CHECK(st.instanced);
CHECK(st.instanceCount == poses.size());
CHECK(st.templateVertexBytes > 0);
CHECK(st.templateVertexBytes < 4 * tool.mesh.vertices.size() * sizeof(float) * 8); // 不随 8 位姿线性膨胀
CHECK(st.drawCalls <= 2);
// 结果仍与 CPU 一致（复用 test_sweep_gpu 的逐像素比较逻辑，容差 1e-3）
```
再对 `SweepGpuCorrectedSampler` 重复一次（同样断言 `instanced`、`instanceCount`）。

- [ ] **Step 2: 运行确认失败**

编译失败（`WglContext::supportsSsbo` / `stats` 不存在）。

- [ ] **Step 3: GL 基础设施**

- `gl_wgl.*`：4.3/3.3 两次 `wglCreateContextAttribsARB`；保存实际版本；`supportsSsbo()` 返回 `major>4 || (major==4&&minor>=3)`。
- `GlProc` 增加并加载上表 3 个函数；`allLoaded()` 自动覆盖。
- 常量 `GL_SHADER_STORAGE_BUFFER`。

- [ ] **Step 4: 未修正采样器改为 instanced**

`SweepGpuSampler::Impl`：
- 持久 `templateVao/vbo/ibo`、`instanceVbo`、`poseSsbo`（4.3）。
- 模板缓冲 = 刀具局部顶点（3 float）+ 索引；按 `(vertexCount, triangleCount)` 变化时 `bufferData` 更新，否则复用。
- 每次 submit：位姿矩阵上传到 `instanceVbo`（4 个 vec3/vec4 列属性，divisor=1）或 `poseSsbo`（4.3）。
- `glDrawElementsInstanced(GL_TRIANGLES, indexCount, GL_UNSIGNED_INT, nullptr, poses.size())`，两次 pass（Bottom/Top）。
- `stats.templateVertexBytes = vertexCount*3*sizeof(float)`、`instanceCount=np`、`drawCalls=2`、`ssboPath=supportsSsbo`、`instanced=true`。

顶点着色器（`sweep_shaders.h`）：
- 3.3 版：`in vec3 aPos; in mat4 aPose;`（4 个 location 1–4 列），`vWorld = aPose * vec4(aPos,1)`。
- 4.3 版（`#version 430`）：`buffer PoseBlock { mat4 pose[]; };`，`vWorld = pose[gl_InstanceID] * vec4(aPos,1)`。按 `supportsSsbo()` 选择源字符串（新增 `kSweepVertexShaderSsbo`）。

- [ ] **Step 5: 修正采样器改为 instanced**

- 模板顶点 = `(pos.xyz, segId)`，索引 = 原三角形索引；segment 仍用 std140 UBO（3.3 兼容）。
- 位姿逆矩阵：4.3 → SSBO `buffer PoseBlock { mat4 invPose[]; }`；3.3 → 4 个 instanced mat4 列属性。
- 片元着色器：SSBO 版 `invPose[gl_InstanceID]`；3.3 版由顶点着色器计算 `oTool` 并 `flat out` 传递（或直接把逆矩阵 4 列作为 `flat out`，片元重建射线）。**选**：顶点着色器把世界位置 `vWorld` 与 `vToolPos`（`invPose * vWorld`）传给片元；片元用 `vToolPos` 作为射线起点、`invPose * dir` 作为方向——避免在片元里从实例矩阵取列。
- 两次 pass + 同步 `glReadPixels`（保持 corrected 同步路径）。
- 统计同未修正。

- [ ] **Step 6: 注册、构建、运行**

新 target `test_sim_sweep_instancing`；PASS；`test_sim_sweep_gpu` / `test_sim_sweep_gpu_corrected` 仍 PASS；全量 PASS（27 个）。

---

### Task 8: 多运动段批处理 `SweepBatch`（审计 #8）

**Files:**
- Create: `src/Sim/Pipeline/sweep_batch.h`
- Create: `src/Sim/Pipeline/sweep_batch.cpp`
- Create: `tests/sim/test_sweep_batch.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct SweepBatchSegment { ToolPose start; ToolPose end; };

  struct SweepBatchResult {
      bool merged = false;
      MotionSegmentResult result;
      std::string reason; // 未合并原因
  };

  class SweepBatch {
  public:
      // 连续段可合并条件：同一 API 调用中，相邻段 end→next start 位置差 ≤ joinEps、
      // 刀轴夹角 ≤ angleEps，且所有刀尖共线（方向差 ≤ dirEps）。
      static bool canMerge(const SweepBatchSegment& a, const SweepBatchSegment& b,
                           double joinEps = 1e-6, double angleEps = 1e-6);

      // 合并条件满足时：逐段插值 → 去重接缝首点 → processPoses 一次（一次布尔、一次版本自增）。
      // 不满足则返回 merged=false（调用方逐段 process）。
      SweepBatchResult process(MotionSegmentProcessor& proc, TriDexelModel& model,
                               const ToolProfile& profile, const ToolMesh& tool,
                               const std::vector<SweepBatchSegment>& segments,
                               std::uint64_t firstSegmentId,
                               ChunkManager* chunks = nullptr);
  };
  ```

- [ ] **Step 1: 写失败测试**

立方体 `[0,20]³`、平底刀、两段连续同向 X 向切削 `(8,10,15)→(10,10,15)`、`(10,10,15)→(12,10,15)`、`useGpu=false`：
1. `canMerge` 两段 → true；把第二段 start 改 `(10.1,10,15)` → false；把第二段轴改 `{1,0,0}` → false。
2. `process` 合并 → `merged=true`，version 只 +1。
3. **等价性**：同输入复制一份模型逐段 `proc.process(...)` 两次；比较合并与逐段结果的每个方向每条射线 `intervalsEqual(..., 1e-9)`（version 允许不同）。
4. 段列表为空 → `merged=false`。

- [ ] **Step 2: 运行确认失败**

编译失败。

- [ ] **Step 3: 实现**

- `canMerge`：`(a.end.tipPosition - b.start.tipPosition).length() <= joinEps`；`acos(clamp(axisA·axisB)) <= angleEps`；两段位移方向夹角 ≤ `dirEps`（零位移段视为可合并）。
- `process`：检查相邻所有段；全部可合并才继续。逐段 `ToolPoseInterpolator::interpolate`，拼接时跳过后续段的首位姿（与上一段末位姿重复）。调用 `proc.processPoses(model, ..., poses, firstSegmentId, chunks)`。
- 不合并时 `result.status=Error` 不适用：返回 `merged=false` 且 `result` 默认。

- [ ] **Step 4: 注册、构建、运行**

新 target `test_sim_sweep_batch`；PASS；全量 PASS（28 个）。

---

### Task 9: 修正前后误差报告 `bench_sweep_error`

**Files:**
- Create: `tests/sim/bench_sweep_error.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SweepDepthSampler`、`AnalyticSweepDepthSampler`、`SweepGpuSampler`、`SweepGpuCorrectedSampler`、5 种刀具工厂。

- [ ] **Step 1: 写 bench**

对 5 种刀具（平底/球头/圆角/锥度/锥度圆角），单位姿 `{0,0,0},{0,0,1}`，Z 网格 `41×41, du=dv=0.25, uMin=vMin=-5`，`swept=mesh.bounds`：
- 参考 = `AnalyticSweepDepthSampler` 的 `bottomAt/topAt`。
- 对照三组：`discrete`（`SweepDepthSampler`）、`gpuUncorrected`（可用时）、`gpuCorrected`（可用时）。
- 统计每组的 `mean / max / p95 / p99` 绝对深度误差（仅双方都有覆盖的像素）与无效采样比例；打印 markdown 表到 stdout。
- 断言：`discrete` 平均误差 ≤ 0.05 mm；`gpuCorrected` 平均误差 ≤ `gpuUncorrected` 平均误差（若 GPU 不可用则跳过该断言，打印 skip）。
- 返回 `reportAndExit()`。

- [ ] **Step 2: 注册、运行**

新 target `bench_sweep_error`；作为普通可执行文件加入 `add_test(NAME sim.bench_sweep_error ...)`（运行时间应 < 2 s；若 GPU 不可用也不失败）。全量 PASS（29 个）。

---

### Task 10: Chunk 尺寸基准 `bench_chunk_size`

**Files:**
- Create: `tests/sim/bench_chunk_size.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `ChunkManager::measureStats`、`TriDexelModel`、`makeFlatEndProfile`（可选）。

- [ ] **Step 1: 写 bench**

构造基准模型：立方体 `[0,32]³`（采样步长 1），并在 `[8,24]×[8,24]×[16,32]` 挖一个台阶（用区间构造：该区域的 Z 向 begin 提到 16；X/Y 向对应深度区间切分——可直接用解析区间函数，按区域返回 1 或 2 个区间）。
对 `chunkSize ∈ {4,8,16,32,64}`：
- 调用 `ChunkManager(ChunkManagerConfig{{0,0,0}, size, 1}).measureStats(model)`；
- 打印表：chunkSize / chunkCount / nonEmptyChunks / totalTriangles / minTriangles / maxTriangles / avg。
- 断言：所有档位 `chunkCount>0`、`nonEmptyChunks>0`；`chunkSize` 增大时 `chunkCount` 单调不增。
- 末尾打印当前默认 `chunkSize=8` 的统计，供人工归档到 `docs/sim-chunk-size-report.md`（程序不自动写文件）。

- [ ] **Step 2: 注册、运行**

新 target `bench_chunk_size` + `add_test(NAME sim.bench_chunk_size ...)`；PASS；全量 PASS（30 个）。

---

## 自审记录（写完计划后）

- **Spec 覆盖**：设计 §11 AsyncChunkBuilder → Task 4；§12 测试扩展 → Task 3/5；§13 instancing/SSBO/批处理 → Task 7/8；§14 Chunk 基准 → Task 10；§15 误差报告 → Task 9；§16 重叠面 → Task 6；设计 §9 orchestrator → Task 2；§10 批次 1 测试 → Task 1/2/3。无遗漏。
- **类型一致**：`MotionSegmentResult` 在 Task 2 定义、Task 8 复用；`SweepGpuStats` 扩字段在 Task 7 定义、Task 2 的 `gpuStats()` 直接返回；`PrismTriangle` 在 Task 6 定义并被重构器使用。
- **Review Focus 对应**：1→Task 2 用例 5；2→Task 4 用例 5 + AsyncChunkBuilder 版本；3→Task 7 断言；4→Task 6 用例 2/3；5→Task 2/5。
- **比例**：计划以接口/断言为主，未转写实现函数体；复杂算法（重叠面差集、instanced 着色器双版本）只给算法要点。
