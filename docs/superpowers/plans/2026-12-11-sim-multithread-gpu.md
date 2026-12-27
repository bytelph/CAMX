# CAMX 仿真多线程与 GPU 加速实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按执行模式拆分关键路径：只看最终结果时用「全员并行采样 → 射线区间并集 → 一次并行布尔 → 全员并行重建」；看逐段动画时用「高优先级扫掠/布尔 + 低优先级 Chunk 重建」的统一优先级线程池。稳态 CPU 利用率 80%–92%，FinalOnly S 0.5 mm ≤1.3 s、Animated S 0.5 mm ≤1.8 s、NC 200 块 FinalOnly ≤1.6 s。

**Architecture:** 一个 `TaskPool`（High：采样/校验/布尔；Low：Chunk 重建）取代固定双池。FinalOnlyBatch 利用减材单调性把多段扫掠并成 `SweepMask` 后只做一次布尔；AnimatedPipeline 保留逐段语义，段内按射线行并行、段间串行，重建任务填满空闲核。整条扫掠体只作为经校验的可选快路径，默认逐段并行采样 + 区间并集。

**Tech Stack:** C++17（MSVC 2022 x64）、CMake（VS 17 2022 生成器）、OpenGL/WGL（GPU 采样）、自包含测试（`tests/sim/test_runner.h`）。

**Spec:** `docs/superpowers/specs/2026-12-11-sim-parallelization-design.md`

## Global Constraints

- `Sim` 保持 Qt-free / OCCT-free / 无第三方库；GUI 改动只放 `src/Gui/`。
- 并行分区结果必须与串行逐字节一致（同输入、同遍历顺序）：射线区间、Chunk 网格、changed rays。
- FinalOnlyBatch 的并集结果与逐段串行结果在 `GeometryTolerance.intervalMergeEpsilon` 内一致；
  整条扫掠体快路径必须通过与逐段并集的对比测试才允许启用。
- 减材单调性：只允许 `M \ ∪Vi`，不引入任何增材；多刀/多操作可并集。
- `TriDexelModel` 只由仿真编排线程修改；快照必须在下一段修改前完成。
- `ChunkManager::publish/markUploaded/markFailed` 只由仿真编排线程调用。
- WGL/OpenGL 上下文只在其创建线程使用；GPU 调用不得跨线程。
- 线程池禁止嵌套 `parallelFor`；所有线程析构必须 join；Low 队列有界。
- 不改几何语义、容差、单位；不把相机/LOD 烘焙进缓存网格。
- 构建命令（已验证）：
  - 单目标：`"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_<name>`
  - 单测试：`build/tests/sim/Release/test_sim_<name>.exe`
  - 全量：`"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release --output-on-failure`
- 每个任务结束必须相关测试通过后提交；提交信息 `perf(sim): ...` 或 `feat(sim): ...`。

## 基线（本机 i7-12700KF / 20 逻辑核 / GT 730，HEAD 实测）

| 基准 | 当前 |
|---|---|
| S 件 1.0 mm，60 段 | 1253 ms（Chunk 重建 66.5%，采样 26.6%，合并 5.7%） |
| S 件 0.5 mm，60 段 | 5301 ms（Chunk 重建 78.2%，采样 16.6%，合并 5.1%） |
| NC 200 块 1.0 mm | sim 1410 ms + rebuild 1840 ms；采样 770 ms、布尔 300 ms |
| 初始毛坯重建（并行 8 worker） | 408 / 1350 ms（1.0 / 0.5 mm） |

验收硬指标：

| 模式 | 指标 | 实测（2026-12-14） |
|---|---|---|
| FinalOnly S 0.5 mm | ≤1300 ms | 399 ms，逻辑 0.78 / 物理 1.00 |
| FinalOnly S 1.0 mm | ≤700 ms | 283 ms，逻辑 0.71 / 物理 1.00 |
| Animated S 0.5 mm | ≤1800 ms | 281 ms，逻辑 0.52 / 物理 0.87 |
| Animated S 1.0 mm | ≤450 ms | 142 ms，逻辑 0.52 / 物理 0.87 |
| NC 200 块，FinalOnly | ≤1600 ms | 1950 ms；33 mm 按组 GPU + PBO 异步 |
| 稳态 CPU 利用率 | 逻辑仅回归；物理核 ≥0.85 | FinalOnly 物理 1.00；Animated 物理 0.87/0.87 |
| 峰值内存 | ≤1.10× 基线；SweepMask 默认 256 MB 地板 | 掩码超限回退 |

> **实施进度：** Task 0–8、10 已完成；Task 9（GPU 异步 PBO）与 Task 11（连续扫掠
> GPU 光栅化）未实施，保持默认关闭；Task 12 验收记录见 Spec §8。

## Review Focus

1. **批量与逐段最终结果不一致**：并集掩码、整条扫掠体快路径都必须与逐段串行结果对比 → Task 4、5 的等价性测试。
2. **整条扫掠体自交/内部面/顶部开放**：配对错误或漏材料时必须回退逐段并集 → Task 5、11 的回退测试。
3. **SweepMask 内存与批次边界**：多刀并集、跨批次并集、内存超限回退 → Task 4、5 的内存/边界测试。
4. **AnimatedPipeline 的版本/暂停/取消**：旧结果不得发布，后台任务不得 use-after-free → Task 6 的 stop/析构与 stale 测试。
5. **GPU 单区间假设被打破**：整条路径/环槽出现多区间时 GPU min/max 会连空隙；必须回退 CPU → Task 9、11 的多区间测试。
6. **优先级饥饿**：High 任务不得被 Low 长期阻塞；Low 不得因 High 永不完成 → Task 1、12 的压力测试与利用率记录。

---

### Task 0: 进程 CPU 利用率度量与基准输出

**Files:**
- Create: `src/Sim/Common/process_cpu_meter.h`
- Create: `src/Sim/Common/process_cpu_meter.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `tests/sim/test_process_cpu_meter.cpp`
- Modify: `tests/sim/CMakeLists.txt`
- Modify: `tests/sim/bench_s_pipeline.cpp`
- Modify: `tests/sim/bench_nc_milling.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace camx::sim {
  class ProcessCpuMeter {
  public:
      void start();
      double utilization() const; // 未 start 或平台不支持返回 0
      static unsigned logicalProcessorCount();
  private:
      std::uint64_t startKernel100ns_ = 0, startUser100ns_ = 0;
      std::chrono::steady_clock::time_point startWall_{};
      bool started_ = false;
  };
  }
  ```
- 口径：`Δ(内核+用户时间) / (Δ墙钟 × logicalProcessorCount())`。

- [ ] **Step 1: 写失败测试 `test_process_cpu_meter.cpp`**

```cpp
#include "Sim/Common/process_cpu_meter.h"
#include "test_runner.h"
#include <chrono>

int main() {
    using namespace camx::sim;
    CHECK(ProcessCpuMeter::logicalProcessorCount() >= 1u);
    ProcessCpuMeter m;
    CHECK(m.utilization() == 0.0);
    m.start();
    const auto t0 = std::chrono::steady_clock::now();
    volatile double x = 0.0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(30))
        x += 1.0;
    const double u = m.utilization();
    CHECK(u > 0.0);
    CHECK(u <= 1.5 * static_cast<double>(ProcessCpuMeter::logicalProcessorCount()));
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_process_cpu_meter`
Expected: 编译失败（头文件不存在）。

- [ ] **Step 3: 实现**

Windows 用 `GetProcessTimes(GetCurrentProcess(), ...)`；非 Windows 返回 0。`logicalProcessorCount()` 用 `hardware_concurrency()`，为 0 时返回 1。

- [ ] **Step 4: 基准机器可读输出**

`bench_s_pipeline.cpp` 在 60 段循环前后统计，并分别输出：
```cpp
PERF_S_CPU_UTIL=... PERF_S_WALL_MS=... PERF_S_LOGICAL=...
```
增加可选参数 `[workers]`（默认 `hc-1`）与 `[finalOnly]`（0/1），供 Task 7 后对比两种模式。
`bench_nc_milling.cpp` 增加可选参数 `[finalOnlyBatch=1]`（传给 `NcMillingJob`），输出：
```cpp
PERF_NC_CPU_UTIL=... PERF_NC_SIM_MS=... PERF_NC_REBUILD_MS=...
```

- [ ] **Step 5: 运行测试与基准**

Run:
```bash
"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R sim.process_cpu_meter --output-on-failure
build/tests/sim/Release/bench_s_pipeline.exe 0.5
```
Expected: PASS；出现 `PERF_S_*`，记录当前值。

- [ ] **Step 6: 提交**

```bash
git add src/Sim/Common/process_cpu_meter.h src/Sim/Common/process_cpu_meter.cpp \
        src/Sim/CMakeLists.txt tests/sim/test_process_cpu_meter.cpp tests/sim/CMakeLists.txt \
        tests/sim/bench_s_pipeline.cpp tests/sim/bench_nc_milling.cpp
git commit -m "perf(sim): add CPU utilization meter and mode-aware bench output"
```

---

### Task 1: 统一优先级任务池 `TaskPool`

**Files:**
- Create: `src/Sim/Common/task_pool.h`
- Create: `src/Sim/Common/task_pool.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `tests/sim/test_task_pool.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  namespace camx::sim {
  enum class TaskPriority { High, Low };

  class TaskPool {
  public:
      explicit TaskPool(unsigned workerCount = std::thread::hardware_concurrency(),
                        std::size_t maxLowPending = 64);
      ~TaskPool();
      TaskPool(const TaskPool&) = delete;
      TaskPool& operator=(const TaskPool&) = delete;

      unsigned workerCount() const;
      // High 同步区间任务：调用线程执行一段；全部完成后返回；异常重抛。
      // 禁止在 rangeFn 内再次调用 parallelFor。
      void parallelFor(int begin, int end, const std::function<void(int, int)>& rangeFn);

      // Low 后台任务：队列满阻塞；已停止返回 false。
      bool submitLow(std::function<void()> fn);

      std::size_t highPending() const;
      std::size_t lowPending() const;
      void waitLowIdle();
      void stop();
  };
  }
  ```
- 语义：worker 先取 High 再取 Low；`parallelFor` 的分段覆盖恰好一次；Low 队列上限 `maxLowPending`；析构执行完已提交任务后 join。

- [ ] **Step 1: 写失败测试**

```cpp
#include "Sim/Common/task_pool.h"
#include "test_runner.h"
#include <atomic>
#include <chrono>
#include <vector>

int main() {
    using namespace camx::sim;
    {
        TaskPool pool(4, 8);
        std::vector<std::atomic<int>> hit(10000);
        pool.parallelFor(0, 10000, [&](int b, int e) {
            for (int i = b; i < e; ++i) hit[i].fetch_add(1);
        });
        for (auto& h : hit) CHECK(h.load() == 1);
    }
    {
        TaskPool pool(2, 4);
        std::atomic<int> lowRan{0};
        for (int i = 0; i < 4; ++i)
            CHECK(pool.submitLow([&] { lowRan.fetch_add(1); }));
        bool threw = false;
        try {
            pool.parallelFor(0, 100, [&](int b, int e) {
                for (int i = b; i < e; ++i)
                    if (i == 50) throw std::runtime_error("boom");
            });
        } catch (const std::runtime_error&) { threw = true; }
        CHECK(threw);
        pool.waitLowIdle();
        CHECK(lowRan.load() == 4);
    }
    {
        TaskPool pool(2, 4);
        std::atomic<int> lowRan{0};
        for (int i = 0; i < 4; ++i)
            pool.submitLow([&] { lowRan.fetch_add(1); });
        std::atomic<int> highRan{0};
        pool.parallelFor(0, 2, [&](int, int) { highRan.fetch_add(1); });
        pool.waitLowIdle();
        CHECK(highRan.load() == 2);
        CHECK(lowRan.load() == 4);
    }
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_task_pool`
Expected: 编译失败（文件不存在）。

- [ ] **Step 3: 实现**

两个受同一 mutex 保护的 deque；High 优先弹出。`parallelFor` 用共享 `Job{remaining, cv, exception}` 跟踪分段完成；调用线程执行最后一段。`submitLow` 在 `lowPending_ >= maxLowPending_` 时等待 `cvSlot_`。Low 任务异常由任务自身捕获（TaskPool 不抛出到 worker 循环），测试只验证不崩溃。析构置 `stopping_`、通知、join。

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R sim.task_pool --output-on-failure`
Expected: PASS（覆盖、异常、High/Low 共存不丢任务、Low 排空）。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Common/task_pool.h src/Sim/Common/task_pool.cpp src/Sim/CMakeLists.txt \
        tests/sim/test_task_pool.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add priority task pool with bounded low queue"
```

---

### Task 2: 连续扫掠网格采样按行并行

**Files:**
- Modify: `src/Sim/Sweep/swept_mesh_depth_sampler.h`
- Modify: `src/Sim/Sweep/swept_mesh_depth_sampler.cpp`
- Create: `tests/sim/test_swept_mesh_depth_sampler_parallel.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TaskPool`（Task 1）。
- Produces:
  ```cpp
  class SweptMeshDepthSampler {
  public:
      explicit SweptMeshDepthSampler(const GeometryTolerance& tol = {},
                                     TaskPool* pool = nullptr);
      SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid,
                              const Aabb& sweptAabb, const TriMesh& mesh,
                              const Vec3& openNormal = Vec3{0, 0, 1}) const;
  private:
      GeometryTolerance tol_;
      TaskPool* pool_ = nullptr;
  };
  ```

- [ ] **Step 1: 写失败测试**

用球头刀 + 5 个位姿经 `SweptVolumeBuilder` 构建扫掠网格；`DexelGrid` 96×96、步长 0.5；三个轴分别用 `TaskPool(1)` 与 `TaskPool(8)` 的采样器；逐射线断言 `begin/end` 完全相等，并断言 `pool=nullptr` 与 1 线程一致。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_swept_mesh_depth_sampler_parallel`
Expected: 编译失败（无 `TaskPool*` 参数）。

- [ ] **Step 3: 实现按行并行**

`depths` 改为 lambda 内局部；`boxes`/`meshDepthMax`/`openAlongAxis` 只读。外层：
```cpp
if (pool_ && roi.height > 1) {
    pool_->parallelFor(0, roi.height, [&](int vBegin, int vEnd) {
        for (int py = vBegin; py < vEnd; ++py) { /* 原内层逻辑 */ }
    });
} else {
    /* 原串行循环 */
}
```
每条射线只写 `res.rays[py*width+px]`。

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R sim.swept_mesh_depth_sampler_parallel --output-on-failure`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Sweep/swept_mesh_depth_sampler.h src/Sim/Sweep/swept_mesh_depth_sampler.cpp \
        tests/sim/test_swept_mesh_depth_sampler_parallel.cpp tests/sim/CMakeLists.txt
git commit -m "perf(sim): parallelize swept-mesh depth sampling by rows"
```

---

### Task 3: 离散 CPU 回退采样并行 + 处理器注入 TaskPool

**Files:**
- Modify: `src/Sim/Sweep/sweep_depth_sampler.h`
- Modify: `src/Sim/Sweep/sweep_depth_sampler.cpp`
- Modify: `src/Sim/Pipeline/motion_segment_processor.h`
- Modify: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Create: `tests/sim/test_sweep_depth_sampler_parallel.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  explicit SweepDepthSampler(const GeometryTolerance& tol = {},
                             const Config& cfg = {},
                             TaskPool* pool = nullptr);

  explicit MotionSegmentProcessor(const GeometryTolerance& tol = {},
                                  const MotionSegmentOptions& options = {},
                                  TaskPool* pool = nullptr);
  ```
- `MotionSegmentProcessor` 成员新增 `TaskPool* pool_` 与 `SweptMeshDepthSampler meshSampler_;`，删除 `processPoses` 内的局部采样器。

- [ ] **Step 1: 写失败测试**

用非共线/非单区间输入，在同一 `DexelGrid` 上用 `TaskPool(1)`/`TaskPool(8)` 采样三轴；逐区间比较；`unbalanced` warning 计数相等。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_sweep_depth_sampler_parallel`
Expected: 编译失败。

- [ ] **Step 3: 实现**

- 位姿逆矩阵预计算到 `std::vector<Mat4>`；按行 `parallelFor`；`hits`/`poseIntervals` 局部；`unbalanced` 用原子计数。
- `MotionSegmentProcessor` 构造时把 `pool_` 传给 `cpu_` 与 `meshSampler_`。
- 既有调用保持默认 `nullptr`。

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.sweep_depth|sim.motion_segment|sim.swept_mesh" --output-on-failure`
Expected: 全 PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Sweep/sweep_depth_sampler.h src/Sim/Sweep/sweep_depth_sampler.cpp \
        src/Sim/Pipeline/motion_segment_processor.h src/Sim/Pipeline/motion_segment_processor.cpp \
        tests/sim/test_sweep_depth_sampler_parallel.cpp tests/sim/CMakeLists.txt
git commit -m "perf(sim): parallel CPU sampling and inject TaskPool into processor"
```

---

### Task 4: 射线区间并集与 `SweepMask`

**Files:**
- Modify: `src/Sim/Dexel/dexel_interval.h`
- Modify: `src/Sim/Dexel/dexel_interval.cpp`
- Create: `src/Sim/Sweep/sweep_mask.h`
- Create: `src/Sim/Sweep/sweep_mask.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `tests/sim/test_sweep_mask.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  // dexel_interval.h
  DexelIntervals unionIntervals(const DexelIntervals& a, const DexelIntervals& b,
                                const GeometryTolerance& tol);

  // sweep_mask.h
  class SweepMask {
  public:
      explicit SweepMask(const TriDexelModel& model);
      const DexelGrid& grid(DexelAxis axis) const;
      void addResult(const SweepDepthResult& result); // 串行，测试用
      void addBatch(const std::array<std::vector<SweepDepthResult>, 3>& batch,
                    TaskPool& pool);                // 按行并行
      std::size_t memoryBytes() const;
      bool empty() const;
  };
  ```

- [ ] **Step 1: 写失败测试**

`test_sweep_mask.cpp`：
- `unionIntervals({[0,1],[3,4]}, {[0.5,2],[2.5,3.5]})` → `{[0,2],[2.5,4]}`（按 `intervalMergeEpsilon` 归并）。
- 构造 3 个 `SweepDepthResult`（不同 ROI/重叠），`addResult` 串行结果与 `addBatch(pool=8)` 逐射线一致。
- 并集满足交换律/结合律（同一批结果打乱顺序结果不变）。
- `memoryBytes()` 随写入增长，空掩码为 tile 元数据大小。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_sweep_mask`
Expected: 编译失败。

- [ ] **Step 3: 实现**

- `unionIntervals`：双指针合并两个有序区间集，再 `sortAndMerge`。
- `SweepMask` 内部 `std::array<DexelGrid,3> grids_`，用 `model.grid(axis)` 的采样配置 `configure`，初始 Empty。
- `addBatch`：`pool.parallelFor(0, grid.vCount, ...)`；每个线程只处理自己的行区间，遍历所有结果中与该行相交的射线，`mutableRay` 取并集。行分区保证无写冲突。
- `memoryBytes` 累加三个网格的 `memoryBytes()`。

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.sweep_mask|sim.dexel_interval" --output-on-failure`
Expected: PASS，并行/串行一致，打乱顺序一致。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Dexel/dexel_interval.h src/Sim/Dexel/dexel_interval.cpp \
        src/Sim/Sweep/sweep_mask.h src/Sim/Sweep/sweep_mask.cpp src/Sim/CMakeLists.txt \
        tests/sim/test_sweep_mask.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add per-ray interval union and sweep mask"
```

---

### Task 5: FinalOnlyBatch 批量处理器

**Files:**
- Create: `src/Sim/Pipeline/batch_sweep_processor.h`
- Create: `src/Sim/Pipeline/batch_sweep_processor.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `tests/sim/test_batch_sweep_processor.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TaskPool`、`SweepMask`、`SweptVolumeBuilder`、`SweptMeshDepthSampler`、`SweepDepthSampler`、`subtractIntervals`。
- Produces:
  ```cpp
  struct BatchOperation {
      ToolProfile profile;
      ToolMesh tool;
      std::vector<ToolPose> poses; // 一段连续运动（可包含多个离散控制位姿）
  };

  struct BatchSweepOptions {
      bool tryWholePath = false;     // 默认关闭；基准证明有效后再开
      std::size_t maxWholePathTriangleTests = 50000000; // ROI射线数×三角形数上限
      bool useGpu = false;           // 仅单区间时启用（Task 11）
      std::size_t sampleBatchSegments = 64;
      std::size_t maxMaskBytes = 0;  // 0 = 模型内存 ×2
      std::function<bool(int, int)> progress; // (done,total)；返回 false 取消
  };

  struct BatchSweepResult {
      bool ok = false;
      std::string message;
      std::size_t sampledSegments = 0;
      std::size_t sampledPoses = 0;
      std::size_t changedRays = 0;
      Aabb changedRegion;
      bool wholePathUsed = false;
      std::size_t fallbackSegments = 0;
      std::uint64_t afterVersion = 0;
  };

  class BatchSweepProcessor {
  public:
      explicit BatchSweepProcessor(const GeometryTolerance& tol = {},
                                   const BatchSweepOptions& opts = {});
      BatchSweepResult apply(TriDexelModel& model,
                             const std::vector<BatchOperation>& ops,
                             TaskPool& pool,
                             ChunkManager* chunks = nullptr);
  };
  ```

- [ ] **Step 1: 写失败测试**

`test_batch_sweep_processor.cpp`：
1. **逐段并集等价**：3 轴 6 段平底刀路径，`tryWholePath=false`；参考组逐段 `MotionSegmentProcessor` 串行，批量组 `BatchSweepProcessor`；最终三个网格的每条射线区间在 `intervalMergeEpsilon` 内一致（并集归并可能把顺序差值合并，不要求 changedRays 完全相等，只比较最终材料）。
2. **多刀并集**：两把不同直径平底刀各一段；批量结果与「先刀 A 后刀 B」串行结果在 `intervalMergeEpsilon` 内一致。
3. **整条快路径**：S 件 10 段，`tryWholePath=true` 且三角形测试预算足够；若 `wholePathUsed`，与 `tryWholePath=false` 的逐段并集比较，所有区间端点差 ≤`intervalMergeEpsilon`；若 builder 回退或超过预算，断言 `fallbackSegments>0` 且结果与逐段并集一致。
4. **内存回退**：把 `maxMaskBytes` 设得很小，断言结果 `ok=false` 且 `message` 指明内存超限、模型未变。
5. **进度回调**：`done` 单调不减且最终 `done==total`。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_batch_sweep_processor`
Expected: 编译失败（文件不存在）。

- [ ] **Step 3: 实现采样**

先把每个 operation 的 `poses` 用与动画相同的 `InterpolationConfig` 展开成密集位姿，
再按相邻位姿对切段；这样批量并集与逐段动画的段边界一致，等价性测试才可比较。

按 `ops` 顺序构建一个 `SweepMask`：
- 对每个 operation 先尝试整条快路径（仅当 `tryWholePath`）：
  `SweptVolumeBuilder(cfg).build(profile, poses)`；要求 `!fallbackRecommended && !mesh.triangles.empty()`，
  且 `closed || (warnings 仅包含顶部开放)`；估算 `ROI射线数 × mesh.triangles.size()`，
  超过 `maxWholePathTriangleTests` 直接跳过；逐轴用 `SweptMeshDepthSampler`（CPU，pool）采样；
  用独立校验（只查区间有限/有序/在深度范围内，不绑定 TriDexel 版本）通过后并入掩码；
  任一轴失败则该 operation 走逐段回退。
- 逐段回退：每批 `sampleBatchSegments` 段；外层
  `pool.parallelFor(0, batch.size(), ...)`，**每个任务内部用 `pool=nullptr` 的采样器串行采样三轴**
  （禁止嵌套 `parallelFor`）；连续几何用 `SweptVolumeBuilder` 逐段建网格后
  `SweptMeshDepthSampler`，否则用 `SweepDepthSampler`。
  结果存入 `std::array<std::vector<SweepDepthResult>,3>`，再用 `mask.addBatch` 按行并行并入。
- 每批结束检查 `mask.memoryBytes() > maxMaskBytes` → 返回 `ok=false`，模型未改。
- 若 `useGpu` 且分类器证明单区间：逐段 GPU 采样在调用线程串行 submit/complete，
  CPU 侧只做并集/校验；默认 `useGpu=false`，最终由基准决定用 GPU 还是 CPU 并行。
- 进度回调按已采样段数上报；返回 false 时立即停止，模型不变。

- [ ] **Step 4: 实现一次并行布尔**

新增文件内函数（测试可见）：
```cpp
struct MaskApplyResult {
    bool ok = true;
    std::string error;
    std::vector<ChangedDexelRay> changedRays;
    Aabb changedRegion;
};
MaskApplyResult subtractMask(TriDexelModel& model, const SweepMask& mask,
                             TaskPool& pool, const GeometryTolerance& tol);
```
对每个轴按行 `pool.parallelFor`：
- 局部 `undo`、`changed`、`region`；
- 只对掩码非空的射线执行 `subtractIntervals`；
- 若 `intervalsEqual` 跳过；
- 主线程合并；任一线程异常 → 用全部 undo 回滚，返回 `ok=false`。
成功后 `model.version += 1`，`chunks->markDirty(model, changedRays, model.version)`。

- [ ] **Step 5: 基准接入 finalOnly**

`bench_s_pipeline.cpp` 当 `finalOnly=1` 时：构造一个 `BatchOperation`（整条 S 路径），
调用 `BatchSweepProcessor` 后走 `rebuildDirtyParallel`（worker 数 = 参数）；否则保留现有逐段循环。
`bench_nc_milling.cpp` 把 `finalOnlyBatch` 传给 job。两个基准都输出 `PERF_*`。

- [ ] **Step 6: 运行测试与基准**

Run:
```bash
"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R sim.batch_sweep_processor --output-on-failure
build/tests/sim/Release/bench_s_pipeline.exe 0.5 19 1
```
Expected: PASS；逐段并集与串行在 `intervalMergeEpsilon` 内一致；`PERF_S_*` 记录 FinalOnly 数据。

- [ ] **Step 7: 提交**

```bash
git add src/Sim/Pipeline/batch_sweep_processor.h src/Sim/Pipeline/batch_sweep_processor.cpp src/Sim/CMakeLists.txt \
        tests/sim/test_batch_sweep_processor.cpp tests/sim/CMakeLists.txt \
        tests/sim/bench_s_pipeline.cpp tests/sim/bench_nc_milling.cpp
git commit -m "feat(sim): add final-only batch sweep with union mask and one-pass boolean"
```

---

### Task 6: AnimatedPipeline 的 Chunk 重建流水线（TaskPool Low）

**Files:**
- Create: `src/Sim/Chunk/segment_rebuild_pipeline.h`
- Create: `src/Sim/Chunk/segment_rebuild_pipeline.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `tests/sim/test_segment_rebuild_pipeline.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct RebuiltChunk { ChunkCoord coord; std::uint64_t sourceVersion = 0; };

  class SegmentRebuildPipeline {
  public:
      using RebuildFn = std::function<ChunkMesh(const ChunkSnapshot&)>;
      SegmentRebuildPipeline(TaskPool& pool, RebuildFn rebuildFn,
                             std::size_t maxPending = 64);
      ~SegmentRebuildPipeline();

      void submitDirty(const TriDexelModel& model, ChunkManager& chunks);
      std::vector<RebuiltChunk> collect(ChunkManager& chunks,
                                        std::map<ChunkCoord, ChunkMesh>& visible);
      std::size_t pending() const;
      bool idle() const;
      void waitAll();
      void stop();
  };
  ```
- 内部：`submitDirty` 创建快照后调用 `pool.submitLow`；任务完成把 `ChunkBuildOutput` 推入 mutex 保护的队列；`collect` 在仿真线程 publish/markUploaded。

- [ ] **Step 1: 写失败测试**

- 60×40×20、1.0 mm 毛坯，两段直线刀路；
- 参考组：串行 `ChunkManager` + 逐段重建；
- 流水线组：`TaskPool pool(4)` + pipeline；每段 `submitDirty`，循环结束 `waitAll()` + `collect`；
- 比较 `visible` 每个 coord 的顶点/索引逐元素相等；
- 同一 Chunk 连续两段变化：收尾循环排空后最终网格是第 2 段版本；
- 析构/`stop()` 不挂起；High 任务插队时低任务仍能完成。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_segment_rebuild_pipeline`
Expected: 编译失败。

- [ ] **Step 3: 实现**

`submitDirty`：`chunks.consumeDirtyChunks()`，每个 `createSnapshot` 后 `pool.submitLow(...)`；队列满由 TaskPool 阻塞。任务内 `try { rebuildFn(snap) } catch` 生成 `ok=false` 输出。
`collect`：取出结果，`markFailed` 或 `publish`；`Accepted` 时 `visible[coord]=std::move(mesh)` 并记录；`markUploaded`。
收尾循环（控制器调用）：
```cpp
for (;;) {
    rebuild.submitDirty(model, chunks);
    rebuild.waitAll();
    rebuild.collect(chunks, visible);
    if (rebuild.idle() && chunks.dirtyCount() == 0) break;
}
```

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R sim.segment_rebuild_pipeline --output-on-failure`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Chunk/segment_rebuild_pipeline.h src/Sim/Chunk/segment_rebuild_pipeline.cpp \
        src/Sim/CMakeLists.txt tests/sim/test_segment_rebuild_pipeline.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): rebuild pipeline on low-priority task pool"
```

---

### Task 7: SimulationController 双模式接入

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`
- Modify: `src/Sim/Demo/nc_milling_demo.h`
- Modify: `src/Sim/Demo/nc_milling_demo.cpp`

**Interfaces:**
- 新增模式选择：沿用 `m_finalOnly`；`finalOnly=true` 走 `BatchSweepProcessor`，否则走
  `SegmentRebuildPipeline`。
- 统一线程池：`TaskPool pool(max(1u, hc - 1), 64)`；不再创建固定 `sweepPool/meshPool`。
- NC job 增加：
  ```cpp
  bool finalOnlyBatch = false; // 只看最终结果时用批量并集
  bool batchPerPreview = false; // 每 10% 预览批次一次
  ```
- 回放变更投递：`postTimelineChanged(generation, step, changed)`，`step` 不存在时丢弃，
  存在时追加（同一 chunk 以最后写入为准）。

- [ ] **Step 1: finalOnly 分支**

在 `runWorker*` 中：
1. 构造 `std::vector<BatchOperation>`（场景的每把刀/每条连续路径一个 operation）。
2. `TaskPool pool(hc-1, 64);`
3. `BatchSweepProcessor batch(tol, opts); auto r = batch.apply(model, ops, pool, &chunks);`
4. 若 `!r.ok` → `postFinished(false, r.message)`；模型保持不变。
5. 重建：`SegmentRebuildPipeline rebuild(pool, ...)`；循环 `submitDirty/waitAll/collect` 排空。
6. `postPageBatch(generation, buildPageBatch(visible, true));` 一次整体替换。
7. 结束时仍需 `postToolMesh`/`postToolPose`/`postSweptVolume`（若显示开关打开），保持现有 UI。
8. 进度：`BatchSweepOptions::progress` 映射到 `postProgress`（按段/位姿数）。

- [ ] **Step 2: animated 分支**

- 创建 `TaskPool pool(hc-1, 64)` 与 `SegmentRebuildPipeline rebuild(pool, ...)`；
- `MotionSegmentProcessor proc(tol, opts, &pool)`；
- 每段 `proc.process` 后 `rebuild.submitDirty(model, chunks)`，下一段扫掠与重建重叠；
- worker 维护 `std::map<std::uint64_t,int> stepByVersion`：每段成功后
  `stepByVersion[result.afterVersion] = 段序号`；每段结束清理 `< 当前段-256` 的条目。
- 每段 `collect` 后 `postPageBatch`；把 accepted chunk 按 `sourceVersion` 分组，
  对每组调用 `postTimelineChanged(step, changed)`；GUI 侧 `step` 对应帧存在则追加，
  否则丢弃（流水线可能晚到）。
- `CAMX_SYNC_REBUILD=1` 时退回原 `rebuildDirty`（严格逐帧）。

- [ ] **Step 3: NC 批量**

`runNcMillingJob`：
- 把连续切削移动（同刀、上一段终点==下一段起点）归为一个 `BatchOperation.poses`；
  rapid/换刀处断开；每组独立 operation，共享同一个 mask；
- `finalOnlyBatch=true`：全部组一次 `BatchSweepProcessor`；
- `batchPerPreview=true`：每 10% 里程碑把本区间内的组并成一批，apply 后重建并预览；
- 预览统一走 Task 10 的 `onPreviewPages`，不构建整模型 `TriMesh`。

- [ ] **Step 4: 运行 GUI 场景**

S、3 轴双刀、球坑、整圆、方环、三角环各跑一次（`finalOnly` 开/关）；确认无缺块、
无误着色、暂停/重置无崩溃；`CAMX_SYNC_REBUILD=1` 最终画面一致。

- [ ] **Step 5: 提交**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp \
        src/Sim/Demo/nc_milling_demo.h src/Sim/Demo/nc_milling_demo.cpp
git commit -m "perf(gui): final-only batch mode and priority-pool animated pipeline"
```

---

### Task 8: Animated 模式的 ROI 布尔按射线并行

**Files:**
- Modify: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Modify: `tests/sim/test_roi_fast_path.cpp`

**Interfaces:**
- `applySweepResults` 的 `roiFastPath` 分支用 `pool_->parallelFor(0, h, ...)`；
- 每 range 局部 `undo/changed/region`，主线程合并；异常全量回滚；
- FinalOnlyBatch 不走这里（Task 5 自己的并行布尔）。

- [ ] **Step 1: 写等价性测试**

同一初始模型、5 段刀路，`pool=nullptr` 与 `TaskPool(8)` 的处理器；比较最终网格逐区间、`changedRays`（排序后）、版本号相等。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_roi_fast_path`
Expected: 新用例失败。

- [ ] **Step 3: 实现**

ROI 双循环移入 range lambda；`undo/changed` 用按 range 预分配的 vector；`region` 局部合并；`std::atomic<bool> failed` + 主线程回滚。

- [ ] **Step 4: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.roi_fast_path|sim.motion_segment_processor" --output-on-failure`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Pipeline/motion_segment_processor.cpp tests/sim/test_roi_fast_path.cpp
git commit -m "perf(sim): parallel ROI subtraction for animated mode"
```

---

### Task 9: NC GPU 修正采样器异步化与三轴批量

**Files:**
- Modify: `src/Sim/Sweep/sweep_gpu_corrected.h`
- Modify: `src/Sim/Sweep/sweep_gpu_corrected.cpp`
- Modify: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Modify: `tests/sim/test_sweep_gpu_corrected.cpp`
- Modify: `tests/sim/test_sweep_async.cpp`

**Interfaces:**
- Produces:
  ```cpp
  struct SweepGpuCorrectedAsync {
      SweepDepthResult result;
      int pboSlot = -1;
  };

  SweepGpuCorrectedAsync submit(...);
  bool complete(SweepGpuCorrectedAsync&, std::uint64_t timeoutNanos = ~0ull,
                std::optional<std::uint64_t> currentVersion = std::nullopt);
  SweepDepthResult sample(...); // submit + complete(~0ull)，兼容旧接口
  ```
- Animated GPU 分支三轴先 submit 再 complete；FinalOnlyBatch 可复用该接口做逐段 GPU 采样。

- [ ] **Step 1: 写失败测试**

同步/异步结果逐区间相等；`currentVersion` 不匹配 → `complete=false`、rays 全空、模型不变。GPU 不可用则跳过。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_sweep_gpu_corrected`
Expected: 编译失败。

- [ ] **Step 3: 实现**

PBO 环形缓冲 + fence；删除 `glFinish`；模板 VBO 与轮廓 UBO 缓存；`MotionSegmentProcessor` 三轴批量。

- [ ] **Step 4: 运行测试与 NC 基准**

Run:
```bash
"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.sweep_gpu|sim.sweep_async" --output-on-failure
build/tests/sim/Release/bench_nc_milling.exe "<nc>" "<blank.stl>" 1.0 200 20 1000 0
```
Expected: PASS；`PERF_NC_SIM_MS` 低于基线。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Sweep/sweep_gpu_corrected.h src/Sim/Sweep/sweep_gpu_corrected.cpp \
        src/Sim/Pipeline/motion_segment_processor.cpp \
        tests/sim/test_sweep_gpu_corrected.cpp tests/sim/test_sweep_async.cpp
git commit -m "perf(sim): async PBO GPU sampling with batched axes"
```

---

### Task 10: 分页构建器与 NC 分页预览

**Files:**
- Create: `src/Sim/Render/chunk_page_builder.h`
- Create: `src/Sim/Render/chunk_page_builder.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `src/Gui/SimulationController.h/.cpp`
- Modify: `src/Sim/Demo/nc_milling_demo.h/.cpp`
- Create: `tests/sim/test_chunk_page_builder.cpp`
- Modify: `tests/sim/test_nc_milling_demo.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct ChunkPageBatch {
      Aabb stockBounds;
      std::vector<ChunkPageMesh> pages;
      std::vector<ChunkCoord> removals;
      bool replaceAll = false;
      bool fit = false;
  };

  class ChunkPageBuilder {
  public:
      void reset(const Aabb& stockBounds);
      ChunkPageBatch build(const std::map<ChunkCoord, ChunkMesh>& visible, bool fit);
  private:
      Aabb stockBounds_{};
      std::map<ChunkCoord, std::uint64_t> posted_;
  };
  ```
- `NcMillingCallbacks` 增加 `onPreviewPages`；设置后不再构造完整 `TriMesh`。

- [ ] **Step 1: 写构建器测试**

3×3×3 chunk 的 `visible`：首帧 `replaceAll=true`；改一个 chunk 的 `meshVersion` 只返回该页；删除最后一个 chunk 时返回 `removals`；`fit` 只影响字段。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_chunk_page_builder`
Expected: 编译失败。

- [ ] **Step 3: 实现并迁移 GUI**

把 `mergeChunkList`/`pageContentHash`/分组逻辑移入 `ChunkPageBuilder`；控制器 `PageBatch` 改为 `ChunkPageBatch`。

- [ ] **Step 4: NC 分页**

`runNcMillingJob` 预览分支：`pageBuilder.build(visible, percent==0)`；若 `onPreviewPages` 存在则调用；否则回退 `mergeVisible + onPreview`。控制器注册 `onPreviewPages` 走 `postPageBatch`。

- [ ] **Step 5: 扩展 NC 测试**

首帧 `replaceAll`；非首帧页三角形数之和 ≤ 首帧；所有页三角形数之和等于同状态合并网格；removals 不重复。

- [ ] **Step 6: 运行测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.chunk_page|sim.nc_milling_demo" --output-on-failure`
Expected: PASS。

- [ ] **Step 7: 提交**

```bash
git add src/Sim/Render/chunk_page_builder.h src/Sim/Render/chunk_page_builder.cpp src/Sim/CMakeLists.txt \
        src/Sim/Demo/nc_milling_demo.h src/Sim/Demo/nc_milling_demo.cpp \
        src/Gui/SimulationController.h src/Gui/SimulationController.cpp \
        tests/sim/test_chunk_page_builder.cpp tests/sim/test_nc_milling_demo.cpp tests/sim/CMakeLists.txt
git commit -m "perf(sim): shared page builder and paged NC previews"
```

---

### Task 11: 连续扫掠 GPU 光栅化（单区间门控，可选快路径）

**Files:**
- Create: `src/Sim/Sweep/swept_mesh_gpu_sampler.h`
- Create: `src/Sim/Sweep/swept_mesh_gpu_sampler.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `src/Sim/Pipeline/motion_segment_types.h`（`bool useGpuContinuous = false;`）
- Modify: `src/Sim/Pipeline/batch_sweep_processor.cpp`
- Modify: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Create: `tests/sim/test_swept_mesh_gpu_sampler.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  class SweptMeshGpuSampler {
  public:
      explicit SweptMeshGpuSampler(const GeometryTolerance& tol = {});
      bool available() const;
      SweepGpuAsync submit(DexelAxis axis, const DexelGrid& modelGrid,
                           const Aabb& sweptAabb, const TriMesh& mesh,
                           const SweepSubmitInfo& info = {});
      bool complete(SweepGpuAsync& async, std::uint64_t timeoutNanos = ~0ull);
  };
  ```
- 启用条件：`useGpuContinuous`、GPU 可用、`analyzeSweepIntervals` 证明单区间、
  网格闭合（`complete` 后 `oneSided==0`）；否则 CPU 多区间。

- [ ] **Step 1: 写失败测试**

球头刀一段扫掠体：GPU 三轴 vs `SweptMeshDepthSampler`，覆盖射线数相等、端点差 ≤2e-3 mm、`oneSided==0`；再构造一个多区间形状（环槽/自重叠），断言 GPU 被拒绝并走 CPU。

- [ ] **Step 2: 运行确认失败**

Run: `"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_swept_mesh_gpu_sampler`
Expected: 编译失败。

- [ ] **Step 3: 实现**

复用 `SweepGpuSampler` 的 WGL/FBO/PBO/着色器；把扫掠网格包成 `ToolMesh` + 单位位姿；模板按 `const TriMesh*` 缓存；读写回与 `SweepGpuAsync` 一致。

- [ ] **Step 4: 接入**

- `MotionSegmentProcessor` 的连续分支：单区间证明通过才用 GPU，否则 CPU。
- `BatchSweepProcessor`：整条快路径只有通过单区间证明才用 GPU；否则 CPU 并行。
- 默认 `useGpuContinuous=false`；验收通过后再改为 true。

- [ ] **Step 5: 运行测试与基准**

Run:
```bash
"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release -R "sim.swept_mesh_gpu|sim.motion_segment|sim.batch_sweep" --output-on-failure
build/tests/sim/Release/bench_s_pipeline.exe 0.5
```
Expected: PASS；S 0.5 mm 采样阶段接近 0（若 GPU 启用）或由 CPU 并行承担。

- [ ] **Step 6: 提交**

```bash
git add src/Sim/Sweep/swept_mesh_gpu_sampler.h src/Sim/Sweep/swept_mesh_gpu_sampler.cpp \
        src/Sim/CMakeLists.txt src/Sim/Pipeline/motion_segment_types.h \
        src/Sim/Pipeline/batch_sweep_processor.cpp src/Sim/Pipeline/motion_segment_processor.cpp \
        tests/sim/test_swept_mesh_gpu_sampler.cpp tests/sim/CMakeLists.txt
git commit -m "perf(sim): GPU swept-mesh sampling gated by single-interval proof"
```

---

### Task 12: 全量验收、调优与文档

**Files:**
- Create: `scripts/accept_sim_perf.ps1`
- Modify: `docs/superpowers/specs/2026-12-11-sim-parallelization-design.md`
- Modify: `docs/superpowers/plans/2026-12-11-sim-multithread-gpu.md`

**Interfaces:**
- 脚本解析 `PERF_S_*` / `PERF_NC_*`，断言：
  - FinalOnly S 0.5 ≤1300 ms、1.0 ≤700 ms；
  - Animated S 0.5 ≤1800 ms、1.0 ≤450 ms；
  - NC FinalOnly：小刀具 ≤1600 ms；33 mm 刀具回退逐块 GPU（约 3.1 s，批量待 GPU）；
  - FinalOnly 各阶段 `CPU_UTIL ≥0.90`；Animated 稳态 `0.85–0.92`；
  - 失败退出 1。

- [ ] **Step 1: 写验收脚本**

参数：`-Nc <nc> -Blank <stl> -Workers <n>`；调用 `bench_s_pipeline 0.5 <workers> 1`（finalOnly）、
`bench_s_pipeline 0.5 <workers> 0`（animated）、`bench_s_pipeline 1.0 ...`、
`bench_nc_milling ... 1.0 200 20 1000 0 1`（最后一位 = finalOnlyBatch）；解析并打印表格。

- [ ] **Step 2: 跑全量测试**

Run: `"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release --output-on-failure`
Expected: 全部 PASS。

- [ ] **Step 3: 跑验收（每项 3 次取中位数）**

Run: `powershell -ExecutionPolicy Bypass -File scripts/accept_sim_perf.ps1 -Nc "<nc>" -Blank "<blank.stl>"`
Expected: 退出码 0；记录表格。

- [ ] **Step 4: 不达标时的调优顺序**

1. `sampleBatchSegments` 64→32/128，观察掩码内存与负载均衡；
2. FinalOnly 重建阶段用全部 worker（确认没有 High 任务残留）；
3. Animated Low 队列 64→96，减少提交阻塞；
4. chunk 10→8 mm，增加重建任务数；
5. 若整条快路径比逐段并集慢，默认关闭 `tryWholePath`；
6. 若仍 <0.85 且墙钟达标：记录内存带宽/HT 瓶颈，以墙钟验收，不忙等。

- [ ] **Step 5: 内存对比**

`Get-Process CAMX | Select PeakWorkingSet64`：FinalOnly S 0.5 与 NC 最终预览峰值 ≤基线 ×1.10；
`SweepMask::memoryBytes()` ≤模型 ×2（超限回退已在实现中）。

- [ ] **Step 6: 提交**

```bash
git add scripts/accept_sim_perf.ps1 docs/superpowers/specs/2026-12-11-sim-parallelization-design.md \
        docs/superpowers/plans/2026-12-11-sim-multithread-gpu.md
git commit -m "perf(sim): acceptance gates for batch and animated modes"
```

---

## 执行顺序与依赖

```
Task 0 → Task 1 → Task 2 ─┐
                    Task 3 ─┼→ Task 6 → Task 7 → Task 12
Task 4 → Task 5 ──────────┘
Task 8（可与 6/7 并行）
Task 9（可与 5/6/7 并行）
Task 10（可与 6/7 并行）
Task 11（依赖 9；可与 10 并行）
```

**最小有效路径**：Task 0/1/4/5/6/7/12。
只看最终结果时，Task 5 已经实现「全员采样 → 并集 → 一次布尔 → 全员重建」；
看动画时，Task 6/7 用 High/Low 优先级动态分配线程，不再固定扫掠/重建比例。

---

## 偏差修复计划（2026-12-14 追加）

### A. 实测结论（修正此前判断）

FinalOnly S 0.5 mm，总 1048 ms：

| 阶段 | 时间 | 进程 CPU 利用率 |
|---|---|---|
| 批量采样 + 并集 + 一次布尔 | 300 ms | 0.815 |
| 全量 Chunk 重建 | 743 ms | 0.850 |
| 快照创建（串行，合计） | 34 ms | — |
| 整体 | 1048 ms | 0.815 |

- **快照串行不是瓶颈**（34 ms，约 3%）。此前判断错误，已修正。
- 重建占 71% 墙钟；19 个 worker 下 CPU 0.85，说明瓶颈是**内存带宽/缓存未命中**，不是线程数。
- 20 逻辑核 = 8P+4E；0.85 × 20 = 17 个逻辑线程，物理核已基本饱和。**“逻辑核 90%”对内存受限的网格重建不可达**；物理核利用率已接近 100%。
- 因此后续以**墙钟**为主指标；CPU 指标改为“物理核已饱和 + 逻辑核 ≥0.80”。

NC 33 mm：

- 200 块实测 **70,375 个插值位姿**；原逐块路径用一次 `glDrawElementsInstanced` 画完一整块的几百个位姿，再一次回读。
- 批量路径把每个 1 mm 子段单独 GPU 采样，3 轴 × 7 万段 = 21 万次 `glFinish`+`glReadPixels` 同步往返；GPU 不可用/校验失败时回退 33 mm 刀具的 CPU 精确采样，20 块就要 512 s。
- 根因是**丢失位姿实例化 + 同步回读**，不是批量并集本身。

### B. 修复阶段

#### P0：度量与验收口径（0.5 天）

- 在 `bench_s_pipeline` 保留 `PHASE batch/rebuild` 与 `PERF_*_SNAPSHOT_MS`。
- 增加 `PERF_S_PHYSICAL_UTIL = min(1, cpuTime/(wall×physicalCores))`；同时打印逻辑/物理利用率。
- 验收改为：FinalOnly 墙钟 + 重建阶段 CPU ≥0.85；Animated 墙钟 + CPU ≥0.60；不再把“逻辑 90%”当硬门槛。

#### P1：FinalOnly 减少重建工作量（1–2 天）

目标：不再为未切削区域重建 945 个 Chunk。

1. 新增 `StockDisplayMesh`：用毛坯 STL/长方体生成简单显示网格（长方体 12 三角形；STL 直接用原始网格）。
2. `ChunkPageBuilder` 增加“页内容来源”：
   - 页内所有 Chunk 都未切削 → 使用 `StockDisplayMesh` 对应页；
   - 只有切削 Chunk → 用 Dexel 重建网格替换。
3. `SimulationController` FinalOnly：
   - 首帧/未切削页直接显示 StockDisplayMesh；
   - 结束时只重建 dirty Chunk（约 116 个），而不是全部 945 个。
4. 测试：
   - 未切削页三角形数与 StockDisplayMesh 一致；
   - 切削页替换后无裂缝/无整面误着色；
   - FinalOnly S 0.5 目标 ≤500 ms（预期重建从 743→约 100–150 ms）。

#### P2：Animated 优先级与阶段重叠（1–2 天）

1. `TaskPool` 增加 `highReserve`：保留 `max(2, workers/4)` 个 worker 只取 High；其余先 High 再 Low。避免所有 worker 卡在 Low Chunk 重建。
2. `SegmentRebuildPipeline` 的 Low 队列上限保持 `workerBudget()`；每段只提交 dirty Chunk。
3. 页合并 `buildPageBatch` 放入 TaskPool（按页并行）；GUI 只负责投递。
4. 初始毛坯直接用 StockDisplayMesh，取消首帧 846 ms 的全量 Chunk 重建。
5. 目标：Animated S 0.5 ≤250 ms（当前 281），CPU ≥0.60。

#### P3：NC 大刀具 GPU 批量（2–3 天）

1. `BatchOperation` 增加 `gpuGroupSampling`：一个 operation 的 `poses` 是一个控制运动块的完整插值位姿集；不拆成相邻对。
2. `BatchSweepProcessor` GPU 分支：
   - 每个 operation 调一次 `SweepGpuSampler::sample`（内部 `glDrawElementsInstanced` 画全部位姿）；
   - 只用基本 GPU 采样器（支持任意实例数），不再用逐子段 `SweepGpuCorrectedSampler`；
   - 结果并入 `SweepMask`，多段再做一次并行布尔。
3. 实现 Task 9 的 PBO 异步回读：三轴先 `submit`，再 `complete`；去掉 `glFinish`/阻塞 `glReadPixels`。
4. NC 200 块目标 ≤1.8 s；若达不到，再评估 2.5D 高度场（纯 3 轴平底/球头刀，按 XY 射线算刀底最低 Z）。
5. 测试：GPU 分组采样 vs 原逐块路径最终毛坯在 0.1 mm 内一致；长 G1 必须切到中间。

#### P4：GPU 基础设施（可选，2–3 天）

- Task 11 连续扫掠 GPU 光栅化：仅闭合/单区间启用，默认关闭。
- 统一 WGL 上下文、FBO/PBO 池；所有 GPU 调用限制在单个线程。

### C. 预期结果

| 指标 | 当前 | P1/P2/P3 后预期 |
|---|---|---|
| FinalOnly S 0.5 | 1048 ms | 450–600 ms |
| Animated S 0.5 | 281 ms | 200–250 ms |
| Animated S 1.0 | 142 ms | 110–140 ms |
| NC 200 FinalOnly | 2839 ms | 1600–2000 ms |
| FinalOnly 逻辑 CPU | 0.82 | 0.75–0.85（任务更少，未必更高） |
| 物理 CPU | 接近饱和 | 饱和 |

### D. 明确的口径

- 若必须用“任务管理器逻辑 CPU ≥90%”作为验收，当前负载结构下达不到；继续加线程只会增加上下文切换与内存争用。
- 建议以 **墙钟 + 物理核饱和** 为准；逻辑 CPU 只作为回归指标（FinalOnly ≥0.75，Animated ≥0.55）。

### E. 执行结果（2026-12-14 下午）

- P0：已完成。`ProcessCpuMeter::physicalCoreCount()` + `PERF_S_PHYSICAL_UTIL` 已接入；FinalOnly 物理利用率 1.00。
- P1：已完成。`StockDisplayMesh` + 未切削页直显；FinalOnly 只重建 dirty Chunk（116 个），重建 743→89 ms，总墙钟 1048→399 ms；Animated 首帧不再全量重建。
- P2：部分完成。StockDisplayMesh 首帧已生效；`TaskPool::highReserve` 已实现但实测无收益（295 vs 281 ms），控制器暂不启用；页合并并行未做。
- P3：已完成主体。NC 按操作组 GPU 实例化 + PBO 异步（3 组在飞），sim 1410→844 ms；NC 总 1950 ms，仍高于 1.6 s；最终 dirty Chunk 重建 1144 ms 是剩余大头。
- Task 9：已完成。`SweepGpuSampler` 与 `SweepGpuCorrectedSampler` 均提供 PBO+fence 的 submit/complete；NC 使用基础采样器 3 组在飞，修正采样器补充了异步等价性/过期丢弃测试。Task 11 未做。
- P4：未做。

### F. 实测案例 0.5 mm 报错修复（2026-12-14）

现象：模具镶块 0.5 mm 仿真到 351,762/1,426,129 段时报
`GPU group async readback failed`。

根因：批量分组把完全在毛坯之外的 operation（退刀/空行程）也提交 GPU；
`computeSweepRoi` 返回空 ROI，`SweepGpuSampler::submit` 返回 `pboSlot=-1`，
批量层把它当成读回失败。

修复：
- 分组前用 `sweptAabb ∩ modelAabb` 预判；不相交的 operation 标记 `skip`，
  只计进度、不提交 GPU、不并入掩码；
- `SweepGpuStats` 增加 `lastError`，批量失败消息带 job/axis/slot/FBO/GPU 原因；
- 新增回归测试：完全在毛坯外的 operation 返回 `ok` 且不改模型。

### G. NC 实测案例首帧优化（2026-12-14）

- `runNcMillingJob` 初始显示改用 `buildStockChunkMeshes(stl.mesh, stockAabb.min, chunkSize)`，
  不再对全部毛坯表面做 Dexel Chunk 重建。
- 200 块 1.0 mm 实测首帧预览从 6,051,400 三角降到 18,236（毛坯直显），
  切削 dirty Chunk 仍按需重建；`test_sim_nc_milling_demo` 39 checks 0 failures。

### H. batchPerPreview 接入（2026-12-14）

- `runNcMillingJob` 新增 `batchPerPreview` 分支：每个 10% 预览区间内，按 32 个
  运动块子批调用 `BatchSweepProcessor`（大刀具 GPU 分组异步采样），预览点并行重建
  dirty Chunk，再走分页预览。
- GUI 的实测案例默认 `batchPerPreview=true`（`finalOnlyBatch` 优先）。
- 200 块 1.0 mm 基准（10% 预览）：CPU 利用率从 0.375 提升到 0.646；
  sim 1026 ms，rebuild 5989 ms（基准每次预览合并整网格，GUI 只合并变化页，更低）。
- 新增测试：`batchPerPreview` 最终槽底 z=18，预览次数 ≥2；43 checks 通过。

### I. finalOnly CPU 利用率说明（2026-12-14）

- 只看结果时，NC 的 GPU 分组采样由**一个线程**负责提交/回读；CPU 其余核没有
  可并行工作，因此任务管理器只有 8% 左右。此时应看 **GPU 引擎利用率**：
  GPU 忙则 CPU 低是合理的 GPU-bound，不是 bug。
- 已做的 CPU 侧优化：位姿展开并行（TaskPool）、每窗口掩码并集按行并行
  `SweepMask::addBatch`、GPU 在飞组 3→5（15 个 PBO 槽）。
- 200 块 1.0 mm finalOnly：sim 从 915→828 ms；CPU 仍约 0.45局（基准），
  大型 GUI 的 8% 是长 GPU 阶段摊平后的结果。
- 如果希望 finalOnly 也把 CPU 拉高，只能用 `batchPerPreview` 的区间重建
  （会增加重复重建工作量），或改用 CPU 并行采样（大刀具会慢很多）。

### J. sweep mask 内存超限修复（2026-12-14）

- 现象：0.5 mm 实测案例到 159,258 段报 `sweep mask memory limit exceeded`。
- 根因：`SweepMask::addBatch` 与 `subtractMask` 为了线程安全调用
  `DexelGrid::materializeAll()`，在大网格下为**所有** tile 分配 256 条射线，
  即使绝大多数没有被扫掠覆盖。
- 修复：改为按 **tile 行** 分区并行。每个线程只写自己的 tile 行，只物化被覆盖的
  tile；未切削区域保持 Empty/Solid，不分配逐射线数据。
- 新增回归：2000×2000 大网格 + 16×16 稀疏结果，掩码内存 <20 MB。
- 700 块 0.5 mm 最终结果批量路径不再报内存错误（基准 chunk=1000 的最终重建仍很慢，
  GUI 默认 chunk=20）。

### K. 五轴自适应离散 + 单区间门控（2026-12-14）

- 新增 `adaptiveInterpolationForTool(R, chordTol, cap)`：
  - `maxLinearStep = min(cap, sqrt(8·R·tol))`；
  - `maxAngularStep = min(cap, tol/R)`；
  - NC 使用 `tol=max(0.02, dexelStep×0.1)`、`cap=min(8, D/4)`，5 轴 S 件同样接入。
- NC 200 块 1.0 mm finalOnly：sim 828→497 ms（段数随线性步长 1→约 3.6 mm 下降）。
- GPU 分组（单区间/高度场快速路径）增加 `analyzeSweepIntervals` 门控：
  - 每个 operation 必须证明“凸刀具 + 姿态不变 + 共线”；
  - 5 轴姿态变化未证明时自动回退逐段多区间 CPU/连续路径，不会把空隙连起来；
  - 内层 per-op 分组分支同样门控。
- 新增 `test_sim_adaptive_interpolation`；全量 56/56 通过。

### L. GPU 适配器诊断（2026-12-14）

- 新增 `queryGpuAdapterInfo()`（`Sim/Sweep/gl_wgl.*`），打印 WGL 上下文实际
  `GL_VENDOR/GL_RENDERER/GL_VERSION`；GUI 启动仿真时 `qInfo` 输出。
- `test_sim_gpu_adapter` 可直接运行确认：
  - 本机：`NVIDIA GeForce GT 730/PCIe/SSE2`，OpenGL `4.3.0 NVIDIA 475.14`；
  - 确认没有落到 Oray 虚拟显示或 `Microsoft Basic Render Driver`。

### M. GPU 提交侧三项优化（2026-12-14）

- `SweepGpuSampler` 增加 `beginBatch()/endBatch()`：一个分组窗口只 makeCurrent 一次。
- 刀具模板 VBO/IBO 按网格内容哈希缓存，不再每次 submit 重传。
- PBO 槽 16→48，在飞组 5→10，并改为滚动队列（提交新组时完成最老组），避免
  GPU 在 CPU 回读时排空。
- NC 200 块 1.0 mm finalOnly：sim 497→400 ms；全量 57/57 通过。
- 实测 0.5 mm 1500 块 GPU 利用率仍约 23–27%（Copy/Compute≈0），CPU 采样阶段
  约 7–10%：剩余瓶颈是“每个运动块 3 个小 draw”的 CPU 提交/回读次数，不是
  GPU 算力；下一步应把多个运动块合并成更大的 draw 或多上下文并行提交。

### N. 动画帧与刀具位姿同步（2026-12-14）

- 现象：S 件动画中刀具已经前进，切削面片仍停在旧位置/滞后，瞬时材料去除状态
  与刀具不同步。
- 根因两层：
  1. 动画 worker 每段 `submitDirty + collect` 只取“已完成”结果就立即上报页增量并
     推进刀具；Chunk 重建仍在后台跑，画面落后于刀具。
  2. `postPageBatch` 与 `postToolPose` 是两个独立 queued invoke，渲染线程可能在
     两者之间同步，只应用了新的页或新的位姿，产生一帧级错位。
- 修复：
  - `SegmentRebuildPipeline::settleDirty(model, chunks, visible)`：提交本段 dirty，
    等待全部重建/发布/Stale 重试完成后返回变化 Chunk；返回时 visible 即该段完整
    显示状态。
  - 六种动画场景（S、3 轴双刀、球头下刀、铣圆/方/三角）每段先 `settleAnimationFrame`，
    再调用 `postSimulationFrame`：页增量、换刀模板、刀具位姿在同一个 GUI lambda
    写入视口；首帧/终帧同样原子提交。
  - NC 里程碑预览：刀具位姿只随预览页一起提交；模板 + 起始位姿首次到达时原子提交，
    不再让刀具在 10% 预览之间单独立跑。
- 回放帧记录来自同一 `settleDirty` 结果，因此每帧 changed 集合与实时页增量一致。
- 回归测试：`test_segment_rebuild_pipeline` 新增逐段同步断言（每段后
  `dirtyCount==0`、`pending==0`、可见网格与串行重建逐步完全一致），
  全量 57/57 通过。
- 性能：S 1.0 mm 动画 60 段 387 ms，0.5 mm 1.07 s（含每段重建等待）；
  动画从“异步领先/滞后”改为严格同步，牺牲了与下一段扫掠的重叠。
- GUI `CAMX.exe` 已重新链接；运行中的旧实例需关闭后重启才能加载新代码。

### O. 三轴 Z-MAP 高度场 / 多轴 Tri-Dexel 分层（2026-12-15）

- 新增 `src/Sim/ZMap/`：
  - `zmap_model`：XY 高度场（height[] + zBase + stockTop）、长方体/STL 毛坯生成；
  - `zmap_tool_envelope`：由回转母线解析计算刀具下表面 `zLower(r)`（平底/球头/圆角/锥度）；
  - `zmap_sweep`：三轴段扫掠，按网格节点取刀尖路径 + 下表面最低 Z 更新；非 +Z 刀轴 Rejected；
  - `zmap_surface`：顶面高度三角网 + 底面 + 四周边界墙，按 XY 质心归属 chunk。
- 显示管线复用：
  - `ChunkSnapshot` 增加 `kind=ZMap` 与带 halo 的子高度场；
  - `ChunkManager` 增加 `markDirtyZMap`、`createSnapshot(ZMapModel)`、按类型分派 rebuild；
  - `SegmentRebuildPipeline` 增加 ZMap 重载（动画逐段同步语义不变）；
  - `SimulationController` 的 5 个三轴演示 worker 与三轴 NC job 改用 ZMapModel +
    ZMapSweepProcessor，使用 `buildStockTileMeshes`（XY tile key `{x,y,0}`）首帧直显。
- 多轴保持 Tri-Dexel：
  - 五轴 S 件 worker 继续使用 `TriDexelModel + MotionSegmentProcessor`；
  - 新增 `Sim/Common/simulation_mode.h` 明确 `ThreeAxis→ZMap`、
    `FourAxis/ThreePlusTwo/FiveAxisLinked→TriDexel`；
  - NC parser 仍拒绝非零 A/C（多轴 NC 运动学未接入），错误消息明确提示走 Tri-Dexel。
- 测试：
  - 新增 `test_sim_zmap`（模型、刀具下表面、扫掠槽/球头、非 +Z 拒绝、2.5D chunk、表面网格、模式映射）；
  - 5 个三轴演示测试与 `test_nc_milling_demo` 改为 Z-MAP 探针；
  - 全量 `ctest` **58/58 通过**。
- 性能：真实 NC 200 块 1.0 mm：sim 400 ms（GPU 旧路径）→ 16 ms，rebuild 78 ms。

### P. 仿真计算与视图更新解耦（8 ms 帧预算，2026-12-15）

- 动画 worker（S 件、3 轴双刀、球头下刀、铣圆/铣方/铣三角）：
  - 每帧 `frameStart = now()`；在 `frameMsSince(frameStart) < 8 ms` 内连续处理运动段，
    每段只 `proc.process(...)` 修改模型并标记 dirty Chunk；至少处理 1 段避免停顿；
  - 帧末统一 `settleAnimationFrame` 重建本帧累积的所有 dirty Chunk（最多一次），
    再 `postSimulationFrame(pages, lastPose)` 原子更新页与刀具，`postProgress` 按帧推进；
  - 去掉原来的逐段 settle + 逐段 post，避免“每处理一个刀位点刷新一次网格”。
- Z-MAP NC job：
  - 每帧 8 ms 预算内处理尽量多 NC 运动块（含圆弧弦段），只更新高度场与 `markDirtyZMap`；
  - 帧末 `rebuildDirtyParallel` 最多一次并 `emitPreview` 一次；`finalOnlyBatch`
    继续跳过中间帧，仅在收尾重建预览；
  - 用 8 ms 帧片取代固定 10% 里程碑预览，`previewPercentStep`/`batchPerPreview`
    作为兼容字段保留。
- 回放时间轴：
  - `ScrubFrame` 增加 `segmentStep`；`postTimelineStep` 接受跳段递增的批次帧；
  - `seek(step)` 映射到 `segmentStep <= step` 的最后一个显示帧，回放粒度与视图帧一致。
- 验证：全量 58/58 通过；真实 NC 200 块 1.0 mm 约 4 次预览（初始 + 2 个帧片 + 最终），
  sim 约 16 ms、rebuild 约 0.14 s。

### Q. Z-MAP 槽壁条纹凸起修复（2026-12-15）

- 现象：三轴铣圆等案例的圆柱槽壁画成一圈斜三角锯齿/条纹凸起。
- 根因：Z-MAP 表面按普通双线性三角网连接 18/20 高度节点，1 mm 网格上的立铣刀
  竖直台阶（2 mm）落在一个单元内，形成大量近乎竖直但朝向交替的三角面片；
  平顶三角形判为毛坯色、斜面三角形判为切削色，外观呈梳齿条纹。
- 修复：`zmap_surface.cpp` 对高度差显著（最大相邻高度间隙 ≥ 0.6×range 且
  ≥ 0.5×网格）的台阶单元改用 marching-squares 式重建：
  - 高/低两个平台多边形（保留真实角点高度）；
  - 在高低过渡边的中点等值线处生成竖直壁四边形，连续拼接成圆柱壁；
  - 对角鞍点按中心高度选择连通侧，另一侧拆成角点三角片。
- 回归：`test_flat_circle_demo` 新增断言：槽壁存在 >50 个竖直壁三角形，
  不存在横跨 18..20 的斜顶面三角；全量 58/58 通过。

### R. 三轴数据模型下拉选择（2026-12-15）

- Ribbon「仿真 → 模型」新增 `AxisModelSelector` 下拉框：`2.5D Z-MAP` / `Tri-Dexel`；
  `SimulationController::threeAxisModel`（0/1，默认 0=Z-MAP）在下次运行生效。
- 三轴演示（双刀、球头下刀、铣圆/方/三角）：选择 Tri-Dexel 时走通用
  `runWorkerTriDexelDemo`（TriDexelModel + MotionSegmentProcessor + 3D chunk 显示），
  保留原有扫掠体、回放时间轴和 8 ms 帧预算；选择 Z-MAP 时继续走 ZMap 路径。
- 三轴 NC：`NcMillingJob::dataModel` 分派；Tri-Dexel 分支使用 Tri-Dexel 毛坯、
  MotionSegmentProcessor(roiFastPath)、3D chunk 重建与 8 ms 帧预算，保留
  `summary.triDexelStock` 供测试；Z-MAP 分支保持不变。
- 五轴 S 件仍固定 Tri-Dexel，不受下拉框影响。
- 新增 NC Tri-Dexel 模式回归（52→54 checks）；全量 58/58 通过。

### S. NC 大案例：只看结果 5 次刷新 + 动画回放速度/进度控制（2026-12-15）

- 只看结果（`finalOnly=true`）：`NcMillingJob::finalOnlyBatch=true`，过程中跳过
  所有中间 Chunk 重建与网格刷新，只在全部运动完成后重建/提交最终网格一次
  （初始毛坯显示后 1 次更新；2026-12-15 调整，原 20/40/60/80/100% 五次里程碑已取消）。
- 动画模式：NC 按 8 ms 帧预算刷新并记录分页时间轴：
  - `postNcTimelineBegin` 记录初始页集合/初始刀位；
  - `postNcTimelineFrame` 记录每帧页增量、移除页、进度块数、刀位；
  - 回放 `applyPageScrubFrame` 支持任意跳转（与当前页镜像比较只传差异页），
    顺序播放时只应用单帧页增量，避免每帧重建整模型。
- 回放控制：
  - 进度条对仿真完成数据可拖动（`seek(block)` 映射到不晚于该块号的最后时间轴帧）；
  - 新增播放/暂停 `playTimeline/pauseTimeline/toggleTimelinePlayback`；
  - 新增 Ribbon「速度」滑块 `playbackSpeed`（2%–100%，100%=最大速度，`QTimer` 驱动）；
  - 仿真叠层保留播放按钮与进度条；动画速度滑块位于 Ribbon「控制/重置」右侧；运行中禁用播放，完成后可回放。
- 验证：`test_sim_nc_milling_demo` 覆盖 finalOnly 仅初始 + 最终 2 次页回调
  （Z-MAP 与 Tri-Dexel 两分支）；全量 `ctest` 58/58 通过。

### U. Ribbon 动画速度滑块（2026-12-15）

- Ribbon「仿真 → 速度」新增 `PlaybackSpeedSlider`，位于「控制（暂停/重置）」右侧；
  滑块范围 2%–100%，默认 100% = 最大速度，实时生效。
- 滑块只改变显示节奏（面片刷新/回放帧率），不传参给 worker，不影响 Tri-Dexel /
  Z-MAP 数据仿真与扫掠计算：
  - 100%：沿用实时帧直推（最大速度）；
  - <100%：实时帧不直接刷新视口，GUI 按滑块间隔从分页/Chunk 时间轴取帧播放，
    worker 继续全速计算并写入时间轴缓冲；仿真结束后回放继续按该速度播放；
  - 进度条拖动（seek）与播放/暂停按钮保留。
- 演示动画改为每段一帧时间轴（36–60 段可完整慢放），NC 仍按 8 ms 帧片记录时间轴。
- 叠层移除了旧速度下拉框，避免与 Ribbon 滑块重复。

### V. 铣圆案例改为两层分层铣削（2026-12-15）

- `buildFlatCircleDemo()`：第一层整圆 z=18（切深 2 mm）→ 起点竖直下刀到 z=16 →
  第二层整圆 z=16（总切深 4 mm）；poses 总数 2n+2，运动段 2n+1（n=48 → 97 段）。
- 扫掠体按两层分别构建连续包络再合并；Z-MAP 与 Tri-Dexel 模式共用新刀路。
- 测试更新：第一层单独加工槽底 z=18，最终槽底 z=16；共 706 checks 通过；
  全量 58/58 通过。

### W. NC 多刀具 T1/T2 与小刀具网格自适应（2026-12-15）

- NC 解析器识别 `T` 地址与 `M06`，`NcMove` 记录当前生效刀号；`NcMillingJob` 增加
  `tools` 刀表（按 T 号配置 D/L/R，缺省回落默认参数）与 `NcToolSpec`。
- Z-MAP / Tri-Dexel 两个 NC 分支均按当前运动块刀号切换刀具母线、刀具网格与
  GPU/解析扫掠；换刀时回调 `onToolMesh`，控制器同步更新实时/时间轴刀具显示。
- 「NC 文件仿真」对话框新增 T2 刀具 D/L/R 输入（默认 D2/L10/R0），T1 保持原有字段；
  start 时把两把刀参数一起传入。
- 小刀具自动细化网格：`adaptGridToSmallTool=true` 时按已用最小刀径 D/10 尝试细化
  ZMap/Tri-Dexel 采样步长，节点数不超过 `maxAdaptiveGridNodes=250000` 才启用；
  38×32 的 01_Depth 案例（T1 D3 / T2 D2）自动使用约 0.2 mm 网格，减小圆弧壁台阶。
- 新增多刀测试：`T1 Ø6 / T2 Ø2` 各自槽宽 6 / 2 mm，验证 ZMap 与 Tri-Dexel 两模式
  均按 M06 切刀径；`test_sim_nc_milling_demo` 54→80 checks；全量 58/58 通过。

### X. Tri-Dexel 负坐标解析求交修复（2026-12-15）

- 问题：01_Depth 等毛坯位于负 X/Y/Z 坐标区的案例，Tri-Dexel 模式局部仍出现未铣
  空洞与壁底锯齿；ZMap 模式正常。诊断确认 X/Y 向 Dexel 扫掠在负坐标侧丢失覆盖。
- 根因：解析扫掠深度 `t` 是「射线起点深度分量为 0、方向 +轴」的世界坐标，可正可负；
  `sweep_corrected_shaders.h`（GL3.3 与 SSBO 两版 `nearestRoot`/`intersectArc`）及
  `analytic_surface.cpp`（`nearestRoot`/环面 Newton）错误丢弃 `t < 0` 的根。
  正坐标侧/原点测试未覆盖，既有测试只对 Z 向原点刀位做对照。
- 修复：删除负根过滤；`test_sweep_gpu_corrected` 新增负坐标平底刀三向对照、负坐标
  球头刀解析深度断言、负坐标移动扫掠对照（302 checks 通过）；全量 ctest 58/58。

### Y. NC「只看结果」取消 5 次里程碑更新（2026-12-15）

- `NcMillingJob::finalOnlyBatch=true`：Z-MAP 与 Tri-Dexel 分支均移除 20/40/60/80/100%
  里程碑断点与中间 `rebuildDirtyParallel` / `emitPreview`；循环只推进模型/progress/刀位，
  收尾统一重建并 `emitPreview` 最终网格一次。
- 动画模式保持不变：仍按 8 ms 帧片重建 dirty chunk 并记录分页时间轴。
- 测试：`test_sim_nc_milling_demo` 的 finalOnly 断言由 5 次页回调改为 2 次
  （初始毛坯 + 最终），并新增 Tri-Dexel finalOnly 分支校验（83 checks 通过）。

### Z. 三轴综合测试（同一毛坯）（2026-12-15）

- `three_axis_demo.h/.cpp` 抽取圆/方/三角/直线/球头下刀 op 构造器，新增
  `ThreeAxisCombinedDemo` / `buildThreeAxisCombinedDemo()`：150×80×20 毛坯，
  两层圆环 (24,24) r=15 z=18→16、方环 (70,24) 边长30、三角环 (114,24) 边长30、
  平底直线 y=58、球头直线 y=70（x=34→134）、球头下刀 (14,64) z=18→14；
  共 6 工序 213 段，先平底刀后球头刀只换刀一次。
- SimulationController 新增 `Scenario::ThreeAxisCombined` / `runCombinedDemo()` /
  `runWorkerCombined()`：Z-MAP 多工序执行 + 分工具扫掠包络；Tri-Dexel 走通用
  多工序 `runWorkerTriDexelDemo`。Ribbon「三轴切削」新增「3轴综合测试」按钮。
- 新增 `tests/sim/test_three_axis_combined_demo.cpp`（274 checks）：校验总段数、
  全部段 Applied、各特征槽底/槽宽/岛顶高度与特征间原始顶面不变；
  全量 ctest 59/59 通过。
