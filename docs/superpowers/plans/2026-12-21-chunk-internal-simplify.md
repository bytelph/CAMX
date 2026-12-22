# 仿真重建网格块内简化（显示 + 导出）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 仿真结束后对最终真值整模型表面按显示 Chunk 网格切块，在每个 Chunk 内部用 CGAL 做边界顶点固定的局部简化，简化后的同一份 Chunk 网格同时用于最终显示页和 STL 导出（不做全局简化）。

**Architecture:** 新增 `src/Sim/Export/chunk_simplify.*`：阶段 A 复用闭合基础表面预检；阶段 B 按三角形质心+边界钳制把整模型表面切到显示 Chunk 网格（ZMap 2.5D / TriDexel 3D）；阶段 C 每块独立转 open `Surface_mesh`，border edge 标 constrained、border vertex 靠 `Constrained_placement` 固定，内部特征棱 constrained，GH QEM + PolyhedralEnvelope(ε) + BoundedNormalChange 折叠（最多 3 次 ε 减半重试），校验边界顶点/边不变与双程偏差后输出 flat-shaded `ChunkMesh`，失败块回退基础块；阶段 D 直接拼接输出 `exportMesh`（无全局简化）。`SimulationController` 在 worker 收尾提交最终真值整模型网格与 Chunk 布局，后台线程运行 `simplifyChunksLocal`，完成后用简化块替换最终显示页并缓存供导出；中间回放帧保持原网格。

**Tech Stack:** C++17、MSVC 2022、CMake、Qt 6.8.3 Quick/QML、CGAL 6.1.3（EPICK + Surface_mesh + Surface_mesh_simplification + PMP）、既有 `Sim/Export` 助手。

**Spec:** `docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md`

## Global Constraints

- 遵循 `docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md`；冲突以 spec 为准。
- `src/Sim` Qt-free / OCCT-free；新 CGAL 头文件只允许出现在 `src/Sim/Export/chunk_simplify_cgal.cpp`；公开头不暴露 CGAL 类型。
- 边界顶点保持不动：每个 Chunk 所有 border edge 标 constrained；border vertex 位置由 placement 固定；输出前校验边界顶点坐标集合与边界边集合不变，违反该块回退未简化基础块。
- 分块规则：`idx = floor((centroid_axis - origin_axis)/chunkSize - 1e-9)`，钳制到 `[0, ceil((layoutBounds.max_axis - origin_axis)/chunkSize) - 1]`；ZMap `twoPointFiveAxis=true` 时 z 键恒 0；TriDexel 用 x/y/z 三维。
- 容限：`toleranceMm<=0` 时 `clamp(0.02 * dexelStepMm, 0.001, 0.02)`；`slack = max(1e-5, 8*FLT_EPSILON*maxAbsCoord)`；每块 QEM 最多 3 次尝试（ε、ε/2、ε/4），失败回退基础块并 `fallbackChunks++`。
- 特征约束：块内部边二面角 > `featureAngleDeg`（默认 30°）标 constrained；退化法线边也 constrained。
- 基础表面预检优先于 CGAL 未启用提示；错误文案沿用现有：`"没有可导出的网格"`、`"输入网格不闭合：N 条开放边"`、`"输入网格非流形：N 条非流形边"`、`"已取消"`、`"CGAL 未启用（CAMX_WITH_CGAL=OFF）"`。
- 导出 STL 直接 `writeBinaryStl(exportMesh)`（同一批简化块拼接），不做任何全局简化/全局重焊。
- 现有全局 `simplifyMeshForExport` API/测试保留；GUI 不再调用它。
- 构建/测试命令：`cmake --build build --config Release --target <target>`；`ctest --test-dir build -C Release -R <regex> --output-on-failure`；`build` 为 VS 17 2022 / Qt `D:/Qt/6.8.3/msvc2022_64` / `CAMX_BUILD_TESTS=ON`；CGAL OFF 用已有 `build-nocgal`。

## Review Focus

1. **块边界固定与块间无裂缝**：块边界顶点被移动/删除或边界边改变会导致相邻块破缝。→ Task 2/3 的 `chunkPlanarBoxBoundaryFixed`、`chunkFlatCircleZMap`（简化块合并后 `weldExportMesh` 必须闭合）。
2. **毛坯最大边界平面上的三角形分块越界**：质心恰在 `max` 平面时必须归入最后一块，不能多出越界 Chunk N。→ Task 2 的 `chunkKeysWithinLayoutBounds`。
3. **开放块 CGAL 行为/异常块回退**：open `Surface_mesh` 上边界约束/QEM/包络必须可用，单块失败不得拖垮整体或破坏水密。→ Task 3 的 `chunkCurvedSphere`、`chunkTriDexelBallHole`、`chunkRetryAndFallbackContract`。
4. **最终帧显示更新竞态**：后台简化完成时用户可能已 seek 到其他帧/重置/重开仿真；只有最终帧显示简化块，旧 generation 结果不得覆盖新结果或写出旧 STL。→ Task 5 的控制器代码检查 + 手动验证清单；Task 3 `chunkCancel` 覆盖核心取消。
5. **开放基础表面**：ZMap 球头刀类真值整模型本身不闭合（3AxisTwoLines 16/ BallHole 96/ Combined 112 条开放边），任务必须拒绝且不替换显示，导出给出真实开放边数量。→ Task 2/3 的 `chunkOpenBaseRejected`。

---

### Task 1: `chunk_simplify` 公开接口 + 基础预检 + stub + CMake/测试骨架

**Files:**
- Create: `src/Sim/Export/chunk_simplify.h`
- Create: `src/Sim/Export/chunk_simplify_stub.cpp`
- Modify: `src/Sim/CMakeLists.txt`（新增 `chunk_simplify.h`；`CAMX_CGAL_ENABLED` 时加 `chunk_simplify_cgal.cpp` 并加 `/bigobj`，否则加 `chunk_simplify_stub.cpp`）
- Create: `tests/sim/test_chunk_simplify.cpp`
- Modify: `tests/sim/CMakeLists.txt`（新增 `test_sim_chunk_simplify` target、`/utf-8` 列表、`add_test(NAME sim.chunk_simplify ...)`，`CAMX_CGAL_ENABLED` 时定义 `CAMX_HAS_CGAL=1`）

**Interfaces:**
- Produces（后续任务依赖，字段/签名逐字一致）：

```cpp
namespace camx::sim {

struct ChunkSimplifyParams {
    double toleranceMm = 0.0;
    double autoToleranceRatio = 0.02;
    double dexelStepMm = 0.0;
    double featureAngleDeg = 30.0;
    double weldEpsilonMm = 0.0;
    Vec3 chunkOrigin{0.0, 0.0, 0.0};
    double chunkSize = 10.0;
    Aabb layoutBounds{};
    bool twoPointFiveAxis = false;
    std::size_t workerThreads = 0;
};

struct ChunkSimplifyReport {
    bool ok = false;
    bool cancelled = false;
    std::string error;
    std::string warning;
    std::size_t chunkCount = 0;
    std::size_t simplifiedChunks = 0;
    std::size_t fallbackChunks = 0;
    std::size_t retriedChunks = 0;
    std::size_t inputTriangles = 0;
    std::size_t outputTriangles = 0;
    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0;
    double maxDeviationInToOutMm = 0.0;
    double elapsedMs = 0.0;
};

struct ChunkSimplifyResult {
    std::map<ChunkCoord, ChunkMesh> chunks;
    TriMesh exportMesh;
    ChunkSimplifyReport report;
};

ChunkSimplifyResult simplifyChunksLocal(const TriMesh& fullTruthMesh,
                                        const ChunkSimplifyParams& params,
                                        const std::atomic<bool>* cancel = nullptr);

} // namespace camx::sim
```

- stub (`chunk_simplify_stub.cpp`) 行为：
  1. 若 `cancel` 置位 → `cancelled=true, error="已取消"`, 返回；
  2. 用 `weldExportMesh(fullTruthMesh, weldParams)` 做基础预检（weldParams 仅取 `weldEpsilonMm`）；填充 `report.inputTriangles`；`weld.ok==false` → `ok=false, error=weld.error`, 返回；
  3. 基础通过 → `report.inputTriangles=weld.weldedTriangles`, `ok=false, error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`, 返回。

- [ ] **Step 1: 写失败测试**（`tests/sim/test_chunk_simplify.cpp`，沿用 `test_runner.h`）

辅助网格生成器（测试内匿名命名空间，可复用 `test_mesh_simplify.cpp` 写法）：
- `TriMesh makeGridBoxSoup(int n, double side)`：`[0,side]^3` 六面 `n×n` 细分 flat-shaded 外向（同现有测试生成器）。
- `TriMesh makeOpenCubeSoup()`：`makeGridBoxSoup(1,2.0)` 去掉一个三角形。

断言：
- `emptyBaseRejected`：`simplifyChunksLocal(TriMesh{}, {})` → `!report.ok`，`report.error=="没有可导出的网格"`。
- `openBasePrecheckBeforeCgalOff`：`simplifyChunksLocal(makeOpenCubeSoup(), {})` → `!report.ok`，`report.error.find("不闭合")!=npos`（ON/OFF 两构建都必须如此）。
- `closedBaseCgalOffOrCgalDisabled`：`r = simplifyChunksLocal(makeGridBoxSoup(1,2.0), {})`：
  - `#ifndef CAMX_HAS_CGAL`：`!r.report.ok`、`r.report.error=="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`、`r.report.inputTriangles==12u`、`r.chunks.empty()`、`r.exportMesh.triangles.empty()`；
  - `#ifdef CAMX_HAS_CGAL`：只断言 `r.report.inputTriangles==12u`（后续任务覆盖 ok 路径）。
- `cancelledBase`：`std::atomic<bool> cancel{true}` 调 `simplifyChunksLocal(closedBox, {}, &cancel)` → `r.report.cancelled && !r.report.ok && r.report.error=="已取消"`（两构建）。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`
Expected: 编译失败（`Sim/Export/chunk_simplify.h` / `simplifyChunksLocal` 未定义）。

- [ ] **Step 3: 实现接口、stub 与 CMake**

创建 `chunk_simplify.h`（含 `#include "Sim/Chunk/chunk.h"`、`"Sim/Chunk/chunk_coord.h"`、`"Sim/Common/sim_types.h"`、`<atomic> <cstddef> <map> <string>`）；实现 stub；CMake 用既有 `CAMX_CGAL_ENABLED` 分支，并给 `Export/chunk_simplify_cgal.cpp` 同样 `/bigobj` 属性（与 `mesh_simplify_cgal.cpp` 同样设置+include 路径已有 target 级设置，无需重复加？`target_include_directories`/定义在 `if(CAMX_CGAL_ENABLED)` 块内已设置一次，可在同一块追加源文件）。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`；`ctest --test-dir build -C Release -R sim.chunk_simplify --output-on-failure`
Expected: PASS。再在 `build-nocgal` 构建该目标并运行，PASS（stub 分支）。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Export/chunk_simplify.h src/Sim/Export/chunk_simplify_stub.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt tests/sim/test_chunk_simplify.cpp
git commit -m "feat(sim): chunk-local simplification API and stub"
```

---

### Task 2: 按 Chunk 切分 + 块内 CGAL 简化（平面/边界固定）+ 水密合并

**Files:**
- Create: `src/Sim/Export/chunk_simplify_common.cpp`（不依赖 CGAL：分块切分、`ChunkMesh` 输出、`mergeExportChunks` 拼接）
- Create: `src/Sim/Export/chunk_simplify_cgal.cpp`
- Modify: `src/Sim/CMakeLists.txt`（`chunk_simplify_common.cpp` 始终加入）
- Modify: `tests/sim/test_chunk_simplify.cpp`

**Interfaces:**
- Consumes: Task 1 `ChunkSimplifyParams/Report/Result/simplifyChunksLocal`、`weldExportMesh`、`mergeExportChunks`。
- Produces: `simplifyChunksLocal` CGAL 实现（含分块、边界固定 QEM、边界校验/回退、输出 chunks/exportMesh/report）。本任务先完成平面/常规块路径；Task 3 补齐曲面重试/指标/并行细节（接口不变）。

实现要点（本任务必达）：
1. 阶段 A：`weldExportMesh(fullTruthMesh, p)`（p 取 weldEpsilonMm）预检闭合/流形；失败填 report.inputTriangles/error 返回；计算 `maxAbsCoord`、`tol`、`slack`。
2. 阶段 B 分块（`chunk_simplify_common.cpp`）：
   - 归一化 `layoutBounds`：若 `params.layoutBounds.empty()` 用 `fullTruthMesh.boundingBox()`；
   - 对每个基础三角形：`cen=(a+b+c)/3`；`floor((cen-axis - origin)/chunkSize - 1e-9)`，钳制 `0..ceil((layoutBounds.max_axis - origin_axis)/chunkSize)-1`（axis 极小保护：若 extent<=0 则 maxIdx=0）；`twoPointFiveAxis=true` 时 `z=0`；
   - 每块保存三角形顶点（double）列表；基础块 `ChunkMesh` 生成函数：flat-shaded 顶点（位置 float + 面法线 float，按 `(位置,法线)` 量化 1e-6 去重同 `ChunkMeshBuilder` 风格），`indices` 顺序升序；`bounds` 取该块三角形 float 顶点 AABB；`sourceTriDexelVersion/meshVersion` 默认 0。
3. 阶段 C 每块（先串行；Task 3 并行）：
   - 用块三角形转换为 `std::vector<Point3>` + `std::vector<std::vector<size_t>> polygons`（共享基础顶点索引；块内按位置焊接兜底），`PMP::repair_polygon_soup` 后 `PMP::is_polygon_soup_a_polygon_mesh`，`PMP::polygon_soup_to_polygon_mesh` 生成 open `Surface_mesh`；保持原绕向，**不调用** `orient_polygon_soup`、不要求 closed；检查 `CGAL::is_valid_polygon_mesh`、`PMP::non_manifold_vertices` 为空、无退化面；失败 → 该块回退基础块（`fallbackChunks++`）。
   - 记录输入边界顶点集合与边界边集合（边界边 = 只有 1 个相邻面的边；用位置量化的 vertex key 表示边 (key1,key2) 排序对）。
   - `ecm`：所有 border edge = true；内部边若两面法线夹角 > `featureAngleDeg` 或法线退化 = true。
   - QEM：`GarlandHeckbert_plane_policies<SurfaceMesh, Kernel>` + `Constrained_placement<PlacementBase, decltype(ecm)>` + `Bounded_normal_change_filter<>` + `Polyhedral_envelope_filter<Kernel, BaseFilter>(eps, BaseFilter())`；停止谓词 `ExportStopPredicate`（`cancel` 置位停，无 maxFaces）；`SMS::edge_collapse`。
   - 校验：`is_valid_polygon_mesh`、非流形顶点为空、无退化面（叉积² ≤4e-24）；输出边界顶点坐标集合（量化 1e-9）与输入完全一致且数量一致；输出边界边（量化坐标对集合）与输入一致；失败则按 ε/2 重试最多 3 次（`retriedChunks` 记录至少重试一次的块），仍失败回退基础块；取消则返回 `cancelled=true, ok=false, error="已取消"`。
   - 输出简化块 `ChunkMesh`（flat-shaded，与基础块输出函数同规则，三角形绕向保持）。
4. 阶段 D：`chunks` map 升序；`report.chunkCount=非空块数`、`simplifiedChunks=采用简化结果的块数`、`outputTriangles=Σ输出块三角形`、`inputTriangles=基础表面三角形`；`exportMesh = mergeExportChunks(chunks)`（`chunk_simplify_common.cpp` 复用或调用现有 `mergeExportChunks`；不重焊不简化）；`report.ok=true`。

- [ ] **Step 1: 写失败测试**（追加到 `tests/sim/test_chunk_simplify.cpp`）

`#ifdef CAMX_HAS_CGAL` 包裹以下正例；`#else` 保留 stub 断言。

1. `chunkPlanarBoxBoundaryFixed`：`raw = makeGridBoxSoup(10, 20.0)`（20×20×20，6×10×10×2=1200 三角形），`params = {origin{0,0,0}, chunkSize 10.0, layoutBounds{{0,0,0},{20,20,20}}, toleranceMm 0.01, workerThreads 1}`：
   - `r.report.ok`；`r.report.chunkCount > 1`；`r.report.outputTriangles < r.report.inputTriangles`；
   - `weldExportMesh(r.exportMesh, {})` → `ok`, `openEdges==0`, `nonManifoldEdges==0`；
   - `CHECK_NEAR(r.report.maxDeviationOutToInMm <= 0.01+1e-5)`、`maxDeviationInToOutMm` 同理；
   - 输出三角形集合与 `mergeExportChunks(r.chunks)` 的三角形数量/顶点位置（float 精度 1e-5）一致。
2. `chunkKeysWithinLayoutBounds`：对上面结果的所有 chunk key：`x` 在 `0..1`、`y` 在 `0..1`、`z` 在 `0..1`（不得出现 index 2 的越界块，验证 max 边界平面三角形钳制到 index 1）；另用 `layoutBounds{{0,0,0},{10,10,10}}` 的盒（`makeGridBoxSoup(4, 10.0)`，chunkSize 10）验证所有三角形都在 key `{0,0,0}`。
3. `chunkFlatCircleZMap`：`FlatCircleDemo demo = buildFlatCircleDemo(1.0, 24)`；跑完所有段 `ZMapSweepProcessor::process` 到 `demo.stock`；`full = reconstructZMapExportMesh(demo.stock)`；`params = {origin 0, chunkSize 10.0, layoutBounds demo.stock.bounds(), twoPointFiveAxis true, dexelStepMm 1.0, workerThreads 2}`：
   - `r.report.ok`；`r.report.outputTriangles < r.report.inputTriangles`；`chunkCount>1`；
   - 合并结果 `weldExportMesh(r.exportMesh, {})` → `ok`, `open=0, nm=0`（边界固定 + 块间无裂缝）；
   - 所有 chunk key `z==0`，x/y 不超过 `ceil((bounds.max-origin)/10)-1`；
   - 双程偏差 ≤ `0.02+1e-5`。
4. `chunkDeterminism`：同一 `chunkPlanarBoxBoundaryFixed` 输入/参数连续跑两次：`outputTriangles` 相等、`exportMesh.triangles.size()` 相等、`volume`（遍历有向体积）差 <1e-9。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`；预期链接/测试失败（`chunk_simplify_cgal.cpp` 未实现/`simplifyChunksLocal` 仅 stub）。

- [ ] **Step 3: 实现 `chunk_simplify_common.cpp` 与 `chunk_simplify_cgal.cpp`**

按上方实现要点；CGAL 头文件仅出现在 `chunk_simplify_cgal.cpp`；若开放网格上的 `GarlandHeckbert_plane_policies` 或 `Polyhedral_envelope_filter` 编译/运行不兼容，可先用等价的 QEM 代价/位置策略并在实现注释与报告中记录（保持边界约束、包络或双程偏差门限不变）。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`；`ctest --test-dir build -C Release -R sim.chunk_simplify --output-on-failure`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Export/chunk_simplify_common.cpp src/Sim/Export/chunk_simplify_cgal.cpp src/Sim/CMakeLists.txt tests/sim/test_chunk_simplify.cpp
git commit -m "feat(sim): chunk partition and boundary-fixed local CGAL simplification"
```

---

### Task 3: 曲面/特征约束/重试回退/并行/Tri-Dexel 与开放基础测试

**Files:**
- Modify: `src/Sim/Export/chunk_simplify_cgal.cpp`
- Modify: `src/Sim/Export/chunk_simplify_common.cpp`（如需帮助函数）
- Modify: `tests/sim/test_chunk_simplify.cpp`

**Interfaces:**
- Consumes: Task 2 `simplifyChunksLocal` 完整实现骨架。
- Produces: 完整 `ChunkSimplifyReport` 指标（maxDeviation/retriedChunks/fallbackChunks/elapsedMs）、特征约束、偏差校验/重试、线程并行、取消；CGAL OFF stub 路径测试保持。

实现要点：
- 每块 QEM 后计算双程偏差（AABB_tree 采样：顶点+重心+边中点；与全局管线同法），均需 ≤ `tol+slack`，否则 `eps` 减半重试（最多 3 次；`retriedChunks` 记录至少重试一次的非回退块）；三次均失败回退基础块并 `fallbackChunks++`，warning 追加块坐标与原因；`maxDeviation*` 取所有采用块/回退块与基础块的最大值（回退块偏差 0）。
- 并行：按块并行（`workerThreads==0` 时 `clamp(hardware_concurrency()-1,1,8)`；上限不超过块数），每个线程用原子索引领取任务，结果写入按 chunk 顺序的结果数组后汇总（保证确定性）；取消原子共享，检查点：块开始前与每块停止谓词。
- 报告 `elapsedMs` 用 `steady_clock`；`report.warning` 汇总回退块。
- `ChunkMesh` 输出版本字段可沿用 0；`exportMesh` 直接由 `mergeExportChunks(chunks)` 产生。

- [ ] **Step 1: 写失败测试**（追加）

`#ifdef CAMX_HAS_CGAL`：
1. `chunkCurvedSphere`：生成闭合外向 UV 球面 `radius=5.0, lat=32, lon=64`（约 3968 三角形，共享顶点，同现有测试写法）；`chunkSize=4.0`, `origin{0,0,0}`, `layoutBounds{{-5,-5,-5},{5,5,5}}`, `toleranceMm=0.05`, `workerThreads=2`：
   - `r.report.ok`；`r.report.chunkCount>1`；`r.report.outputTriangles < r.report.inputTriangles`；
   - `weldExportMesh(r.exportMesh, {})` → `ok`,`openEdges==0`,`nonManifoldEdges==0`；
   - `maxDeviationOutToInMm <= 0.05+1e-5`、`maxDeviationInToOutMm <= 0.05+1e-5`；
   - `r.report.elapsedMs > 0`。
2. `chunkTriDexelBallHole`：按现有 `test_mesh_simplify.cpp` 的 Tri-Dexel 场景生成 `TriDexelModel model=makeSolidStock(RectangularStockSpec{40,40,20},1.0)`，用 `BallHoleDemo` op + `BatchSweepProcessor::apply(model,{op},pool,nullptr)`，`full=reconstructTriDexelExportMesh(model)`；`params = {origin 0, chunkSize 10.0, layoutBounds triDexelModelAabb(model), twoPointFiveAxis false, dexelStepMm 1.0, workerThreads 2}`：
   - `r.report.ok`；`r.report.outputTriangles < r.report.inputTriangles`；合并网格 `weldExportMesh` closed（`open=0,nm=0`）；双程偏差 ≤ `0.02+1e-5`。
3. `chunkOpenBaseRejected`：构造 ZMap 球头下孔真值表面（`BallHoleDemo demo=buildBallHoleDemo(1.0,12)` 跑完 sweep → `full=reconstructZMapExportMesh(demo.stock)`，已知 96 条开放边）或简化为 `makeOpenCubeSoup()`：
   - 用 `BallHoleDemo` 时：`r.report.ok==false`、`r.report.error.find("不闭合")!=npos`、`r.chunks.empty()`、`r.exportMesh.triangles.empty()`；
   - 用 `makeOpenCubeSoup()` 时 `inputOpenEdges>0` 且 error 含数量文本（`"3 条开放边"`）。
4. `chunkRetryAndFallbackContract`：构造多块盒/球（`chunkCurvedSphere` 输入 + 较大 `toleranceMm=0.5`、`workerThreads=1`）：
   - 若 `r.report.ok`：`maxDeviationOutToInMm <= 0.5+1e-5` 且 `maxDeviationInToOutMm <= 0.5+1e-5`；`weldExportMesh(exportMesh)` closed；
   - 否则 `r.report.fallbackChunks > 0`（允许标记回退但不允许越界偏差的 ok 结果）。
5. `chunkCancelDuringJob`：`std::atomic<bool> cancel{false}`；可用独立 `std::thread` 在调用后极短延迟置位不保证确定性，因此至少测试入口置位 `cancel=true`：`cancelled==true`, `ok==false`, `error=="已取消"`, `chunks`/`exportMesh` 为空（两构建都测）。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`；预期新用例在完整实现前失败（偏差指标/特征/并行/TriDexel）。

- [ ] **Step 3: 实现完整曲面/特征/重试/并行/指标**

按上方要点实现；不要为通过测试放宽边界固定或双程偏差门限；若性能过慢记录基准并调并行/测试规模（记录到提交说明/注释）。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_chunk_simplify`；`ctest --test-dir build -C Release -R sim.chunk_simplify --output-on-failure`
Expected: PASS。CGAL OFF 构建 `build-nocgal` 构建并运行 `test_sim_chunk_simplify` PASS（stub 断言）。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Export/chunk_simplify_cgal.cpp src/Sim/Export/chunk_simplify_common.cpp tests/sim/test_chunk_simplify.cpp
git commit -m "feat(sim): curved chunk QEM, retry/fallback, parallel and Tri-Dexel tests"
```

---

### Task 4: NC 导出布局字段（`NcMillingSummary`）

**Files:**
- Modify: `src/Sim/Demo/nc_milling_demo.h`
- Modify: `src/Sim/Demo/nc_milling_demo.cpp`
- Modify: `tests/sim/test_nc_milling_demo.cpp`

**Interfaces:**
- Consumes: 现有 `NcMillingSummary`（已有 `exportMesh`、`effectiveDexelStep`）。
- Produces（Task 5 控制器使用，逐字一致）：
```cpp
// NcMillingSummary 新增字段
Vec3 exportChunkOrigin{0.0, 0.0, 0.0};
double exportChunkSize = 20.0;
Aabb exportLayoutBounds{};
bool exportTwoPointFiveAxis = false;
```
实现：
- ZMap 分支（`runNcMillingJob` 中 `ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize,1})`）：设置 `summary.exportChunkOrigin = stockAabb.min; summary.exportChunkSize = job.chunkSize; summary.exportLayoutBounds = stockAabb; summary.exportTwoPointFiveAxis = true;`
- TriDexel 分支：使用该分支实际的 ChunkManager 配置（`stockAabb.min` / `job.chunkSize`；若该分支 ChunkManager 不同则以实际配置为准）与 `summary.exportLayoutBounds = triDexelModelAabb(model)`（或该分支 stockAabb），`exportTwoPointFiveAxis=false`。
- 无论 `buildExportMesh` 是否开启都填这些布局字段（便宜）。

- [ ] **Step 1: 写失败测试**（`tests/sim/test_nc_milling_demo.cpp` 第一个正常运行用例，已有 `job.buildExportMesh = true`）：
  - `CHECK_NEAR(r.exportChunkOrigin.x, 0.0, 1e-12);`（blank `{0,0,0}..{100,60,20}`）y/z 同理；
  - `CHECK_NEAR(r.exportChunkSize, 20.0, 1e-12);`
  - `CHECK(r.exportTwoPointFiveAxis);`
  - `CHECK_NEAR(r.exportLayoutBounds.min.x, 0.0, 1e-9); CHECK_NEAR(r.exportLayoutBounds.max.x, 100.0, 1e-9); ... max.y=60, max.z=20`。
  - 若该文件已有 TriDexel 分支测试（`job.dataModel = SimulationModelKind::TriDexel`），在其最终 summary 断言 `!r.exportTwoPointFiveAxis` 且 `exportChunkSize>0`；没有则在第一个用例附近加一个 `job.dataModel = TriDexel` 的轻量 job 断言。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_nc_milling_demo`
Expected: 编译失败（新字段不存在）。

- [ ] **Step 3: 实现字段与赋值**

按 Interfaces；确认 ZMap/TriDexel 两个成功分支都赋值（在 summary.ok=true 返回前），并保留现有 `exportMesh` 行为。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_nc_milling_demo`；`ctest --test-dir build -C Release -R sim.nc_milling_demo --output-on-failure`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Demo/nc_milling_demo.h src/Sim/Demo/nc_milling_demo.cpp tests/sim/test_nc_milling_demo.cpp
git commit -m "feat(sim): return NC display chunk layout in summary"
```

---

### Task 5: SimulationController / 显示 / 导出接入块内简化

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`
- Modify: `src/Gui/qml/CamxWindow.qml`（如需状态文案调整）
- 可能修改：`tests/sim/test_mesh_simplify.cpp`（保留旧全局 API 测试，无需改动；若共享 helper 改动则同步）

**Interfaces:**
- Consumes: `simplifyChunksLocal`、`ChunkSimplifyParams/Result/Report`、`reconstructZMapExportMesh`、`reconstructTriDexelExportMesh`、`mergeExportChunks`、`NcMillingSummary` 新布局字段、`GraphicsViewport::simulationSetPages`、`pageOfChunk`/`mergeChunkList`。
- Produces: GUI 最终显示与导出均来自同一 `m_simplifiedChunks`/`m_exportMesh`；不再调用 `simplifyMeshForExport`。

实现要点：
1. **抓取参数**：各 worker 成功非暂停出口调用新 helper
   `postChunkSimplify(generation, baseMesh, params)`（替代 `postExportMesh`）：
   - 非 NC：
     - S（2 出口）与 TriDexelDemo（1 出口）：`baseMesh = reconstructTriDexelExportMesh(model)`；
       `params.chunkOrigin={0,0,0}`, `chunkSize=kChunkSize(10.0)`,
       `layoutBounds=triDexelModelAabb(model)`, `twoPointFiveAxis=false`,
       `dexelStepMm=effectiveSamplingStepMm(model)`；
     - ZMap 分支（3Axis/BallHole/FlatCircle/SquareRing/TriangleRing/Combined 6 出口）：
       `baseMesh = reconstructZMapExportMesh(model)`；
       `origin{0,0,0}`, `chunkSize=kChunkSize`, `layoutBounds=model.bounds()`,
       `twoPointFiveAxis=true`, `dexelStepMm=effectiveSamplingStepMm(model)`；
     - `weldEpsilonMm` 默认 0；`featureAngleDeg=30`；`workerThreads` 默认 0。
   - NC：成功分支 `baseMesh = std::move(r.exportMesh)`；`params` 用
     `r.exportChunkOrigin/exportChunkSize/exportLayoutBounds/exportTwoPointFiveAxis`，
     `dexelStepMm = r.effectiveDexelStep>0? r.effectiveDexelStep : dexelStep`。
   - `postChunkSimplify` 在 GUI 线程 lambda 中执行 generation 检查、`cancelChunkJob(); clearChunkResult();`、启动 `m_chunkThread` 跑 `simplifyChunksLocal(*baseMesh, params, &m_chunkCancel)`；queued 回 `onChunkSimplifyFinished`。
   - 旧 `startExportJob`/`onSimplifyFinished`/`postExportMesh` 及全局 `m_simplifiedMesh` 替换为块内版本成员（可复用原线程成员名或重命名，但 `SimulationController.h` 保持 Q_PROPERTY 接口 `exportBusy/exportReady/exportStatus/exportToleranceMm/exportStockStl` 不变）。
2. **完成回调**（GUI 线程）：
   - join 线程；generation 不符丢弃；
   - `m_chunkJobRunning=false`；
   - 失败：`m_exportFailureReason=reason`，状态 `"网格简化失败：" + reason`（若有 pending 导出路径则 `"导出失败：" + reason` 并弹对应 toast/清 pending）；显示不变；清空缓存；
   - 成功：缓存 `m_simplifiedChunks = result.chunks`、`m_exportMesh = make_shared<TriMesh>(result.exportMesh)`、`m_simplifyReport=result.report`、`m_exportResultReady=true`、清 failureReason；
     - 用 `m_simplifiedChunks` 构建最终页集合：`map<ChunkCoord, vector<const ChunkMesh*>> groups` 按 `pageOfChunk` 分组 + `mergeChunkList` 生成 `vector<ChunkPageMesh>`；若当前显示的是最终帧（timeline 最后帧；无 timeline 时即最终结果画面）→ `m_viewport->simulationSetPages(m_stockBoundsGui, pages, false)`，并令 `m_simplifiedFinalApplied=true`；
     - 若有 pending 导出路径 → `writeExportFile(pendingPath)`（`writeBinaryStl(*m_exportMesh)`，成功状态含块数/前后面数，失败透传）；否则状态 `"网格简化完成（块内 K 块）：N→M 三角形"` 并 emit。
3. **最终帧回放一致**：
   - 成员：`std::map<ChunkCoord, ChunkMesh> m_simplifiedChunks; std::shared_ptr<const TriMesh> m_exportMesh; bool m_simplifiedFinalApplied=false;`
   - `applyScrubFrame`（Chunks 模式）：当 `m_simplifiedChunks` 非空且 `n == maxStep`（最后一帧，`m_scrubFrames.size()-1`）→ 用 `m_simplifiedChunks` 的指针表调用 `buildPageBatchPtrs` + `simulationSetPages(stockBounds, pages, false)` 替换可见块集合（仍设置 frame.pose/tool/updateSweptForStep），不再用原始 scrub 基线；其他帧不变。
   - `applyPageScrubFrame`（NC Pages 模式）：当 `m_simplifiedChunks` 非空且 `n == maxFrame` → 由 `m_simplifiedChunks` 按 `pageOfChunk` 合并成页集合（`simulationSetPages(..., false)` 整体替换），并更新 `m_pageScrubCurrent`/`m_pageScrubMirrorValid=false`（或完成后续页镜像重建最小实现）；其他帧保持原逻辑。
   - `seek()` 早退条件：`if (target == m_scrubAppliedStep && !(目标为最终帧 && !m_simplifiedChunks.empty() && !m_simplifiedFinalApplied)) return;`，确保简化晚于 seek 到最终帧时，再次 seek 最终帧能应用简化页。
   - `startScenario`/`reset`：`cancelChunkJob(); clearChunkResult();`（清缓存、failureReason、`m_simplifiedFinalApplied=false`，保持 tolerance）；析构取消并 join `m_chunkThread`。
4. **导出**：`exportStockStl` 逻辑保留，但就绪判断用 `m_exportResultReady && m_exportMesh`；`writeExportFile` 用 `*m_exportMesh` 写 STL（不做全局简化）；成功状态 `"已导出：file（块内简化 N→M 三角形，K 块，最大偏差 x mm）"`；`exportToleranceMm` 语义保持（任务启动时采样）。仿真运行中导出返回 `"导出失败：仿真尚未完成"`；背景简化中挂起待写路径。
5. QML：`onExportStatusChanged` 保留现存分支，并把现有 `"网格简化完成："` 判断改为前缀 `s.indexOf("网格简化完成") === 0`（以匹配新的 `"网格简化完成（块内 K 块）：..."`），与 `"网格简化失败："` 分别弹成功/失败气泡（标题“网格已简化（导出用）/网格简化失败”）；其余不变。

- [ ] **Step 1: 修改并编译**

Run: `cmake --build build --config Release --target CAMX`
Expected: `CAMX.exe` 链接成功（无新错误）。

- [ ] **Step 2: 回归 + CGAL OFF 构建**

Run:
```bash
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
cmake --build build-nocgal --config Release --target CAMX test_sim_chunk_simplify test_sim_nc_milling_demo test_sim_mesh_simplify
ctest --test-dir build-nocgal -C Release -R "sim\.(chunk_simplify|nc_milling_demo|mesh_simplify)" --output-on-failure
```
Expected: ON 全量通过；OFF 相关测试通过、CAMX 构建成功。

- [ ] **Step 3: 手动验证**

Run: `run_release.bat` 启动 CAMX：
1. 「平底刀铣圆」完成 → 等待“网格已简化（导出用，块内 K 块）…”气泡；视口最终帧网格变为简化网格（可切线框观察三角形明显减少）；「导出毛坯 STL…」成功，导出文件可被 STL 阅读器/导入模型打开为水密网格。
2. 逐段动画模式运行「平底刀铣圆」：动画中仍为原重建网格；仿真结束后最终帧显示简化网格；拖动 seek 到中间帧仍为原网格，seek 回最终帧显示简化网格。
3. 点击导出后立即重置/重新仿真：旧任务取消、旧结果不写出、状态正确；简化进行中点击导出会挂起并在完成后写出。
4. 球头竖直下刀（ZMap）：预期显示保持原网格，气泡“网格简化失败：输入网格不闭合：N 条开放边”，导出报同一真实原因而非“没有可导出结果”。

- [ ] **Step 4: Commit**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): chunk-local simplification for final display and STL export"
```
