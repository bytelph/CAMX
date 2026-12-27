# 仿真重建网格「块内简化」（显示 + 导出）设计

- 日期：2026-12-21
- 状态：待评审
- 适用代码：`src/Sim/Export/`、`src/Sim/Demo/nc_milling_demo.*`、`src/Gui/SimulationController.*`、`tests/sim/`
- 关系：取代 2026-12-21 `sim-mesh-simplify-design.md` 中"仿真结束后全局整模型简化、仅导出"的
  GUI 路径；该设计的 CGAL 简化/校验/STL 写代码可作为内部实现资产复用。

## 1. 背景与目标

用户明确要求（2026-12-21 澄清）：

- **不是整个网格全局简化，而是块内（按 Chunk）简化——这是重点**；
- 简化结果**同时用于显示和导出**：仿真结束后视口显示的就是简化后的分块网格，
  导出的 STL 使用同一份简化后的分块网格（不再另外做全局整模型简化）；
- **Chunk 边界顶点保持不动**（相邻块不出现裂缝）；
- **仿真结束后做一次**（运行中的逐段动画仍用原网格，不要求实时简化）。

当前最终显示网格是"未切削毛坯直显 tile + 切削重建 Chunk"拼接，块边界本身存在 T 型接点
（FlatCircle 分块拼接实测 356 条开放边）；直接在这些 Chunk 上块内简化虽然显示/导出一致，
但 STL 不水密，无法满足"后续加工/测量/与设计模型对比"的原有用途。因此最终帧采用统一
水密来源：由最终真值模型整模型重建表面 → 按 Chunk 网格切分 → 每块独立简化（边界固定）
→ 简化块网格同时用于显示页与 STL 导出。

### 目标

1. 仿真成功结束后（后台线程，不阻塞 GUI）完成一次块内简化：
   - 由最终真值模型整模型重建水密表面（ZMap / Tri-Dexel 各用已有整模型重建）；
   - 按显示 Chunk 网格（同一 origin / chunkSize / 2.5D 或 3D 键）用三角形质心切分成
     `map<ChunkCoord, ChunkMesh>` 基础块网格；
   - 每个 Chunk 独立用 CGAL 简化：**所有块边界边/顶点固定不动**，只简化块内部；
   - 输出简化后的 `ChunkMesh` 集合（显示用）与合并后的 STL 网格（导出用），二者几何完全一致。
2. 显示：简化完成后用简化块重建最终页集合替换视口最终画面（仍走现有分页显示，
   `ChunkCoord → pageOfChunk → mergeChunkList` 机制不变）；中间回放帧保持原网格，
   最终步被再次显示时使用简化块。
3. 导出：导出 STL 直接合并缓存的简化块网格（**不做全局简化/全局重网格**）；
   边界固定保证合并后与基础真值网格同拓扑（基础水密则导出水密）。
4. 边界固定可验证：每个 Chunk 输出后的边界顶点集合（数量+坐标）与输入基础块完全一致，
   块边界边不消失、不移动。
5. CGAL 关闭（`CAMX_WITH_CGAL=OFF`）时：不做块内简化，返回明确错误；
   显示保持现有原网格，导出行为与现有 stub 一致。

### 非目标

- 不在逐段动画运行中简化（运行中仍用原 Chunk 重建/显示路径）。
- 不做全局网格焊接/全局简化/全局重网格作为 GUI 导出路径（整模型重建只用于生成最终水密
  基础表面并按 Chunk 切分，不对整模型做简化）。
- 不修改 Tri-Dexel / ZMap 材料真值、Doe 布尔、扫掠、单 Chunk 重建数学。
- 不实现"导出不同时间快照"（当前只导出最终简化结果；后续可另立需求）。
- 不改变毛坯直显 tile 的显示/重建逻辑（最终帧整体改用统一整模型切分后的简化块）。
- 不修复 ZMap 尖锐台阶重建器的开放边界缺陷（见 §7 已知限制）；基础网格不水密时
  块内简化任务失败并保持原显示。

### 约束

- Sim 层（`Sim/Export/`）保持 Qt-free / OCCT-free；CGAL 仍集中在单一编译单元
  （遵循 `CAMX_WITH_CGAL` / `CGAL_DISABLE_GMP` 既有 CMake 配置）。
- 边界固定：块边界边标记为 constrained edge，且边界顶点位置由 placement 固定
  （`Constrained_placement` / 自定义 placement 返回原边界顶点位置）；不允许折叠边界顶点
  到其它位置、不允许删除边界顶点或边界边。
- 简化容限沿用：`toleranceMm<=0` 时 `clamp(0.02 * 有效采样步长, 0.001, 0.02)` mm；
  有效采样步长取最终模型真实网格步长（Tri-Dexel 三向 du/dv 最大值；ZMap dx/dy 最大值）。
- 特征约束：块内部边二面角 > `featureAngleDeg`（默认 30°）标记为 constrained，保护加工
  直棱/台阶/曲面交界；平面区域由 QEM 零误差折叠自然合并。
- 容差/数值余量：`slack = max(1e-5, 8*FLT_EPSILON*maxAbsCoord)`。
- 确定性：同一输入/参数得到一致的分块三角形集合（排序后比较）。

## 2. 方案比较（已在对话中确认选择）

### 方案 1（已选）：最终真值整模型切块 → 块内固定边界简化 → 显示/导出共用

如上。优点：显示=导出；边界固定且基础真值水密 → 合并水密；无全局简化；可并行按块处理。
代价：最终帧未切削区域不再是 2 三角形的毛坯直显 tile，而是统一整模型切分后的简化块；
最终帧需一次后台简化；沿用现有整模型重建的已知开放边限制。

### 方案 2（未选）：直接对现有最终显示 Chunk 网格做块内简化

改动小、保留毛坯直显 tile，但现有"直显 tile + 重建 Chunk"边界 T 型接点仍在，
导出 STL 不水密，无法满足原有测量/对比目标。

### 排除

- 全局简化整模型后再导出（用户明确否定；显示仍是原网格，导出与显示不一致）。
- 逐段动画实时块内简化（用户明确只在仿真结束后做一次；避免运行期性能预算问题）。

## 3. 数据流

```
仿真 worker 成功且非暂停收尾（所有场景同一模式）
  · 已有最终真值模型：ZMapModel& model 或 TriDexelModel model
  · 整模型重建水密基础表面：
      ZMap    → reconstructZMapExportMesh(model)   (buildZMapSurfaceMesh)
      TriDexel→ reconstructTriDexelExportMesh(model) (DexelSurfaceReconstructor 全模型)
  · 记录本次显示 Chunk 网格参数：origin、chunkSize、2.5D/3D 键类型、有效采样步长
  · postChunkSimplifyJob(generation, baseMesh, chunkLayout, effectiveStep)
  · 仍照旧 postSimulationFrame(原最终页) + postFinished(...)

GUI 线程收到任务
  · 校验 generation；cancel/清空旧任务与缓存
  · 后台线程运行 simplifyChunksLocal(baseMesh, params, cancel)：
      1) 基础水密/流形预检（复用 weldExportMesh/健康校验；不通过 → ok=false，显示不变）
      2) 整模型表面按三角形质心切分到 ChunkCoord（与显示网格同 origin/chunkSize；ZMap z=0）
      3) 每块独立 CGAL 简化和校验（块之间可并行；边界顶点/边固定）
      4) 输出 map<ChunkCoord, ChunkMesh> + 合并 TriMesh（导出用）+ 报告
  · queued 回 GUI，generation 通过后：
      - 缓存 simplifiedChunks / exportMesh / report
      - 用 simplifiedChunks 构建最终页集合 → viewport 整体替换最终页（fit=false）
      - 状态/气泡提示“网格已简化 N→M 三角形（块内，K 块）”
      - 若有待写导出路径 → 写同一份 exportMesh 的二进制 STL

导出（用户点击「导出毛坯 STL…」）
  · 无缓存且未完成 → 与现状相同错误提示（或正在简化则挂起待写）
  · 直接 writeBinaryStl(exportMesh)（不做任何全局简化/重网格）
```

## 4. 模块与接口

### 4.1 新增文件（Sim 层，Qt-free）

| 文件 | 内容 |
|---|---|
| `src/Sim/Export/chunk_simplify.h` | 块内简化公开接口/参数/报告/结果 |
| `src/Sim/Export/chunk_simplify_cgal.cpp` | **唯一**新包含 CGAL 的 TU：逐块 QEM/校验/输出（可复用 `mesh_simplify_cgal.cpp` 内的健康检查/偏差采样思路，或把公共 helper 拆为非公开头） |
| `src/Sim/Export/chunk_simplify_stub.cpp` | `CAMX_WITH_CGAL=OFF` 时返回明确错误 |
| `src/Sim/Export/chunk_simplify_common.cpp`（可选） | 不依赖 CGAL：整模型按质心切分为基础 Chunk、`ChunkMesh` 输出/合并，便于单测 |

旧全局导出路径：保留 `simplifyMeshForExport` / `writeBinaryStl` 作为库工具与现有测试资产；
`SimulationController` 的 GUI 显示/导出路径改为只调用新的 `simplifyChunksLocal` + `writeBinaryStl`
（不再调用全局 `simplifyMeshForExport`）。是否后续删除旧全局入口不在本次范围。

### 4.2 公开接口（`Sim/Export/chunk_simplify.h`）

```cpp
namespace camx::sim {

struct ChunkSimplifyParams {
    double toleranceMm = 0.0;          // <=0 自动：clamp(autoToleranceRatio*dexelStepMm, 0.001, 0.02)
    double autoToleranceRatio = 0.02;
    double dexelStepMm = 0.0;          // 有效采样步长
    double featureAngleDeg = 30.0;     // 块内特征棱约束二面角
    double weldEpsilonMm = 0.0;        // 0=自动（同阶段 1 容差公式）
    Vec3 chunkOrigin{0.0, 0.0, 0.0};   // 与显示 Chunk 网格一致的 origin
    double chunkSize = 10.0;           // 显示 Chunk 网格尺寸
    Aabb layoutBounds{};               // 显示网格覆盖的毛坯包围盒（分块索引范围/边界钳制用）
    bool twoPointFiveAxis = false;     // ZMap: 按 XY 质心分块、key.z=0；TriDexel: XYZ 三维
    std::size_t workerThreads = 0;     // 0=自动（受后台任务上限约束）
};

struct ChunkSimplifyReport {
    bool ok = false;
    bool cancelled = false;
    std::string error;
    std::string warning;
    std::size_t chunkCount = 0;
    std::size_t simplifiedChunks = 0;
    std::size_t fallbackChunks = 0;    // 单块失败回退为原始基础块的数量
    std::size_t retriedChunks = 0;     // 发生过 ε 减半重试的块数
    std::size_t inputTriangles = 0;
    std::size_t outputTriangles = 0;
    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0;
    double maxDeviationInToOutMm = 0.0;
    double elapsedMs = 0.0;
};

struct ChunkSimplifyResult {
    std::map<ChunkCoord, ChunkMesh> chunks; // 简化后（或失败回退）的显示块
    TriMesh exportMesh;                     // 同一批 chunks 直接合并（无全局简化/重焊）
    ChunkSimplifyReport report;
};

// 同步、线程安全、无全局状态；baseMesh 必须为闭合流形（水密）表面；
// cancel 在块间与每块 QEM 停止谓词中检查。
ChunkSimplifyResult simplifyChunksLocal(const TriMesh& fullTruthMesh,
                                        const ChunkSimplifyParams& params,
                                        const std::atomic<bool>* cancel = nullptr);

} // namespace camx::sim
```

错误/回退规则：

- 整模型基础表面不闭合/非流形/空：`ok=false`，`error` 复用现有中文诊断
  （优先“输入网格不闭合：N 条开放边”等）；GUI 保持原显示，导出报该真实原因。
- `CAMX_WITH_CGAL=OFF`：stub 仍先执行阶段 A 的焊接/预检并填充基础统计；
  基础网格预检失败时优先返回真实预检错误（与全局 stub 规则一致），否则返回
  `ok=false, error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`。
- 单块简化/校验失败：该块在使用前先按与全局管线相同的规则重试（最多 3 次尝试：
  ε、ε/2、ε/4，`retriedChunks` 统计有重试的块）；三次均失败则回退为未简化的基础切分块
  （几何不变、边界仍一致），`fallbackChunks++`，warning 记录；整体仍 `ok=true`
  （其他块照常简化）。
- `cancel` 置位：立即中止，`cancelled=true, ok=false`，无结果；GUI 丢弃。

## 5. 块内简化算法（`simplifyChunksLocal`）

### 阶段 A：基础表面校验

对 `fullTruthMesh` 用现有 `weldExportMesh`/健康检查逻辑确认闭合、流形、无退化面、
每个连通分量外向（复用已修复的逐分量校验）；失败直接返回错误。记录 `maxAbsCoord`。

### 阶段 B：按 Chunk 切分

- 遍历基础表面三角形，按质心 `cen = (a+b+c)/3` 计算 ChunkCoord：
  - `idx(v, axis) = floor((v - origin_axis) / chunkSize - 1e-9)`，再钳制到
    `[0, ceil((layoutBounds.max_axis - origin_axis) / chunkSize) - 1]`（与显示网格 tile 一样，
    恰好落在毛坯最大边界平面上的三角形归入最后一个 Chunk，避免多出越界的第 N 块）；
  - `twoPointFiveAxis == true`（ZMap）：x/y 按上式取整，`z = 0`；
  - 否则（TriDexel）：x/y/z 同公式三维取整并钳制。
- 同一 Chunk 收集三角形（保留原始顶点坐标 double→切分阶段内部用 double；输出 `ChunkMesh`
  时转 float，与现有显示一致）。三角形恰属一个 Chunk（质心规则）；相邻 Chunk 共享边界顶点
  坐标来自全局同一顶点 → 边界坐标逐位一致。
- 输出排序：ChunkCoord 升序；每块三角形按原 FullMesh 三角形顺序（确定性）。
- **跨块连接处理**：每个三角形只属于一个 Chunk；某个 Chunk 的三角形与邻块三角形相连的
  公共边/公共顶点，在本块局部网格里必然是边界边/边界顶点（邻块没有同块三角形来共享它），
  因此天然被 §5 C 的"边界边 constrained + 边界顶点固定"冻结；被多个块共享的顶点在每个
  所属块中都因邻接跨块边界边而是边界顶点。即使某个三角形几何上跨过 Chunk 平面伸入邻块
  AABB，规则不变。块内孤岛/多连通片同理各自冻结边界、只简化内部。输出后的边界校验
  （边界顶点集合与边界边集合不变）兜底，违反则整块回退。

### 阶段 C：逐块 CGAL 简化（每块独立）

对每个非空基础块：

1. **转 Surface_mesh**：按位置焊接（块内顶点已是共享的；仍做位置合并容差兜底），
   生成 open `Surface_mesh`；保持原绕向（不从零重新定向开放面片）；校验：
   - 无 >2 面的非流形边、无非流形顶点（`PMP::non_manifold_vertices`）、无退化面；
   - 若块本身拓扑异常：该块回退（`fallbackChunks++`）。
2. **边界固定**：
   - 所有 border edge（`is_border(halfedge)`）标记为 constrained edge；
   - 收集 border vertex 集合；placement 确保 border vertex 位置永远不变（见下）；
   - 边界边不参与折叠（CGAL constrained edges 不入优先队列且不会消失）。
3. **特征约束边**：块内部边按相邻两面法线夹角 > `params.featureAngleDeg` 标记 constrained；
   退化法线边也标记 constrained。
4. **QEM 折叠**（每块最多 3 次尝试：失败时 ε 减半重试，同全局管线）：
   - 代价/位置：`GarlandHeckbert_plane_policies<SurfaceMesh, Kernel>`；
   - 位置包装：`Constrained_placement` + 自定义保证：若待折叠边任一端点是 border vertex，
     则新位置固定为该 border vertex 原坐标（不允许边界顶点移动；若两端都是 border vertex
     且非 constrained 边，按 CGAL 规则跳过保证边界不被合并）；
   - 过滤：`Bounded_normal_change_filter` + `Polyhedral_envelope_filter(eps)`，
     `eps = toleranceUsedMm`；开放块同样建立该块三角面的 ε 包络，拒绝包络外的折叠；
   - 停止谓词：`cancel` 置位即停；否则一直折叠到无可接受边/队列耗尽（ε 内最大化简化）；
   - 如开放网格上 GH/包络策略的 CGAL 支持存在问题，实现者可在不改变边界固定/误差门限的
     前提下替换为等价 QEM 代价策略（需在报告/文档记录）。
5. **块级校验**（通过才采用简化结果，否则回退原始基础块）：
   - 拓扑：无退化面、无非流形边/顶点、连通分量数不变（或至少无异常拓扑）；
   - **边界固定**：对比输入基础块的边界顶点位置集合与输出边界顶点位置集合：
     数量相同且每个坐标在 1e-9 mm（或 float 输出前 double 比较）内一一匹配；
     边界边集合（按坐标规范化）保持不变；输出不得出现新的边界顶点；
   - 偏差：采样块输入/输出网格（顶点+重心+边中点）用 AABB 距离计算
     out-to-in 与 in-to-out 最大值，均需 ≤ `toleranceUsedMm + slack`；
   - 自交可选检查（块小，`PMP::does_self_intersect` 或跳过，见 §7 性能）。
6. **输出 `ChunkMesh`**：每个简化三角形输出 flat-shaded 顶点（3 个 `MeshVertex`，
   位置=double 转 float，法线=面法线 double→float；同一 (位置量化,法线量化) 可复用顶点索引，
   与 `ChunkMeshBuilder` 风格一致）；`bounds`、版本字段沿用基础块/当前版本占位；
   输出三角形绕向保持原绕向。`exportMesh` 由所有输出 `ChunkMesh` 直接按
   `mergeExportChunks` 拼接（不重新焊接、不重新简化）。
7. **并行**：使用 `std::thread`/TaskPool 按块并行（`workerThreads` 上限默认不超过
   硬件线程数-1 且 ≤8），每块独立 CGAL 对象；取消标志原子共享；结果按 ChunkCoord 汇总
   保证顺序确定性。

### 阶段 D：结果

`report.outputTriangles = Σ 简化块三角形数`；`inputTriangles = 基础表面三角形数`；
计算整模型偏差上界（取各块最大值）与耗时；返回 `chunks`、`exportMesh`、`report`。

## 6. GUI 集成（`SimulationController` / QML）

1. **抓取**：所有 worker 成功非暂停出口（S 批量/动画、TriDexelDemo、3Axis/BallHole/FlatCircle/
   SquareRing/TriangleRing/Combined 的 ZMap 分支、NC 的 `exportMesh`）把最终真值整模型表面
   作为 `baseMesh` 提交；同时携带 `ChunkSimplifyParams` 基础字段：
   - `chunkOrigin`、`chunkSize` 与对应显示 `ChunkManager` 网格一致（非 NC 默认
     `{0,0,0}` / 10.0；NC 用其 `stockAabb.min` / `job.chunkSize=20.0`，ZMap 2.5D）；
   - `layoutBounds` 为显示网格对应的毛坯包围盒（ZMap `model.bounds()`；TriDexel
     `triDexelModelAabb(model)` / NC 的 `stockAabb`）；
   - `twoPointFiveAxis`：ZMap 路径 true；TriDexel 路径 false；
   - `dexelStepMm = effectiveSamplingStepMm(model)`（NC 用 `r.effectiveDexelStep`）。
   - **NC 布局来源**：在 `NcMillingSummary` 增加 `Vec3 exportChunkOrigin`、`double exportChunkSize`、
     `Aabb exportLayoutBounds`、`bool exportTwoPointFiveAxis`，由 `runNcMillingJob` 在创建
     ChunkManager/最终模型的位置直接填入实际显示网格参数（ZMap 分支与 TriDexel 分支各自
     填写），控制器只读取 summary，不自行推导 origin；允许修改
     `src/Sim/Demo/nc_milling_demo.*`。
2. **后台任务**：复用现有 `m_exportThread`/`m_exportCancel` 生命周期（改名或扩展为
   `m_chunkJobThread` 均可）；`simplifyChunksLocal(...)`；generation 校验、reset/新仿真取消并 join。
3. **显示更新**：成功回 GUI 后缓存 `m_simplifiedChunks`、`m_simplifyReport`、`m_exportMesh`；
   用与 `buildPageBatch` 相同的分组（`pageOfChunk` + `mergeChunkList`）从 `m_simplifiedChunks`
   构造整页集合（replaceAll=true, fit=false），经视口 `simulationSetPages(m_stockBoundsGui, pages, false)`
   替换最终显示。
   - "最终帧"判定：时间轴最后一个帧（Chunks 模式对应 `segmentStep == m_totalSteps` 的最后一帧；
     Pages 模式 NC 最后一个 `PageScrubFrame`），即仿真结束用户看到的那一帧。
   - 简化完成时若当前显示的就是最终帧（无论实时帧还是 `m_seeking` 状态 seek/播放到最终帧），
     立即替换视口为简化页并记录"最终帧已应用简化"；若当前在其他帧则不打断，只缓存。
   - 之后用户 seek/播放到最终帧时（`applyScrubFrame`、`applyPageScrubFrame`、
     `applyTimelineFrame` 的最终帧分支）使用 `m_simplifiedChunks` 而非原始块；
     若最终帧已应用简化但 `seek()` 因 `target == m_scrubAppliedStep` 早退，不得跳过简化页；
     中间帧仍用原网格。
   - 重置/新仿真清空缓存与"已应用"标志。
4. **导出**：`exportStockStl` 直接 `writeBinaryStl(*m_exportMesh)`（同一份简化分块合并网格，
   无全局简化）；失败原因透传真实错误（输入网格不闭合等）；简化中挂起待写路径保持不变。
5. **状态/提示**：简化完成状态含块数/前后三角形数，例如
   `"网格简化完成（块内 K 块）：N→M 三角形"`；成功气泡“网格已简化（导出用）…”；
   失败/取消按现状（背景失败不冒充导出失败；用户点导出时展示真实原因）。
6. `CAMX_WITH_CGAL=OFF`：任务失败返回“CGAL 未启用”，显示保持现有最终页（不替换），导出报错。

## 7. 已知限制与风险

- **整模型开放边**：ZMap 球头刀类场景（球头竖直下孔 96、3轴双刀 16、3轴综合 112 条开放边）
  的整模型重建本身不闭合，阶段 A 预检会拒绝整个块内简化任务：显示保持现有网格，
  导出返回“输入网格不闭合：N 条开放边”。平底刀类 ZMap（FlatCircle/SquareRing/TriangleRing/
  NC 直槽）与 Tri-Dexel 全模型（已测球头下孔闭合）可正常走块内简化。
- **最终帧来源变化**：未切削区域最终帧不再用毛坯直显 2-三角形 tile，而走统一整模型
  切块+简化；边界固定会保留每块边界一圈顶点，平面块面数高于直显 tile，但远低于原始网格。
  中间动画帧不受影响。
- **开放块上的 CGAL 行为**：GH policy / PolyhedralEnvelope / ConstrainedPlacement 对开放
  三角网格的兼容性需在 Task 首步用小块单测验证；若不支持按 §5 C.4 替换等价策略。
- **性能**：每块独立建包络与 QEM；块数多时并行降低总时延，但需基准记录 1.0/0.5 mm 步长
  下块数、简化前后三角形数、耗时；后台线程运行，不阻塞 GUI。
- **块边界较密**：所有块边界顶点固定会保留块边界处原始网格密度（例如 10 mm chunk 在
  0.5 mm 步长下边界约 20 点/边）；这是无裂缝的代价，后续如需更稀边界需相邻块共享
  polyline 简化协议（不在本次范围）。

## 8. 测试与验收

单元测试（`tests/sim/test_chunk_simplify.cpp` 或扩展现有测试，轻量断言）：

1. **切分与边界一致性**：规则平面网格按 chunkSize 切分 → 每块边界顶点坐标与相邻块一致；
   整模型合并回原网格拓扑（三角形总数=输入，边界顶点匹配）；ZMap 2.5D 键 z=0 与 TriDexel 3D 键。
2. **块内简化平面**：构造含单个 Chunk 的平面细分网格（如 20×20 网格、边界固定）→
   `outputTriangles < inputTriangles`（显著下降）、输出边界顶点集合与输入完全一致、
   无退化/非流形、平面零偏差/体积/面积保持不变（面积误差 ≤1e-9）。
3. **块内简化曲面**：单块曲面网格（球面/圆柱小块）→ 三角形数下降、边界顶点不变、
   双程偏差 ≤ ε+slack。
4. **多块水密**：FlatCircle 最终真值表面（平底刀 ZMap，多块）→ 每块边界固定校验通过；
   合并 `exportMesh` 经 `weldExportMesh` 检查水密（open=0、nm=0）；显示块合并三角形集合
   与 `exportMesh` 完全一致；`outputTriangles < inputTriangles`。
5. **Tri-Dexel 整模型**：球头下孔 Tri-Dexel 最终模型 → 块内简化成功、边界固定、合并水密。
6. **失败回退与取消**：注入一个拓扑异常块（或取消标志）→ 异常块保留原始块且
   `fallbackChunks==1`；cancel 时 `cancelled=true, ok=false` 且无输出。
7. **基础不闭合拒绝**：ZMap 3AxisTwoLines / BallHole 真值网格 → `ok=false`，error 含
   “不闭合”与开放边数量，输出为空（显示不变契约）。
8. **CGAL OFF**：stub 返回明确错误；显示/导出不崩溃。
9. **控制器/手动**：仿真完成后最终显示确实变为简化网格（线框可见面数减少/三角形数状态）；
   导出 STL 与显示几何一致（同一份简化块合并）；中间帧 seek 不受影响；重置/新仿真丢弃旧任务；
   简化进行中点导出挂起并完成后写出。

验收标准：上述单测通过；全量既有 ctest 60/60 通过（旧全局 API 测试若保留需继续通过）；
CGAL ON/OFF 构建通过；手动验证 FlatCircle 最终帧显示简化且导出成功（STL 水密可导入），
状态/气泡显示块数/前后面数。

## 9. 留给实现者的空间

- `chunk_simplify_*` 内部文件拆分（common/cgal）与与旧 `mesh_simplify_cgal.cpp` 的 helper
  复用方式（可提取非公开 helper 头放到 `Sim/Export/detail/`）。
- 并行实现用 `TaskPool` 或局部 `std::thread` 池（需保证错误收集/取消/确定性）。
- 开放网格上 GH policies 不兼容时的等价 QEM 代价策略选择（记录在报告/实现注释）。
- 最终帧显示更新的视口调用细节（直接 `simulationSetPages` 与 scrub 最终步分支）与页面缓存
  失效策略；QML 状态/气泡文案细节。
- 性能基准参数（chunk 数、线程数）与是否复用 `exportToleranceMm` 控制容限。

## 10. 2026-12-21 后续需求变更（当前实现）

用户进一步明确：只简化密集区域，已最简区域（如毛坯直显的两个三角形正方形）保持原样；
需要块内局部判定；显示是最终帧自动计算并显示，显示与导出解耦（导出后续可继续优化）。

当前实现（取代 §3–§6 的整模型统一切块路径用于显示/导出的 GUI 路径）：
- 新增 `simplifyDisplayChunksLocal(displayChunks, params, cancel)`：以仿真结束时现有显示
  `map<ChunkCoord, ChunkMesh>` 为基础（不重建整模型），逐三角形判定密集：
  最长边 `< denseEdgeThresholdMm`（默认 `0.25 * chunkSize`，可配置）判为密集；
- 同一 Chunk 内局部处理：只允许折叠两侧面均为密集三角形的内部边；稀疏三角形边、密集/稀疏
  交界边、Chunk 边界边、特征棱全部 constrained；稀疏三角形与边界校验保持（输出稀疏三角形集合
  必须保留）；无密集三角形的 Chunk 原样返回（`unchangedChunks`）；
- 密集区域仍用 CGAL 块内 QEM（GH policies + ConstrainedPlacement + BoundedNormalChange +
  PolyhedralEnvelope、ε 减半重试、失败回退原 Chunk），并行处理；
- 控制器 worker 在成功出口把最终 `visible` Chunk 网格（非 NC；NC 经
  `NcMillingSummary::displayChunks`）移交给后台任务；完成后替换最终帧显示页；导出复用同一份
  合并结果（`exportMesh = mergeExportChunks(chunks)`），后续导出水密/接缝优化独立进行。
- 测试：`displayMixed`（同块稀疏 2 三角形 + 密集网格 130→32、稀疏原样保留）、
  `displayGuiFlatCircle`（GUI 分块快照 7684→2534，16 密集块简化、44 稀疏块原样、fallback 0）。

## 11. 2026-12-21 后续修正：直边共线边界点压缩

三轴铣圆测试中发现：虽然密集块内部已简化，但 Chunk 四条直边上的密集边界顶点全部被固定，
QEM 只能把内部顶点折叠到这些直边点上，形成大量多余的扇形网格线。

修正（仅 `simplifyDisplayChunksLocal` 密集显示路径）：
- 块边界几何保持不变，但允许移除**直边上的共线中间顶点**：边界顶点仅在两侧边界边共线
  （`isStraightThrough`，叉积≤1e-6、方向相反）且不关联任何受约束内部边（特征棱、密集/稀疏
  分界）时可被折叠；拐角、特征交点、非流形边界顶点仍固定。
- 验证从"边界顶点/边集合完全一致"改为"边界几何一致"：输出边界顶点必须是基边界的子集，
  所有受保护边界点必须保留，输出每条边界边必须落在基边界共线折线上且基边界边被输出覆盖。
- 采用两遍简化：第一遍 `BoundaryOnlyCost` 把非边界边 cost 置空，先在内网仍密集时把直边
  共线点收缩掉；第二遍重建约束（剩余边界边固定）做整体 QEM。两遍共用基于简化前块网格构建的
  固定 `Polyhedral_envelope`（`FixedEnvelopeFilter`），避免在预简化后的网格上重建包络。
- 验收：`displayDenseGridBoundary`（10×10 密集平面块 200→2 三角形，4 角点保留）、
  `displayMixed`（130→4，稀疏 2 三角形保留）、`displayGuiFlatCircle`（7684→1375，16 密集块
  简化、44 稀疏块原样、fallback 0；简化块顶面直边不再有非特征相邻的共线冗余边界顶点）。

## 12. 2026-12-21 修正：Tri-Dexel 0.5mm 三角形案例回退

现象：Tri-Dexel 0.5mm 步长「平底刀铣三角」中，三角形右下角对应 Chunk（如 `(6,2,1)`、
`(6,2,2)`）未简化（保留原始密集网格），1.0mm 步长正常。
原因：Dexel 重建在槽边生成的边界折线点存在微小抖动（近似共线但相邻点转角约 0.1°），
初始按严格共线容差被判定为受保护折点；预简化阶段邻点折叠后，动态按新邻居重算的
"是否保护"误判其为可移除点并折叠，触发边界几何校验失败，3 次尝试均失败后整块回退。

修正：
- 边界保护改为**基于初始坐标集合的固定判定**：`BoundaryFixedPlacement` 接收初始
  `protectedBoundaryKeys` 量化集合；坐标一旦受保护，无论折叠后顶点身份/邻居如何变化
  都保持受保护，两个受保护端点之间的边拒绝折叠。
- 直边共线容差放宽到适应当前重建抖动：单位化叉积 ≤ `5e-3`（约 0.29°）且反向点积
  ≤ `-0.9999`；真实曲率边界的相邻段转角远大于此值，且最终双程偏差门（默认 0.02×步长，
  0.5mm 时 0.01mm）继续约束实际几何偏差。
- 回归测试 `triDexelTriangle05`：0.5mm Tri-Dexel 平底刀铣三角，重建右下角
  `(6,2,1)/(6,2,2)/(6,2,0)` 块并显示简化，要求 `fallbackChunks==0` 且前两个密集块
  三角形数确实下降、双程偏差 ≤ 容限。

## 13. 2026-12-21 性能优化：去掉显示简化路径的精确包络过滤

实测（单线程显示简化）：0.5mm Tri-Dexel 铣三角右下角 3 个密集块耗时约 24.4s；
1.0mm ZMap 铣圆 16 个密集块约 6.8s。瓶颈不在 QEM 本身，而在
`CGAL::Polyhedral_envelope_filter`：每个块都要构造精确三角包络，且每次候选折叠都用
精确算术查询新三角形，耗时占 99% 以上。

优化：密集显示简化路径（`simplifyDisplayChunksLocal`）不再使用
`Polyhedral_envelope_filter` / 固定包络，改为：
- 几何质量由 `Bounded_normal_change_filter`（禁止法向翻转/折叠）+ 最终双程偏差门
  （输出三角形顶点/质心/边中点到原始网格 AABB 树，以及反向采样，均 ≤ tol+slack）保证；
- 边界几何一致校验、受保护边界点、稀疏三角形保留、退化/非流形校验、失败回退原块全部保留；
- 非密集整块简化路径（`simplifyChunksLocal`）暂保持原包络策略不变。

效果：0.5mm Tri-Dexel 铣三角角部 3 块 **24378ms → 42ms**（约 580×），
1.0mm ZMap 铣圆 16 块 **6755ms → 28ms**（约 240×）；双程偏差由 2.6e-5mm 降到 3.3e-6mm，
全部测试通过。当前耗量级已接近 PCL 体素下采样的毫秒级；若后续模型规模继续增大，
再考虑结构化网格自适应合并或重型 QEM 并行，无需在仿真过程中逐帧动态简化。

## 14. 2026-12-21 修正：Z-MAP 深槽/大件上平面与竖直壁未简化

现象：Z-MAP 大件深槽加工后，切削上平面仍呈扇形密集线，竖直壁保持密集条带未简化。

原因：
1. 密集判定用"最长边 < 阈值"：深槽竖直壁三角形按步长细分，短边是步长但长边等于
   槽深（可能 > 2.5mm/5mm 阈值），整面被误判为稀疏而不允许简化，同时其与上平面的
   交线作为密集/稀疏分界被固定，反过来把上平面边界钉死成密集点，QEM 只留下扇形。
2. 特征棱（上平面-竖直壁 90° 交线）所有顶点都被约束固定，即使特征棱是直线也被
   逐点保留，平面无法收成少量三角形。

修正（密集显示简化路径）：
- 密集判定改为"最短边 < denseEdgeThreshold"：平面密网格与按步长细分的深槽壁条带均为
  密集；毛坯直显的大方块三角形三条边都大于阈值，仍保持稀疏。
- 预简化阶段增加**直特征棱共线点压缩**：密集面之间的特征棱按折线链处理，只有位于
  特征棱直线中间、且不关联其它受约束边的内部顶点可移除；拐角/端点/交点固定。
  保护集合以初始坐标量化键固定保存；直棱合并后落在受保护端或端点原坐标；
  预简化只处理块边界边与这些可折叠特征棱，主简化仍固定剩余边界与特征棱。
- 校验保留：边界几何一致、受保护边界点、受保护特征顶点、稀疏三角形保留、双程偏差门。
- 回归测试 `zMapDeepStep`：Z-MAP 10mm 深槽，纯切削面块（含竖直侧壁）由 420→6 三角形
  （顶/底/壁各 2），含上平面+竖直壁块由 480→16 三角形；总 3520→72；
  要求 fallback=0、偏差 ≤ 容限。

## 15. 2026-12-21 修正：Z-MAP Chunk 严格按正方形裁剪（非网格对齐大件）

现象：大件 Z-MAP 仿真中部分 Chunk 上平面仍有密集扇形/平行细条；实测当 Z-MAP 网格
间距（`dx/dy` 由毛坯尺寸与步长决定）不能整除 Chunk 尺寸时复现：
`81.3×81.3` 毛坯、1mm 步长、20mm Chunk 的纯平面块简化后仍有 234~304 三角形/块。

原因：`buildZMapChunkMesh` 按三角形质心归属 Chunk（`emitTri` 只做质心过滤），网格
与 Chunk 边界不对齐时，Chunk 实际边界是沿网格单元的锯齿形，且三角形会伸入相邻
Chunk 的正方形范围；简化时锯齿边界无法按直线压缩，内部只能向密集边界点做扇形，
形成“平行细条”视觉。也违背“每个正方形块互不影响”的原则。

修正：Z-MAP Chunk 输出模式（`Emitter` 带 chunkBounds）改为把每个三角形按
Sutherland–Hodgman 严格裁剪到该 Chunk 的 XY 正方形范围，再用同法线扇形三角化
（裁剪出的小三角形与原三角形同平面同法向）；相邻 Chunk 在公共直边界上的交点由同一
原三角形求交得到，坐标一致；`buildZMapSurfaceMesh` 整模型路径不受影响。
- 回归测试 `unalignedFlat`：`81.3×81.3` 非对齐平面，内部 Chunk 由 1924→4 三角形，
  总输出 32896→176（旧实现 2616），fallback=0。
- 同时验证既有对齐场景：`displayGuiFlatCircle` 7600→699、`zMapDeepStep` 3520→72 不变。

## 16. 2026-12-21 修正：毛坯底面保持 2 三角形 + 超差块重试不再回退

现象：Z-MAP 大件切削后，未切削的毛坯底面在部分 Chunk 仍显示密集网格。

原因：
1. `buildZMapChunkMesh` 对每个单元都生成底面三角形，被切削过的 Chunk 重建后底面也是
   密集网格；若整块简化未成功（如超差回退），底面便保留密集网格。
2. 性能优化去掉精确 PolyhedralEnvelope 后，超差块 3 次重试（eps 减半）没有随 eps
   收紧的过滤策略，结果完全相同，仍会整块回退；三轴综合场景实测 4 个含球头曲面的块因此
   回退（如 `(1,6)`、`(3,7)`），整块（含底面）保持密集。

修正：
- Z-MAP Chunk 显示网格的底面改为**每块仅生成一个矩形四边形（2 三角形）**：
  取 Chunk 正方形与毛坯 XY 范围的交集，在 `zBase` 生成固定 -Z 面片；它不参与顶面密集
  判定（属于稀疏三角形受保护），因此无论顶面切削形态或简化是否回退，底面恒为 2 三角形。
  整模型 `buildZMapSurfaceMesh` 的逐单元底面保持不变。
- 密集显示简化新增 **DeviationFilter**（AABB 树点到原始网格距离，同一度量检查新放置点
  与折叠后 link 新三角形的重心/边中点）：第 0 次尝试仍走无过滤快速路径；失败后第 1/2 次
  重试以 eps=tol/2、tol/4 启用该过滤，使弯曲/球头等超差块能简化成功而不整块回退。
- 回归测试：
  - `zMapDeepStep` / `unalignedFlat` / `unalignedStep` / `combinedZMap` 断言所有 Chunk
    底面三角形数恒为 2；
  - `combinedZMap`（150×80 Z-MAP 三轴综合）断言 `fallbackChunks==0`（旧实现回退 4 块），
    4 个复杂块走重试成功，总耗时约 0.5s。

## 17. 2026-12-21 优化：平面块 Delaunay 边翻转，消除扇形近重合同端点边

现象：简化后的平面 Chunk 中，从同一个角点连向密集边界/圆弧点的多条边近乎重合
（远看一条、放大是好几条）；但圆弧轮廓本身不允许改动。

方案：QEM 折叠完成后，对密集显示 Chunk 中**共面且未受约束**的内部边执行 Lawson
Delaunay 边翻转：
- 仅翻转两侧均为密集面、法向一致共面、严格凸四边形的非约束内部边；
- 判据为 incircle 测试（带相对阈值防抖），反复扫描直至稳定（上限 64 轮）；
- 不增减顶点、不改变任何边界/特征棱/圆弧轮廓与三角形总数，仅重排平面内部对角线。

效果（GUI ZMap 铣圆简化块，16 个密集块）：
- 共享端点夹角 <3° 的近重合边对：**12 → 0**；
- <8° 边对：**67 → 23**；最小夹角 0.54° → 4.40°；最大顶点度数 12 → 9；
- 输出三角形数保持 701、双程偏差不变、耗时约 15ms。
- 回归测试增加近重合边统计断言。

## 18. 2026-12-22 修正：斜向直线槽壁的 Z-Map 阶梯网格压平（保留圆弧轮廓）

现象：Z-Map 铣斜向直壁时，sharpStep 把直壁离散成沿网格的阶梯竖直面片；每块墙
仍有 2-5 条竖向分格线，顶/底棱线呈锯齿双线。

根因：阶梯壁的上/下棱线由大量非共线折点组成，且每列转角处的竖直棱也是特征棱
（度3锚点），旧规则只移除严格共线/局部中间点，无法把整条阶梯壁收成平面。

方案（仅密集显示简化路径）：
- `buildGlobalFeatureHints` 预扫描全部显示 Chunk（忽略竖直连接棱），跨 Chunk 拼接
  全局特征折线，用最佳拟合直线残差判定：`maxResidual ≤ 0.5×dexelStep` 的开放链
  视为直线阶梯壁（可压平），封闭环/圆弧及弯曲链标记为保留。
- 预简化阶段按提示把直线阶梯链内部点标为可移除（包含原度3锚点），直特征棱解除
  约束；竖直连接棱仅当端点可移除时解除约束且 cost 置空（永不折叠竖直棱本身，
  保持槽深）。主简化对压平特征棱保持自由，并用 `SkipEdgesCost` 跳过竖直连接棱。
- **圆弧轮廓保持**：封闭环（圆槽上下棱线）与弯曲开放链不会被提示为直线；原有
  保护规则/圆拟合保留逻辑不变。平底刀铣圆简化输出（701 三角形、近重合边统计）
  完全不变。
- 预简化压平期间临时放宽法向变化过滤，最终由退化/非流形校验与双程偏差门兜底
  （压平误差 ≤ 0.5×dexelStep）。

验证：
- 新增 `singleWall`（轴对齐直壁）：242→8 三角形（顶面/切削面/壁/底各 2）。
- 新增 `diagonalWall`（斜率 0.5 斜向直壁）：262→8 三角形（旧实现 45），
  偏差 ≤ 0.5mm（半采样步长），fallback=0。
- `test_sim_chunk_simplify`：689 checks / 0 failures；全量 ctest 通过。
