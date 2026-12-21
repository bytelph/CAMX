# 仿真结果网格 CGAL 简化（STL 导出）设计

- 日期：2026-12-21
- 状态：待批准
- 适用代码：`src/Sim/`（新增 `Sim/Export/`）、`src/Gui/SimulationController.*`、`src/Gui/qml/`、`tests/sim/`
- 依赖：CGAL 6.1.3（`src/3rdparty/CGAL_6.1.3`，GPL-3，已在 2026-12-09 方案中确认开源/GPL 兼容）、
  Boost 1.89 头文件、Eigen 头文件（仅头文件使用，不链接库）

## 1. 背景与动机

仿真的最终结果显示网格是「按 Chunk 重建 → 按页合并」的 `TriMesh`
（`SimulationController::buildPageBatch` / `mergeChunkList`），顶点按 (位置, 面法线) 去重、
跨 Chunk 边界顶点重复、没有全局拓扑，且面数由 Dexel 步长决定：毛坯平面、槽底、直壁这些
加工平面被切成大量小三角形（0.5 mm 步长下常见十万到百万级三角形）。

用户需要把**仿真结束后的最终毛坯导出成 STL**，交给后续加工 / 测量 / 与设计模型对比。
这类下游用途要求：

- 水密、流形、法向一致（可直接被 CAD/CAM/测量软件当作闭合实体读入）；
- 几何偏差有界（不能因为简化让对比结果失真）；
- 平面区域保持平面、直棱保持锐利（机加工件绝大多数表面是平面）；
- 面数显著下降（STL 体积和后续软件处理时间可控）。

现有的显示侧处理都不适合直接复用：
- `Sim/Render/mesh_lod.cpp` 的顶点聚类抽稀会移动表面、可能留孔，不能用于测量/对比；
- 显示网格本身是分页/分 Chunk 的，存在重复边界顶点且法线是 flat shading；
- 仓库里没有 STL 导出仿真结果的入口（现有「导出模型」导出的是当前 OCCT 文档几何）。

## 2. 目标、非目标与约束

### 目标

1. 在仿真成功结束后，把最终重建网格（Tri-Dexel 与 Z-Map 两种模型、所有演示与 NC 场景）
   组装成一份全局网格，用 CGAL 简化后得到**闭合、流形、外向、无裂缝**的三角网格，并可导出为
   二进制 STL。
2. 平面区域（共面连通片）用 CGAL `Polygon_mesh_processing::remesh_planar_patches` 精确重网格，
   几何误差为零；曲面区域（球头/五轴扫掠曲面）用 CGAL
   `Surface_mesh_simplification::edge_collapse`（Garland-Heckbert QEM + 多面体包络过滤）
   在误差容限 ε 内最大化减面。
3. 输出网格相对原始重建网格：平面阶段零移动；曲面阶段每个点都落在原始网格的 ε 包络内；
   整体最大/均方根偏差写入报告；体积变化写入报告。
4. 简化在后台线程执行，不阻塞 GUI、不改变仿真结果真值、不改变现有按页/按 Chunk 显示管线。
5. 结果可复现、可校验；任何不满足水密/流形/定向/误差要求的输出都不写文件并给出明确诊断。

### 非目标

- 不做孔洞修补、不猜补面（沿用项目红线：不调用 `triangulate_hole` 一类补面算法）；
  输入不闭合/非流形时按错误报告，不"修复成"一个看似闭合的实体。
- 不改变 Tri-Dexel / Z-Map 材料真值、布尔、扫掠、Chunk 重建、分页显示、回放缓存。
- 不简化显示用网格（显示继续用现有 Chunk/页 LOD 机制）。
- 不做按 Chunk / 按页的流式简化（全局焊接后才能得到水密 STL）。
- 不做各向同性重网格（`PMP::isotropic_remeshing` 是重采样不是压缩，面数不降且改动曲面）。
- 不做自交修复（不调用 `repair_self_intersections` 改几何）；只检测和报告。

### 约束

- `src/Sim` 内核保持 Qt-free / OCCT-free；CGAL 只出现在一个编译单元
  （`Sim/Export/mesh_simplify_cgal.cpp`），其他代码只依赖 Qt-free 的公开头文件。
- CGAL 头文件体量大、编译慢，必须隔离在该单一 TU；MSVC 下若需要可给它加 `/bigobj`。
- Kernel 用 `CGAL::Exact_predicates_inexact_constructions_kernel`（EPICK），网格类型为
  `CGAL::Surface_mesh<K::Point_3>`（double 坐标）；`Polyhedral_envelope` 内部使用的精确构造
  自动回退到纯头文件 `MP_Float` 后端，不需要 GMP/MPFR 库。
- Garland-Heckbert 策略依赖 Eigen 头文件（`<Eigen/Dense>`），Polyhedral envelope 过滤依赖
  CGAL/Boost 头文件；三者的根目录都通过 CMake cache 变量配置：
  - `CAMX_CGAL_DIR`（默认 `${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3`）
  - `CAMX_BOOST_INCLUDE_DIR`（默认 `E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0`）
  - `CAMX_EIGEN_INCLUDE_DIR`（默认 `E:/ProjectSpace/boundederrorsimulation/ThirdPart/eigen3`）
- CMake 选项 `CAMX_WITH_CGAL`（默认 ON），沿用 2026-12-09 方案：
  - 头文件齐备 → 编译 CGAL 实现 TU，给 `camx_sim` 私有定义 `CAMX_HAS_CGAL`；
  - `OFF` 或头文件缺失 → 编译 stub TU，`simplifyMeshForExport` 仍先做阶段 1 焊接/预检并填充
    报告字段，随后返回 `ok=false, error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`（预检失败时
    优先返回预检错误）；其余仿真与非 CGAL 单测仍全部通过。
- 公开头文件不暴露 CGAL 类型；`TriMesh`（`Sim/Common/sim_types.h`）是唯一输入/输出网格类型。

## 3. 方案比较与选择

### 方案 A（已选）：两段式——平面片精确重网格 + 曲率区受控 QEM 边折叠

1. 全局焊接装配：最终所有有效 Chunk 网格合并成顶点汤，按位置量化焊接，剔除退化三角形；
   CGAL PMP 修复/定向/非流形顶点拆分，得到闭合流形 `Surface_mesh`。
2. `PMP::remesh_planar_patches`：共面连通片（毛坯六面、槽底、直壁）只保留角点做约束
   Delaunay 重三角化；平面零误差，几万三角形降到个位数/几十。
3. 曲率区 `SMS::edge_collapse` + `GarlandHeckbert_plane_policies` +
   `Polyhedral_envelope_filter(ε)` + `Bounded_normal_change_filter`，棱线标为约束边。
4. 校验（闭合/流形/定向/自交/双程偏差/体积）→ 二进制 STL。

优点：对铣削件压缩率最高，平面严格精确，曲面偏差有界且可报告，水密可控。
代价：阶段多；CGAL 模板链重、编译慢；需要处理非流形/开放边输入；需要实测性能。

### 方案 B：单段式 CGAL QEM 边折叠（不做平面识别）

流程简单，一套代码适用于任意形状；但平面片边界要么被约束保留大量共线顶点、要么被 QEM
移动棱线，压缩率和平面规整性不如 A。**作为 A 中平面阶段失败时的降级回退**。

### 方案 C：只焊接 + `remesh_planar_patches`，曲率区不简化

零几何误差、最快、实现最少；但球头/五轴曲面区域面数降不下来，STL 仍然很大。

### 排除

- `PMP::isotropic_remeshing`：重采样不是压缩，面数不降、会改动曲面。
- 现有 `mesh_lod` 顶点聚类：移动表面、可能留孔，不可用于测量/对比。
- 自研边折叠：CGAL 已提供成熟 QEM + 包络过滤 + 拓扑校验，不重复造轮子。

## 4. 总体结构与数据流

```
仿真 worker 线程收尾（所有成功、非暂停出口）
  visible: map<ChunkCoord, ChunkMesh>（最终状态，含未切削毛坯直显 Chunk 与重建 Chunk）
        │  mergeAllChunkMeshes(visible)   （复用 mergeChunkList 语义，Qt-free）
        ▼
  postFinished / postExportMesh(generation, rawSoup, dexelStepUsed)  ── queued ──▶ GUI 线程
        ▼
SimulationController（GUI 线程）
  · 保存 rawSoup（shared_ptr）、generation、dexelStepUsed；清空旧缓存
  · 启动后台导出线程 ExportJob：simplifyMeshForExport(rawSoup, params, &cancel)
        │ 纯 Sim 层、Qt-free、无 OCCT/GL 访问
        ▼
  queued 回 GUI：{
      simplified TriMesh（小）、MeshSimplifyReport
      → 缓存为「当前可导出结果」；释放 rawSoup
      → 若有待写的导出路径（用户已点导出）→ writeBinaryStl 到临时文件再原子改名
      → 更新 exportStatus / exportReady
  }

导出路径（已有结果时直接原子写文件，不重复简化）
用户点「仿真 → 导出毛坯 STL…」→ 保存对话框 → SimulationController::exportStockStl(url)
```

关键点：

- **不改显示管线**：`visible`、`buildPageBatch`、`ChunkPageMesh`、视口 AIS 页、回放缓存全部不动；
  导出路径只是在 worker 收尾时额外拿走一份最终网格快照。
- **快照来源**（2026-12-21 修正）：实际运行发现 GUI 分块显示网格（未切削毛坯直显 tile +
  重建 tile）在块边界存在 T 型接点/几何不一致，合并后不闭合（FlatCircle 实测 356 条开放边）。
  因此导出网格改为在 worker 收尾时由**最终仿真真值整模型**重建（不经 Chunk 显示拼接）：
  ZMap 用 `buildZMapSurfaceMesh(model)`；Tri-Dexel 用 `DexelSurfaceReconstructor::reconstruct(model)`
  全模型路径。已知限制：ZMap 尖锐台阶重建器在球头刀类平滑曲面与竖直台阶交界处仍会留下
  开放边（BallHole 96、3AxisTwoLines 16、Combined 112），这些场景导出会按预检规则明确拒绝；
  Tri-Dexel 全模型重建（已测球头下孔）与平底刀类 ZMap 场景（FlatCircle/SquareRing/TriangleRing/NC 直槽）
  闭合可导出。
- **为什么不在每 Chunk 内简化再合并**：分块简化必须固定公共边界顶点，会在页/块边界留下高密度
  顶点带且可能错缝；导出 STL 需要全局水密，故全局焊接后整体简化。
- **自动化时机**：仿真成功完成后立即在后台开始简化（用户需求是"仿真结束后简化"），结果缓存
  直到 `reset()` 或下一次仿真开始；暂停/失败不抓取快照。导出动作只等待/读取缓存，不阻塞 GUI。

## 5. 模块与接口

### 5.1 新增文件（Sim 层，Qt-free）

| 文件 | 内容 |
|---|---|
| `src/Sim/Export/mesh_simplify.h` | 公开接口：参数、报告、结果、`simplifyMeshForExport`、`writeBinaryStl` |
| `src/Sim/Export/mesh_simplify_common.cpp` | 不依赖 CGAL：`weldExportMesh`（Chunk 网格合并/位置焊接、退化与重复三角形剔除、拓扑预检）、STL 写 |
| `src/Sim/Export/mesh_simplify_cgal.cpp` | **唯一**包含 CGAL 的 TU：先调用 `weldExportMesh`，再做 PMP 修复/定向/平面片重网格、QEM 折叠、校验、偏差测量 |
| `src/Sim/Export/mesh_simplify_stub.cpp` | 未启用 CGAL 时编译的占位实现：同样先调用 `weldExportMesh` 填好阶段 1 统计；预检失败返回预检错误，否则返回 `"CGAL 未启用（CAMX_WITH_CGAL=OFF）"` |

> 偏差测量需要几何距离查询：用 CGAL `AABB_tree` 放在 `mesh_simplify_cgal.cpp` 内实现；
> common 只做焊接、拓扑预检、STL 输出等无第三方依赖的部分。

### 5.2 公开接口（`Sim/Export/mesh_simplify.h`）

```cpp
namespace camx::sim {

struct MeshSimplifyParams {
    // 误差容限(mm)。<=0 时自动：clamp(autoToleranceRatio * dexelStepMm, 0.001, 0.02)
    double toleranceMm = 0.0;
    double autoToleranceRatio = 0.02;
    // 仅 toleranceMm<=0 时使用：本次仿真实际采样步长（不是用户请求步长；NC 经
    // adaptGridToSmallTool 调小后应取模型真实步长，见 §9.1）
    double dexelStepMm = 0.0;

    // 共面/共线判定阈值：1 = 精确共面（默认；轴对齐网格面在 double 下精确共面）
    double planarCosThreshold = 1.0;
    // 特征边二面角阈值（度）：大于它的边标为约束边，不参与折叠
    double featureAngleDeg = 30.0;

    // 0 = 由包络容限决定尽量简化；>0 时达到该三角形数即停止（停止谓词）
    std::size_t maxFaces = 0;

    // 焊接容限(mm)。0 = 自动：max(vertexWeldEpsilon, 8*FLT_EPSILON*max|坐标|)
    double weldEpsilonMm = 0.0;

    bool enablePlanarStage = true;
    bool runSelfIntersectionCheck = true;
};

struct MeshSimplifyReport {
    bool ok = false;
    std::string error;                 // 人类可读（中文）；ok=false 时必填
    std::string warning;               // 非致命降级说明（如平面阶段回退方案 B）
    bool cancelled = false;

    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t planarTriangles = 0;   // 平面阶段后（跳过时为 weldedTriangles）
    std::size_t simplifiedTriangles = 0;
    std::size_t inputOpenEdges = 0, inputNonManifoldEdges = 0;
    std::size_t components = 0;
    std::size_t qemAttempts = 0;       // 阶段 4 实际重试次数（见 §6 阶段 5 反向偏差门限）

    bool closed = false, manifold = false, outward = false;
    bool selfIntersecting = false;

    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0;  // 简化网格采样点到原始网格
    double maxDeviationInToOutMm = 0.0;  // 原始网格采样点到简化网格
    double rmsDeviationMm = 0.0;
    double volumeBefore = 0.0, volumeAfter = 0.0;

    std::array<double, 5> stageElapsedMs{}; // 合并焊接 / 修复定向 / 平面 / QEM / 校验
};

struct MeshSimplifyResult {
    TriMesh mesh;                      // 简化后的全局网格（顶点 + 三角形索引）
    MeshSimplifyReport report;
};

// 阶段 1（合并/焊接/拓扑预检）的独立入口，不依赖 CGAL，任何构建配置下都可用。
// 输出 mesh 为焊接去重后的 TriMesh（顶点为 double 坐标经 TriMesh 存储）。
struct MeshWeldResult {
    bool ok = false;                   // 预检通过（闭合且无非流形边）才为 true
    std::string error;                 // 失败原因（中文）
    TriMesh mesh;
    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t openEdges = 0, nonManifoldEdges = 0;
};
MeshWeldResult weldExportMesh(const TriMesh& rawSoup, const MeshSimplifyParams& params);

// 同步、线程安全、无全局状态；cancel 非空时在阶段之间与边折叠循环中检查。
// 无论是否启用 CGAL，都会先执行阶段 1 并把其统计写入 report：
//   - 阶段 1 预检失败 → ok=false，error 为预检错误（优先于 CGAL 未启用提示）；
//   - 阶段 1 通过但 CAMX_WITH_CGAL 未启用（stub）→ ok=false，error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"。
MeshSimplifyResult simplifyMeshForExport(const TriMesh& rawSoup,
                                         const MeshSimplifyParams& params,
                                         const std::atomic<bool>* cancel = nullptr);

// 二进制 STL：80 字节头 + uint32 三角形数 + 每三角形 (法线, 3 顶点) float32；
// 法线由面绕向计算并归一化。写临时文件后改名，失败不留下半成品。
bool writeBinaryStl(const std::string& path, const TriMesh& mesh,
                    std::string* error = nullptr);

} // namespace camx::sim
```

错误文案约定（报告与 GUI 可复用）：

- `"CGAL 未启用（CAMX_WITH_CGAL=OFF）"`
- `"没有可导出的网格"`
- `"输入网格不闭合：N 条开放边"`
- `"输入网格非流形：N 条非流形边"`
- `"简化结果校验失败：<具体项>"`
- `"已取消"`

## 6. 算法流水线（`simplifyMeshForExport`）

### 阶段 1：合并与位置焊接（确定性，无 CGAL；公开入口 `weldExportMesh`）

输入 `rawSoup` 是各 Chunk 网格的简单拼接（顶点重复、可能带 flat-shaded 顶点复制）。
`weldExportMesh` 可独立调用，`simplifyMeshForExport`（CGAL 与 stub 两种实现）第一步都调用它。

1. 遍历三角形，跳过越界索引、面积为 0/≤`degenerateTriangleArea` 的三角形。
2. 自动焊接容限：
   `weldEps = max(params.weldEpsilonMm, GeometryTolerance{}.vertexWeldEpsilon, 8 * FLT_EPSILON * maxAbsCoord)`；
   其中 `maxAbsCoord` 为全部输入顶点坐标绝对值最大值。float32 在 1000 mm 处 ULP ≈ 6e-5 mm，
   该公式保证同一全局网格顶点经 float32 存储后仍能焊上，同时远小于最小 Dexel 步长，不会误并
   真实相邻顶点。
3. 空间哈希（cell = weldEps）焊接：按 `visible` 的 `std::map` 顺序（Chunk 坐标升序）、
   Chunk 内三角形顺序处理；对每个顶点在 3×3×3 邻域格中查找距离 ≤ weldEps 的已存在代表点，
   命中复用，否则以当前位置建新代表点。**先见者为准**，输出顺序只依赖输入顺序 → 确定性。
4. 焊接后再次剔除退化三角形（顶点合并后可能退化）；对完全相同顶点集（排序后）的重复三角形：
   同向则丢弃后者；反向重复视为重叠薄片，记为错误并失败（不猜补面）。
5. 用无向边计数做预检：
   - `openEdges` = 被恰好 1 个三角形共享的边数；
   - `nonManifoldEdges` = 被 >2 个三角形共享的边数。
   两者任一非 0 → `ok=false`，错误文案带数量，**不进入 CGAL、不写文件**。原因是 STL 下游
   需要闭合实体，非流形边/开放边无法在不猜补面的前提下变成合法闭合流形。
6. 输出 `points`（double）与 `polygons`（`std::array<uint32_t,3>`），记 `weldedVertices`、
   `weldedTriangles`、`inputOpenEdges`、`inputNonManifoldEdges`。

### 阶段 2：CGAL 修复与定向

在 `mesh_simplify_cgal.cpp` 中：

1. `PMP::repair_polygon_soup(points, polygons)`：合并仍数值相同的重复点、去退化/无效多边形、
   去重复多边形、去孤立点（焊接后应只做廉价确认）。
2. `PMP::orient_polygon_soup(points, polygons)`：每个连通分量统一并外向定向；记录返回值。
3. `PMP::polygon_soup_to_polygon_mesh(points, polygons, smesh)` 转成
   `CGAL::Surface_mesh<K::Point_3>`。
4. `PMP::duplicate_non_manifold_vertices(smesh)`：拆分捏合的非流形顶点（只拆顶点，不改几何）；
   其后对边、顶点做流形检查，若有残留非流形 → 校验失败。
5. 检查 `CGAL::is_closed(smesh)`、`CGAL::is_triangle_mesh(smesh)`、
   `PMP::is_valid_polygon_mesh(smesh)`、`PMP::is_outward_oriented(smesh)`；不满足则失败。
   多连通分量合法（允许穿透切割后毛坯分成多个实体），各分量独立外向，报告记录 `components`。
6. 记录修复前/后体积 `volumeBefore = PMP::volume(smesh)`（闭合外向时为正）。

> 说明：非流形**边**在阶段 1 已直接拒绝；CGAL 的 `duplicate_non_manifold_vertices` 仅处理
> 非流形**顶点**（多个伞面在一点相接）。

### 阶段 3：平面片精确重网格（`PMP::remesh_planar_patches`）

仅当 `enablePlanarStage` 且阶段 2 成功时执行：

1. 用动态边属性图 `edge_is_constrained_map`（初值全 false）与
   `CGAL::parameters::cosine_of_maximum_angle(params.planarCosThreshold)` 调用：

   ```cpp
   PMP::remesh_planar_patches(smesh_in, smesh_out, np_in, np_out);
   ```

   默认 `planarCosThreshold=1` → 精确共面 + 精确共线（CGAL 默认语义）：共面连通片提取、
   共线边界段合并、只保留角点（端点、或与 >2 个片相接的顶点）、每个片用 2D 约束 Delaunay
   重三角化，**不新增/不移动顶点**（输出顶点是输入角点子集）。
2. 校验输出：非空、闭合、流形、三角形、外向、无退化面。失败则**跳过本阶段**，保留阶段 2 网格
   继续走阶段 4（即方案 B），在报告/日志记录 warning（可加 `std::string warning` 字段）。
3. 输出与输入顶点位置一致性：因为角点来自输入，精确阈值下无位移；若将来允许
   `planarCosThreshold<1`，必须用阶段 5 的双程偏差校验确认位移 ≤ `0.1 * tolerance`，
   否则退回精确阈值/跳过平面阶段。
4. 记录 `planarTriangles = num_faces(smesh_out)`；用 `smesh_out` 替换当前网格。

典型效果：0.5 mm 步长的 100×100 mm 平面 8 万三角形 → 2 个三角形；带槽的顶面按孔洞环保持
角点，槽壁/槽底各自成片；共线直棱上的中间顶点被清除，减少后续 QEM 的约束顶点数。

### 阶段 4：曲率区受控 QEM 边折叠（`Surface_mesh_simplification`）

1. **特征约束边**：对当前网格每条边计算相邻两面法线夹角（二面角）。夹角 >
   `featureAngleDeg`（默认 30°）的边、或边界边（正常应为 0）标记为 constrained=true。
   平面片之间的 90° 交线、平面片与球面/圆柱交界、直棱都被保护；曲面内部相邻小面夹角远小于
   阈值（0.5 mm 步长下球头刀曲面相邻面夹角约几度到十几度），可自由折叠。
2. **代价与位置策略**：
   - `SMS::GarlandHeckbert_plane_policies<TM, K> gh(smesh)` 提供 QEM 代价
     `gh.get_cost()` 与最优位置 `gh.get_placement()`（需要 Eigen 头文件）；
   - 位置策略用 `SMS::Constrained_placement<Placement, ECM>(ecm, gh.get_placement())` 包装：
     端点邻接约束边时保持该端点位置，防止约束折线被移动。
3. **过滤（放在 `parameters::filter(...)`）**：
   - `SMS::Bounded_normal_change_filter<>`：拒绝任何会导致星形三角形法线翻转/尖角剧变的折叠；
   - `SMS::Polyhedral_envelope_filter<K, Bounded_normal_change_filter<>>(tolerance, ...)`：在首次
     调用时用当前网格建立半径 ε=`toleranceUsedMm` 的多面体包络，之后每次折叠要求新位置与受影响
     三角形全部落在包络内，否则拒绝。保证简化结果每个点都在本阶段输入表面的 ε 内。
   - 包络对象在 `edge_collapse` 期间有效，作用域与 `edge_collapse` 调用同级。
4. **停止谓词**（自定义仿函数）：
   - `cancel` 置位 → 立即返回 true 停止（`report.cancelled=true`）；
   - `params.maxFaces > 0` 且 `num_faces(profile.surface_mesh()) <= maxFaces` → 停止；
   - 否则一直处理到优先队列耗尽：被包络/拓扑/法线过滤拒绝的边弹出即丢弃，剩余无可接受折叠时
     自然结束（ε 内最大化简化）。
5. **调用**：

   ```cpp
   SMS::edge_collapse(smesh, stop_pred,
       CGAL::parameters::geom_traits(kernel)
           .edge_is_constrained_map(ecm)
           .get_cost_policy(gh.get_cost())
           .get_placement_policy(placement)
           .filter(filter)
           .visitor(visitor));
   ```

   其中 `ecm` 可用 `boost::get(CGAL::dynamic_edge_property_t<bool>(), smesh)` 或普通边属性图；
   visitor 可选，只用于计数/调试。
6. 结束后 `smesh` 仍是三角形网格；记录 `simplifiedTriangles = num_faces(smesh)`。

### 阶段 5：校验、度量与输出

1. **拓扑**：`is_closed`、`is_triangle_mesh`、`is_valid_polygon_mesh`、流形边/顶点计数、
   外向 `is_outward_oriented`；连通分量数。
2. **自交**：`params.runSelfIntersectionCheck` 时调用 `PMP::does_self_intersect(smesh)`
   （EPICK 精确谓词判定）。若输入无自交而结果有自交 → 校验失败，不导出；若输入本身有自交，
   报告中记录 `selfIntersecting=true`，不额外失败（但仍写出，由用户决定，GUI 提示警告）。
3. **双程偏差**（CGAL `AABB_tree`，采样点 = 两网格各自的全部顶点 + 三角形重心 + 边中点；
   为有限采样度量，不是严格 Hausdorff，但写入报告供判断）：
   - `maxDeviationOutToInMm` / `rmsDeviationMm`：简化网格采样点到原始焊接网格（阶段 1 输出）；
   - `maxDeviationInToOutMm`：原始采样点到简化网格。
   - **两个方向都是硬门限**（与 §10 验收一致），数值余量
     `deviationSlack = max(1e-5 mm, 8 * FLT_EPSILON * maxAbsCoord)`：
     `maxDeviationOutToInMm <= toleranceUsedMm + deviationSlack` 且
     `maxDeviationInToOutMm <= toleranceUsedMm + deviationSlack`。
   - 包络过滤只保证输出→输入（out-to-in）方向；共享顶点、被移除的小凸起等可能让
     输入→输出（in-to-out）超限。若 in-to-out 门限不通过：保存阶段 3 输出网格，将包络容限
     减半（ε/2）重跑阶段 4，必要时再减半一次（最多 2 次重试，`qemAttempts` 记录尝试次数，
     `maxFaces` 保持不变）；仍不通过 → `ok=false`，错误文案
     `"简化结果校验失败：反向偏差 x mm 超过容限 y mm"`，不导出。
4. **体积**：`volumeAfter = PMP::volume(smesh)`；报告前后体积，不做硬性阈值（由测试/用户判断）。
5. 把 `Surface_mesh` 面遍历转成 `TriMesh`（顶点去重按 Surface_mesh 顶点索引，三角形按面绕向；
   确定性顺序：按顶点/面内部索引遍历）。返回 `ok=true` 的结果与完整报告和分阶段耗时。

### 阶段 6：二进制 STL 写出（独立函数）

- 80 字节头：ASCII 前缀 `"CAMX stock mesh"`（非 `solid` 开头，避免被识别成 ASCII STL），其余清零；
- `uint32` 三角形数；每三角形 12 个 float32：面法线（由 double 顶点叉积归一化）+ 3 顶点；
  零面积/法线长度 0 的三角形视为内部错误，写失败返回 false；
- 写 `<path>.tmp` 后 `std::filesystem::rename` 替换目标（同目录），任何一步失败删除临时文件并
  返回错误文本；不修改 `TriMesh`。

## 7. 参数与默认值（实现者按此实现，可微调需记录）

| 参数 | 默认 | 理由 |
|---|---|---|
| `toleranceMm` | 0 = 自动 | 用户消息未指定具体值；让默认随仿真实际采样步长自适应（§9.1） |
| 自动容限公式 | `clamp(0.02 * dexelStepMm, 0.001, 0.02)` mm | 0.5 mm 步长→0.01 mm，0.1 mm→0.002 mm，1.0 mm→0.02 mm；对"加工/测量/设计模型对比"而言远小于典型公差，同时远大于 float32 存储误差 |
| `planarCosThreshold` | 1.0（精确共面） | 轴对齐 Dexel 平面在 double 下共面精确/共线精确；精确阈值保证平面阶段零几何误差，规避近似合并的累计偏差风险 |
| `featureAngleDeg` | 30° | 区分 90° 加工棱/陡峭台阶与球头/五轴曲面相邻面小夹角；保证锐边约束 |
| `maxFaces` | 0（不额外限制，由包络决定） | 用户要"最优简化"，容限内最大化减面；保留选项供性能/后续需求裁剪 |
| `weldEpsilonMm` | 0 = 自动 | 适应 float32 坐标精度，避免跨 Chunk 焊接失败 |
| `enablePlanarStage` | true | 方案 A 的核心；失败自动回退方案 B |
| `runSelfIntersectionCheck` | true | 导出物要水密合法；若大网格耗时过高，实现者可在基准后决定是否保留默认，并在报告里暴露耗时 |

## 8. CMake 与编译接入

根 `CMakeLists.txt`：

```cmake
option(CAMX_WITH_CGAL "构建 CGAL 网格简化（GPL-3）" ON)
set(CAMX_CGAL_DIR "${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3" CACHE PATH "CGAL 根目录")
set(CAMX_BOOST_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0"
    CACHE PATH "Boost 头文件根目录")
set(CAMX_EIGEN_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/eigen3"
    CACHE PATH "Eigen 头文件根目录")
```

`src/Sim/CMakeLists.txt`：

- 始终加入 `Export/mesh_simplify.h`、`Export/mesh_simplify_common.cpp`；
- 若 `CAMX_WITH_CGAL` 且三个头文件目录存在（`CGAL/version.h`、`boost/version.hpp`、
  `Eigen/Dense`）：
  - 加入 `Export/mesh_simplify_cgal.cpp`；
  - `target_include_directories(camx_sim PRIVATE ${CAMX_CGAL_DIR}/include ${CAMX_BOOST_INCLUDE_DIR} ${CAMX_EIGEN_INCLUDE_DIR})`；
  - `target_compile_definitions(camx_sim PRIVATE CAMX_HAS_CGAL=1)`；
  - MSVC 需要时对 `mesh_simplify_cgal.cpp` 单独加 `/bigobj`（`set_source_files_properties`）。
- 否则：加入 `Export/mesh_simplify_stub.cpp`；若 `CAMX_WITH_CGAL=ON` 则
  `message(WARNING "... 未找到 CGAL/Boost/Eigen，网格简化已禁用")`。
- `camx_gui` 不直接接触 CGAL：`SimulationController` 只包含 `Sim/Export/mesh_simplify.h`。

`tests/sim/CMakeLists.txt`：新增 `test_sim_mesh_simplify`（无 CGAL 断言始终执行；CGAL 相关
断言按 `result.report.error` 或运行期 `cgalAvailable` 条件跳过/或直接用 `CAMX_HAS_CGAL` 判定，
需保证 `CAMX_WITH_CGAL=OFF` 构建也通过）；新增可选性能基准 `bench_sim_mesh_simplify`
（不进 ctest 或标记为长耗时，输出面数/耗时/偏差表）。

## 9. GUI / SimulationController 集成

`src/Gui/SimulationController.h/.cpp`：

1. **快照捕获**：
   - 新增 `finishWithFinalMesh(gen, summary, visible)`（worker 线程调用）：用
     `mergeChunkList`（已存在）把 `visible` 全部 Chunk 合并成 `TriMesh`（`shared_ptr`），经
     queued invoke 交给 GUI 线程并触发开始简化；随后走现有 `postFinished` 逻辑。
   - 所有仿真 worker 的**成功且非暂停**出口统一改走它（S 批量/动画、三轴各 demo、三轴综合、
     球头下孔、平底斜圆/方环/三角环、NC 铣削）；暂停/失败出口不变。
   - 同时捕获本次运行的**有效采样步长** `effectiveSamplingStepMm`（不依赖 GUI 当前
     property，也不要用用户请求步长）：
     - Tri-Dexel：取模型三向网格间距的最大值
       `max(xGrid.du, xGrid.dv, yGrid.du, yGrid.dv, zGrid.du, zGrid.dv)`（通常三者相等）；
     - Z-Map：`max(model.dx, model.dy)`。
     这样 NC 场景经 `adaptGridToSmallTool` 调小步长后（如请求 1.0 mm、实际 0.05–0.2 mm），
     自动容限仍按真实网格分辨率计算。在 Sim 层加一个小 helper
     `effectiveSamplingStepMm(const TriDexelModel&)` / `(const ZMapModel&)` 供各 worker 收尾调用，
     不需要修改 `NcMillingSummary`。
2. **后台简化任务**：
   - GUI 线程收到快照后：清空旧结果，设置 `m_exportBusy=true`、`exportStatus="正在简化网格…"`，
     `std::thread` 运行 `simplifyMeshForExport(rawSoup, params, &cancel)`；params 用默认容限
     （`dexelStepMm = runDexelStep`）与 `exportToleranceMm`（新 Q_PROPERTY，默认 0=自动）。
   - 完成回 GUI（queued）：校验 generation；成功则缓存 `TriMesh` + `report`，释放 rawSoup，
     `exportReady=true`，状态文本含"三角形 N→M，最大偏差 x mm"；失败则 `exportStatus` 带错误。
   - `reset()` / 新 `run*()` / 析构：置 cancel、join 旧线程（若有），清缓存，generation 自增。
3. **导出接口**：
   - `Q_INVOKABLE void exportStockStl(const QUrl& url)`：QUrl→本地路径失败→状态"导出失败：无法获取本地文件路径"；
   - 无缓存/未完成 → "导出失败：当前没有可导出的仿真结果"；
   - 简化仍在进行 → 记录待写路径 `m_pendingExportPath`，完成后自动写；
   - 就绪 → 后台或 GUI 线程写文件（`writeBinaryStl` 纯数据，可直接在后台线程或 GUI 线程执行；
     写大文件在后台线程更稳，沿用单 worker 串行即可），结果设置 `exportStatus`：
     `"已导出：<文件名>（N→M 三角形，最大偏差 x mm）"` 或 `"导出失败：<原因>"`。
   - 新属性：`exportBusy`、`exportReady`、`exportStatus`、`exportToleranceMm` 及对应 NOTIFY 信号。
   - **`exportToleranceMm` 语义（本迭代）**：仅供程序/后续 UI 调用，0 = 自动；本轮 QML 不加
     容限输入框。该值在简化任务启动时（worker 收到快照那一刻）采样并传入任务参数，任务进行中
     或结果已缓存后再修改它**不会**影响当前/已缓存结果（rawSoup 在简化完成后即释放）；修改后
     需重新运行一次仿真才会以新值简化。若将来要支持"改容限即时重算"，需要另行保留 rawSoup 并
     重新设计缓存生命周期（不在本次范围）。
4. **QML**：
   - `Ribbon.qml` 的「仿真」标签新增组/按钮（如「导出」→「导出毛坯 STL…」，图标沿用 "export"）；
     `CamxWindow.qml` 增加该 action 分支：无结果/忙时提示或禁用；弹出保存 `FileDialog`
     （默认文件名 `stock_simplified.stl`，过滤 `STL 文件 (*.stl)`），选好后调用
     `simulation.exportStockStl(url)`；
   - 监听 `simulation.exportStatusChanged` 用现有 `toastLayer` 文案规则（含"已导出"/"导出失败"）
     弹成功/失败气泡；仿真完成 toast 不改变。
   - 具体 QML 结构由实现者按现有 `WindowManager.qml` 保存对话框模式落地，不引入新依赖。

## 10. 测试与验收

### 单元测试（`tests/sim/test_mesh_simplify.cpp`，轻量断言）

1. **焊接与拓扑预检**（不依赖 CGAL，直接调用公开入口 `weldExportMesh`，`CAMX_WITH_CGAL=OFF`
   构建下同样运行）：
   - 两个相邻立方体块的 Chunk 网格（共享边界顶点重复、flat-shaded 顶点复制）→ 焊接后
     顶点数为共享拓扑、开放边 0、非流形边 0；
   - 构造缺一面网格 → 报告 `openEdges>0`，`ok=false`；
   - 构造三面共边 → 报告 `nonManifoldEdges>0`，`ok=false`；
   - 退化三角形、反向重复三角形被剔除/拒绝；
   - 另测 `simplifyMeshForExport`：预检失败时返回预检错误；预检通过但 CGAL 关闭时返回
     `"CGAL 未启用（CAMX_WITH_CGAL=OFF）"` 且阶段 1 统计已填充。
2. **平面片重网格**（CGAL 可用时）：
   - 20×20 细分的立方体（4800 三角形）→ 平面阶段后 12 三角形，闭合、流形、外向，
     体积相对误差 <1e-9；`simplifiedTriangles == 12`（QEM 无可折叠/约束保护后不增不减）。
   - L 形棱柱/带槽方块：平面片数量与角点正确，平面保持、直棱保留。
3. **曲率区 QEM**（CGAL）：
   - 参数化球面/圆柱网格（double 坐标）：ε=0.01（半径 10 mm）→ 简化后面数至少降到 1/5，
     闭合、流形、外向、无自交，out-to-in 与 in-to-out 最大偏差均 ≤ ε+deviationSlack（硬门限），
   球半径/体积误差有界；
   - 同一输入 ε 更小 → 面数更多且偏差更小；ε 更大 → 面数更少；
   - `maxFaces` 限制时到达目标附近停止且结果仍合法。
4. **平面+曲面混合**：细分的盒子顶面挖一个圆柱孔（或一个半球凸起）→ 顶面变少量三角形、
   孔壁/球面按 ε 简化，孔口/交线棱边保持，水密、体积误差有界。
5. **STL 输出**：
   - 写二进制 STL 后用现有 `Sim/Stock/stl_reader` 读回：三角形数一致、顶点/法线在 float32
     精度内一致、法线单位且与绕向一致；文件头不以 `solid` 开头；失败路径不残留文件。
6. **集成/端到端**（复用 demo 测试的构图方式，不启动 GUI）：
   - 三轴平底刀铣圆（`three_axis_demo` 配置，dexelStep=1.0）、球头下孔、S 件（finalOnly）
     的最终 `visible` 合并网格作为 rawSoup：焊接后输入闭合；简化后 `ok=true`、闭合、
     无明显体积误差、面数显著下降、双程偏差 ≤ 自动容限；记录面数/耗时/偏差到测试输出。
   - 这些用例同时验证 `render` 之外不依赖任何 GUI/OCCT。
7. **取消与确定性**：
   - 预置 cancel=true → 结果 `cancelled=true, ok=false`，返回迅速；
   - 同输入同参数跑两次：顶点数/三角形数/体积/偏差一致（若 CGAL 优先队列平局导致顺序差异，
     允许三角形顺序不同但几何集合/数量一致，测试按排序后的三角形集合比较）。
8. **CGAL OFF 构建**：`-DCAMX_WITH_CGAL=OFF` 编译运行，简化返回明确错误，非 CGAL 断言全部通过。

### 验收标准

- 上述测试在 Debug/Release 构建全部通过（`ctest -R sim.mesh_simplify` 等）。
- 典型导出（平底刀铣圆、球头下孔、S 件、NC 示例）：STL 读回闭合、流形、法向一致；
  平面区域面数从万级降到个位/十位；整体三角形数下降一个数量级以上；双程偏差 ≤ 自动容限；
  导出过程 GUI 不卡顿，状态栏/气泡给出结果摘要。
- 性能基准报告（不计入硬门限，但需记录）：给出 1.0/0.5 mm 步长下的网格规模、各阶段耗时、
  简化后面数与峰值内存，确认可在后台数秒内完成、必要时据此调 `maxFaces`/过滤策略。

## 11. 风险与回退

| 风险 | 应对 |
|---|---|
| CGAL 模板编译耗时/警告 | 单 TU 隔离；MSVC 必要时 `/bigobj`；不把 CGAL 头文件放进其他源文件 |
| Boost/Eigen 路径依赖本机绝对路径 | CMake cache 变量可覆盖；缺失时 `CAMX_WITH_CGAL` 降级为 stub 并明确警告；README/注释写清依赖 |
| `Polyhedral_envelope_filter` 在百万级网格上建包络/查询慢 | 基准测试；报告分阶段耗时；可选将 `maxFaces` 作为用户可调；若仍不可接受，再评估 `FastEnvelope_filter`（近似）或仅在超过规模阈值时采样校验，但默认保持精确包络 |
| 输入来自 STL 毛坯直显时出现开放边/非流形 | 阶段 1 预检直接失败并报告数量与来源；不写坏 STL |
| `remesh_planar_patches` 输出空/异常 | 捕获失败并回退方案 B（仅 QEM），报告 warning |
| 自交检测在超大网格上过慢 | 基准后决定是否按面数阈值默认关闭（由 `runSelfIntersectionCheck` 暴露）；关闭时报告标注未检查 |
| CGAL 折叠引入自交（薄壁 <2ε） | 包络 + 法线过滤 + 最终自交检测；检测到即失败不导出，用户可调小 `exportToleranceMm` 重试 |
| 导出网络/线程关闭时序 | 析构/reset 取消并 join 后台线程；结果按 generation 校验后丢弃过期任务 |

## 12. 留给实现者的空间

- `mesh_simplify_common.cpp` 内部哈希/结构具体实现与命名。
- `finishWithFinalMesh` 的具体签名与各 worker 出口改造方式（要求统一、不遗漏、暂停/失败不抓取）。
- QML 导出按钮的组位置/禁用态视觉细节；导出写在 GUI 线程还是后台线程（按简单稳妥实现）。
- 新增 `warning` 字段/日志方式；测试中具体球面/圆柱/带孔构件的生成方式与阈值数值
  （保证满足验收标准即可）。
- 若基准显示 `Polyhedral_envelope_filter` 初始化或 `does_self_intersect` 在最大规模下过慢，
  可在不改变默认语义的前提下调整默认 `runSelfIntersectionCheck` 触发策略，但须在报告与文档中记录。
