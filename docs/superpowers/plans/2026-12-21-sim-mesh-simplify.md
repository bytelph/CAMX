# 仿真结果网格 CGAL 简化（STL 导出）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 仿真成功后把最终重建网格全局焊接为水密流形网格，用 CGAL 平面片精确重网格 + 受包络约束的 QEM 边折叠简化，并导出为二进制 STL；现有按 Chunk/分页显示管线保持不变。

**Architecture:** 新增 Qt-free 的 `src/Sim/Export/` 模块：阶段 1 合并/位置焊接/拓扑预检（不依赖 CGAL，`weldExportMesh`）+ 二进制 STL 写（`writeBinaryStl`）；阶段 2–5 在唯一 CGAL 编译单元 `mesh_simplify_cgal.cpp` 内完成 `repair_polygon_soup`/`orient_polygon_soup`/非流形顶点拆分、`remesh_planar_patches` 平面片精确重网格、`Surface_mesh_simplification::edge_collapse`（Garland-Heckbert QPM + `Polyhedral_envelope_filter(ε)` + 特征边约束）、双程偏差/自交/体积校验。`SimulationController` 在 worker 成功收尾时抓取最终网格快照、后台线程简化并缓存；QML 增加导出按钮与保存对话框。

**Tech Stack:** C++17、MSVC 2022、CMake（VS 17 2022 生成器）、Qt 6.8.3 Quick/QML、CGAL 6.1.3（`src/3rdparty/CGAL_6.1.3`，GPL-3）、Boost 1.89 头文件、Eigen 头文件（均仅头文件使用）。

**Spec:** `docs/superpowers/specs/2026-12-21-sim-mesh-simplify-design.md`

## Global Constraints

- 遵循 `docs/superpowers/specs/2026-12-21-sim-mesh-simplify-design.md` 全部决定；本计划与 spec 冲突时以 spec 为准（本计划中的测试构型/阈值是 spec 验收的具体化）。
- `src/Sim` 必须 Qt-free / OCCT-free；CGAL 头文件只允许出现在 `src/Sim/Export/mesh_simplify_cgal.cpp` 一个源文件；公开头文件不暴露 CGAL 类型。
- Kernel：`CGAL::Exact_predicates_inexact_constructions_kernel`（EPICK）；网格类型 `CGAL::Surface_mesh<K::Point_3>`；不链接 GMP/MPFR。
- CGAL 只靠头文件：`CAMX_CGAL_DIR`（默认 `${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3`）、`CAMX_BOOST_INCLUDE_DIR`（默认 `E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0`）、`CAMX_EIGEN_INCLUDE_DIR`（默认 `E:/ProjectSpace/boundederrorsimulation/ThirdPart/eigen3`）；`CAMX_WITH_CGAL` 默认 ON；头文件缺失或 OFF 时编译 stub，返回 `"CGAL 未启用（CAMX_WITH_CGAL=OFF）"`，其余测试（含非 CGAL 断言）必须通过。
- 默认值（spec §7）：`toleranceMm=0` 自动 `clamp(0.02*dexelStepMm, 0.001, 0.02)`；`planarCosThreshold=1.0`（精确共面/共线）；`featureAngleDeg=30.0`；`maxFaces=0`；`weldEpsilonMm=0` 自动 `max(GeometryTolerance{}.vertexWeldEpsilon, 8*FLT_EPSILON*maxAbsCoord)`；`enablePlanarStage=true`；`runSelfIntersectionCheck=true`。
- 双程偏差均为硬门限：`maxDeviationOutToInMm` 与 `maxDeviationInToOutMm` ≤ `toleranceUsedMm + deviationSlack`，`deviationSlack = max(1e-5, 8*FLT_EPSILON*maxAbsCoord)`；in-to-out 不通过时 ε 减半重试最多 2 次（共 3 次尝试），仍不通过则失败不导出。
- 不调用任何补面/自交修复 API（`triangulate_hole`、`repair_self_intersections` 等）；不修改 Tri-Dexel/Z-Map 真值、Chunk 重建、分页显示、回放缓存。
- 错误文案精确值：`"CGAL 未启用（CAMX_WITH_CGAL=OFF）"`、`"没有可导出的网格"`、`"输入网格不闭合：N 条开放边"`、`"输入网格非流形：N 条非流形边"`、`"已取消"`、`"输入网格包含反向重复的面（重叠薄片）"`；预检失败优先于 CGAL 未启用提示。
- 二进制 STL：80 字节头以 `"CAMX stock mesh"` 开头（不得以 `solid` 开头）其余清零；uint32 三角形数；每三角形 = 法线 3×float + 3 顶点×3×float + 2 字节属性 0；写 `<path>.tmp` 后 `std::filesystem::rename`，失败清理临时文件。
- 目标测试矩阵（CMake 配置已存在）：`cmake --build build --config Release --target <target>`，`ctest --test-dir build -C Release -R <name> --output-on-failure`；构建目录 `build` 为 Visual Studio 17 2022、Qt `D:/Qt/6.8.3/msvc2022_64`、`CAMX_BUILD_TESTS=ON`。

## Review Focus

1. **畸形输入（空/开放边/非流形边/反向重复面）**：必须在阶段 1 报出带数量的明确错误、绝不写出 STL。→ Task 1 的 `welding`/`precheck` 测试。
2. **捏合非流形顶点（两个闭合体共享一个顶点）**：应拆分顶点并按两个闭合分量继续简化，而不是拒绝或产出非流形网格。→ Task 3 的 `cgalPinchedVertexRepair` 测试。
3. **加工平面与锐棱**：共面片必须精确缩减且体积不变、直棱保留。→ Task 2 的 `cgalPlanarCube`、`cgalPlanarPrism` 测试。
4. **薄特征被大容限"抹掉"导致反向偏差超限**：必须由 in-to-out 门限/重试兜住（成功则双程偏差都 ≤ 容限，否则失败）。→ Task 3 的 `cgalThinSlabContract` 测试。
5. **后台简化期间 reset / 重新仿真 / 导出未就绪**：旧 generation 结果必须丢弃、取消后不出旧 STL；导出请求在简化进行中挂起、完成后原子写出。→ Task 3 `cgalCancel` 测试 + Task 7 手动验证步骤。

## File Structure

新增：
- `src/Sim/Export/mesh_simplify.h` — 公开接口与数据类型（Qt-free、无 CGAL 类型）
- `src/Sim/Export/mesh_simplify_common.cpp` — `weldExportMesh`、`writeBinaryStl`
- `src/Sim/Export/mesh_simplify_stub.cpp` — 未启用 CGAL 时的 `simplifyMeshForExport` 占位（仍执行阶段 1）
- `src/Sim/Export/mesh_simplify_cgal.cpp` — 唯一 CGAL TU：阶段 2–5、偏差测量、转 `TriMesh`
- `src/Sim/Export/export_mesh_capture.h` / `.cpp` — `mergeExportChunks`、`effectiveSamplingStepMm(TriDexelModel/ZMapModel)`
- `tests/sim/test_mesh_simplify.cpp` — 单测与场景测试（Task 1/2/3/4/5 逐步扩充）

修改：
- `CMakeLists.txt`（根）— `CAMX_WITH_CGAL`、CGAL/Boost/Eigen cache 变量、`CAMX_CGAL_ENABLED`
- `src/Sim/CMakeLists.txt` — Export 源文件与 CGAL include/宏
- `tests/sim/CMakeLists.txt` — `test_sim_mesh_simplify` 目标与 ctest
- `src/Sim/Demo/nc_milling_demo.h` / `.cpp` — `NcMillingSummary::effectiveDexelStep`
- `tests/sim/test_nc_milling_demo.cpp` — 断言有效步长 + 最终网格简化
- `src/Gui/SimulationController.h` / `.cpp` — 快照捕获、后台简化、导出接口与属性、生命周期
- `src/Gui/qml/Ribbon.qml`、`src/Gui/qml/CamxWindow.qml` — 导出入口、保存对话框、结果气泡

---

### Task 1: Export 公开接口 + 阶段 1 焊接/预检 + 二进制 STL 写 + stub

**Files:**
- Create: `src/Sim/Export/mesh_simplify.h`
- Create: `src/Sim/Export/mesh_simplify_common.cpp`
- Create: `src/Sim/Export/mesh_simplify_stub.cpp`
- Modify: `src/Sim/CMakeLists.txt`（在 `add_library(camx_sim STATIC ...)` 列表中加入 `Export/mesh_simplify.h`、`Export/mesh_simplify_common.cpp`、`Export/mesh_simplify_stub.cpp`）
- Create: `tests/sim/test_mesh_simplify.cpp`
- Modify: `tests/sim/CMakeLists.txt`（新增 target、加入 `/utf-8` 目标列表、`add_test(NAME sim.mesh_simplify COMMAND test_sim_mesh_simplify)`）

**Interfaces:**
- Produces（后续所有任务依赖，签名/字段名必须逐字一致）：

```cpp
namespace camx::sim {

struct MeshSimplifyParams {
    double toleranceMm = 0.0;
    double autoToleranceRatio = 0.02;
    double dexelStepMm = 0.0;
    double planarCosThreshold = 1.0;
    double featureAngleDeg = 30.0;
    std::size_t maxFaces = 0;
    double weldEpsilonMm = 0.0;
    bool enablePlanarStage = true;
    bool runSelfIntersectionCheck = true;
};

struct MeshSimplifyReport {
    bool ok = false;
    std::string error;
    std::string warning;
    bool cancelled = false;
    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t planarTriangles = 0;
    std::size_t simplifiedTriangles = 0;
    std::size_t inputOpenEdges = 0, inputNonManifoldEdges = 0;
    std::size_t components = 0;
    std::size_t qemAttempts = 0;
    bool closed = false, manifold = false, outward = false;
    bool selfIntersecting = false;
    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0;
    double maxDeviationInToOutMm = 0.0;
    double rmsDeviationMm = 0.0;
    double volumeBefore = 0.0, volumeAfter = 0.0;
    std::array<double, 5> stageElapsedMs{};
};

struct MeshSimplifyResult {
    TriMesh mesh;
    MeshSimplifyReport report;
};

struct MeshWeldResult {
    bool ok = false;
    std::string error;
    TriMesh mesh;
    std::size_t inputTriangles = 0;
    std::size_t weldedVertices = 0, weldedTriangles = 0;
    std::size_t openEdges = 0, nonManifoldEdges = 0;
};

MeshWeldResult weldExportMesh(const TriMesh& rawSoup, const MeshSimplifyParams& params);
MeshSimplifyResult simplifyMeshForExport(const TriMesh& rawSoup,
                                         const MeshSimplifyParams& params,
                                         const std::atomic<bool>* cancel = nullptr);
bool writeBinaryStl(const std::string& path, const TriMesh& mesh,
                    std::string* error = nullptr);

} // namespace camx::sim
```

- `mesh_simplify_stub.cpp` 的 `simplifyMeshForExport`：先调用 `weldExportMesh` 并填充 `report.inputTriangles/weldedVertices/weldedTriangles/inputOpenEdges/inputNonManifoldEdges`；`weld.ok==false` 时 `report.ok=false; report.error=weld.error`；否则 `report.ok=false; report.error="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`，`report.closed=report.manifold=true`。

- [ ] **Step 1: 写失败测试**（`tests/sim/test_mesh_simplify.cpp`，沿用 `tests/sim/test_runner.h` 的 `CHECK`/`CHECK_NEAR`/`reportAndExit()`）

辅助生成器（测试内匿名命名空间实现）：
- `TriMesh makeGridBoxSoup(int n, double side)`：`[0,side]^3` 长方体，6 个面各 `n×n` 四边形分 2 三角形，**flat-shaded（每三角形推入 3 个独立顶点）**，外法向绕向。
- `TriMesh makeOpenCubeSoup()`：`makeGridBoxSoup(1, 2.0)` 删掉最后一个三角形（缺一面）。
- `TriMesh makeNonManifoldEdgeSoup()`：3 个三角形共享无向边 `(0,0,0)-(2,0,0)`，第三顶点分别为 `(0,2,0)`、`(0,0,2)`、`(0,-2,0)`。
- `TriMesh makeTetraSoupWithShift(double shift)`：闭合外向四面体 `(0,0,0),(1,0,0),(0,1,0),(0,0,1)`，其中一条含 `(1,0,0)` 的面上该顶点改为 `(1+shift,0,0)`。
- STL 读回使用 `Sim/Stock/stl_reader.h` 的 `readStlFile(path)`，临时文件放 `std::filesystem::temp_directory_path()`。

断言（每个断言一个 `CHECK`/`CHECK_NEAR`）：
1. `emptyInputRejected`：`weldExportMesh(TriMesh{}, {})` → `!ok`，`error=="没有可导出的网格"`。
2. `weldGridBox`：`makeGridBoxSoup(4, 2.0)` → `inputTriangles==192`，`weldedVertices==98`（`5^3-3^3`），`weldedTriangles==192`，`openEdges==0`，`nonManifoldEdges==0`，`ok`，`mesh.vertices.size()==98`，`mesh.triangles.size()==192`。
3. `weldOpenCubeRejected`：`makeOpenCubeSoup()` → `!ok`，`openEdges==3`，`error.find("不闭合")!=npos`。
4. `weldNonManifoldEdgeRejected`：`makeNonManifoldEdgeSoup()` → `!ok`，`nonManifoldEdges==1`，`error.find("非流形")!=npos`。
5. `weldDegenerateDuplicate`：闭合立方体 soup + 1 个零面积三角形 → `inputTriangles==13`, `weldedTriangles==12`, `ok`；再追加一个与已有面**同绕向**重复三角形 → `weldedTriangles==12`, `ok`；改为**反绕向**重复 → `!ok`, `error.find("重复")!=npos`。
6. `weldToleranceOption`：`makeTetraSoupWithShift(5e-5)`，`params.weldEpsilonMm=1e-4` → `ok`, `weldedVertices==4`, `weldedTriangles==4`；同 soup 用 `weldEpsilonMm=1e-6` → `!ok`, `openEdges>0`。
7. `binaryStlRoundTrip`：对 `weldGridBox(1,2.0).mesh` 调 `writeBinaryStl` 到临时 `.stl` → 返回 true；`readStlFile` → `ok`, `triangles.size()==12`，包围盒 min≈(0,0,0)、max≈(2,2,2)（1e-5），每面 `norm((b-a)×(c-a))` 长度≈1（1e-4）且与文件法线点积 > 0.999；文件前 5 字节 != `"solid"`；`writeBinaryStl("<不存在目录>/x.stl", ...)` → false、`error` 非空、目标文件不存在、无残留 `.tmp`。
8. `stubAndPrecheckOrder`：`simplifyMeshForExport(openCube, {})` 在任意编译配置下都返回 `!ok` 且 `error.find("不闭合")!=npos`；对 `makeGridBoxSoup(1,2.0)` 的结果：
   - `#ifndef CAMX_HAS_CGAL`：`!report.ok`，`report.error=="CGAL 未启用（CAMX_WITH_CGAL=OFF）"`，`report.inputTriangles==12`，`report.weldedTriangles==12`，`report.weldedVertices==8`。
   - `#ifdef CAMX_HAS_CGAL`：只断言 `report.inputTriangles==12 && report.weldedTriangles==12 && report.weldedVertices==8`（后续任务覆盖 ok 路径）。

`tests/sim/CMakeLists.txt` 追加：

```cmake
add_executable(test_sim_mesh_simplify
    test_mesh_simplify.cpp
)
target_link_libraries(test_sim_mesh_simplify PRIVATE camx_sim)
if(CAMX_CGAL_ENABLED)
    target_compile_definitions(test_sim_mesh_simplify PRIVATE CAMX_HAS_CGAL=1)
endif()
```

（`CAMX_CGAL_ENABLED` 在 Task 2 根 CMake 中定义；Task 1 尚未定义时 `if` 为假即可，可在 Task 1 临时写 `if(DEFINED CAMX_CGAL_ENABLED AND CAMX_CGAL_ENABLED)`，Task 2 改为上面形式。）同时把 `test_sim_mesh_simplify` 加入文件末尾 `foreach(${t} ...)` 的 `/utf-8` 列表（`test_sim_mesh_lod` 附近）并加 `add_test(NAME sim.mesh_simplify COMMAND test_sim_mesh_simplify)`。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify`
Expected: 编译/链接失败（`Sim/Export/mesh_simplify.h` 不存在、`weldExportMesh`/`writeBinaryStl`/`simplifyMeshForExport` 未定义）。

- [ ] **Step 3: 实现 `mesh_simplify.h`、`mesh_simplify_common.cpp`、`mesh_simplify_stub.cpp`**

`weldExportMesh` 按 spec §6 阶段 1：
- `inputTriangles = rawSoup.triangles.size()`；空 soup（无三角形或无顶点）返回 `error="没有可导出的网格"`。
- 计算 `maxAbsCoord`；`weldEps = params.weldEpsilonMm > 0 ? params.weldEpsilonMm : std::max(GeometryTolerance{}.vertexWeldEpsilon, 8.0 * std::numeric_limits<float>::epsilon() * maxAbsCoord)`。
- 空间哈希 `cell = weldEps`，格坐标 `floor(coord / cell)`；按输入顶点顺序处理，查 3×3×3 邻格内距离² ≤ weldEps² 的已存在代表点，命中取**索引最小**者，否则新建（新建顺序即输出顶点顺序 → 确定性）。
- 按输入三角形顺序处理：跳过越界/非有限坐标/焊接后索引重复/面积 ≤ `GeometryTolerance{}.degenerateTriangleArea` 的三角形；顶点索引排序后的 canonical key 查重：同绕向重复丢弃后者，反绕向重复立即返回 `error="输入网格包含反向重复的面（重叠薄片）"`（绕向奇偶用排序置换的逆序数判定）。
- 统计无向边（min,max）出现次数：`openEdges = count==1`，`nonManifoldEdges = count>2`；报告全部填充。若 `nonManifoldEdges>0` → `error="输入网格非流形：" + N + " 条非流形边"`；否则若 `openEdges>0` → `error="输入网格不闭合：" + N + " 条开放边"`；`ok=false`。仅当全 0 时 `ok=true`。
- 输出 `mesh`：压缩掉未被保留三角形引用的顶点（重建索引），`weldedVertices=mesh.vertices.size()`，`weldedTriangles=mesh.triangles.size()`。

`writeBinaryStl` 按 spec §6 阶段 6：遍历三角形用 double 叉积计算法线并归一化，长度 ≤ 0 或非有限 → 失败 `error="网格包含退化三角形"`；写 `path + ".tmp"`（80 字节头前 14 字节拷贝 `"CAMX stock mesh"` 其余 0；`uint32_t count`；每三角形写 `float[3]` 法线、3×`float[3]` 顶点、`uint16_t(0)`）；流失败或 rename 失败删除临时文件并返回 false + 错误文本；`error` 允许为 nullptr。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify` 然后 `ctest --test-dir build -C Release -R sim.mesh_simplify --output-on-failure`
Expected: PASS（`N checks, 0 failures`）。

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt src/Sim/CMakeLists.txt src/Sim/Export tests/sim/CMakeLists.txt tests/sim/test_mesh_simplify.cpp
git commit -m "feat(sim): export mesh weld/precheck, binary STL writer, simplify API"
```

---

### Task 2: CGAL 构建接入 + 阶段 2 修复/定向 + 阶段 3 平面片重网格

**Files:**
- Modify: `CMakeLists.txt`（根）
- Modify: `src/Sim/CMakeLists.txt`
- Create: `src/Sim/Export/mesh_simplify_cgal.cpp`
- Modify: `tests/sim/test_mesh_simplify.cpp`（增加 CGAL 平面测试与测试网格生成器）

**Interfaces:**
- Consumes: Task 1 的 `MeshSimplifyParams`/`MeshSimplifyReport`/`MeshSimplifyResult`/`weldExportMesh`。
- Produces: `simplifyMeshForExport` 的 CGAL 实现，到本任务结束为止完成阶段 1–3（平面重网格）；`SurfaceMesh`→`TriMesh` 转换 helper 与 `AABB` 偏差 helper 留到 Task 3 完整实现（本任务 `report.simplifiedTriangles = report.planarTriangles; report.selfIntersecting=false; report.qemAttempts=0;`，`maxDeviation*`/`rmsDeviationMm` 保持 0）。

根 `CMakeLists.txt` 在 `option(CAMX_WITH_OCCT ...)` 附近增加：

```cmake
option(CAMX_WITH_CGAL "构建 CGAL 网格简化（GPL-3）" ON)
set(CAMX_CGAL_DIR "${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3" CACHE PATH "CGAL 根目录")
set(CAMX_BOOST_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0"
    CACHE PATH "Boost 头文件根目录")
set(CAMX_EIGEN_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/eigen3"
    CACHE PATH "Eigen 头文件根目录")
set(CAMX_CGAL_ENABLED OFF)
if(CAMX_WITH_CGAL AND EXISTS "${CAMX_CGAL_DIR}/include/CGAL/version.h"
   AND EXISTS "${CAMX_BOOST_INCLUDE_DIR}/boost/version.hpp"
   AND EXISTS "${CAMX_EIGEN_INCLUDE_DIR}/Eigen/Dense")
    set(CAMX_CGAL_ENABLED ON)
elseif(CAMX_WITH_CGAL)
    message(WARNING "CAMX_WITH_CGAL=ON 但找不到 CGAL/Boost/Eigen 头文件，网格简化已禁用")
endif()
```

`src/Sim/CMakeLists.txt`：始终列 `Export/mesh_simplify_common.cpp`；若 `CAMX_CGAL_ENABLED` 加入 `Export/mesh_simplify_cgal.cpp`、`target_include_directories(camx_sim PRIVATE "${CAMX_CGAL_DIR}/include" "${CAMX_BOOST_INCLUDE_DIR}" "${CAMX_EIGEN_INCLUDE_DIR}")`、`target_compile_definitions(camx_sim PRIVATE CAMX_HAS_CGAL=1)`，并对该源文件 `set_source_files_properties(Export/mesh_simplify_cgal.cpp PROPERTIES COMPILE_OPTIONS "/bigobj")`（MSVC）；否则加入 `Export/mesh_simplify_stub.cpp`。`tests/sim/CMakeLists.txt` 把 `CAMX_HAS_CGAL=1` 条件改为 `if(CAMX_CGAL_ENABLED)`（已写好）。

`mesh_simplify_cgal.cpp` 内类型别名（匿名命名空间）：

```cpp
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = Kernel::Point_3;
using SurfaceMesh = CGAL::Surface_mesh<Point3>;
using EdgeDesc = boost::graph_traits<SurfaceMesh>::edge_descriptor;
using FaceDesc = boost::graph_traits<SurfaceMesh>::face_descriptor;
```

所需头文件（均来自 `src/3rdparty/CGAL_6.1.3/include`）：`CGAL/Exact_predicates_inexact_constructions_kernel.h`、`CGAL/Surface_mesh.h`、`CGAL/Polygon_mesh_processing/{repair_polygon_soup,orient_polygon_soup,polygon_soup_to_polygon_mesh,manifoldness,remesh_planar_patches,orientation,measure,self_intersections}.h`、`CGAL/boost/graph/helpers.h`、`CGAL/boost/graph/properties.h`（Task 3 再加 simplification/AABB 头）。

- [ ] **Step 1: 写失败测试**（追加到 `test_mesh_simplify.cpp`，用 `#ifdef CAMX_HAS_CGAL` 分支；新增生成器 `makeHexPrismSoup(int subdiv, double radius, double height)`：闭合外向正六棱柱，6 个矩形侧面各 `subdiv×subdiv` 四边形细分 flat-shaded，两个正六边形端盖用中心点扇形三角化）

CASE 1 `cgalPlanarCube`：`raw = makeGridBoxSoup(20, 10.0)`（4800 三角形），`params = {}`：
- `#ifdef CAMX_HAS_CGAL`：
  - `r.report.ok`；`r.report.closed && r.report.manifold && r.report.outward`；`!r.report.selfIntersecting`；
  - `r.report.inputTriangles==4800`；`r.report.weldedTriangles==4800`；`r.report.planarTriangles==12`；`r.report.simplifiedTriangles==12`；`r.mesh.triangles.size()==12`；
  - `CHECK_NEAR(r.report.volumeBefore, 1000.0, 1e-6)`；`CHECK_NEAR(r.report.volumeAfter, 1000.0, 1e-6)`；
  - 每个输出顶点按 1e-9 量化后必须存在于输入焊接顶点集合（用 `std::set<std::tuple<long long,long long,long long>>` 比较）。
- `#else`：`CHECK(!r.report.ok); CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");`

CASE 2 `cgalPlanarPrism`（`#ifdef CAMX_HAS_CGAL`）：`raw = makeHexPrismSoup(10, 4.0, 10.0)`，`params = {}`：
- `r.report.ok`，闭合/流形/外向；`r.report.planarTriangles==20`；`r.report.simplifiedTriangles==20`；
- `volumeBefore/After` 都接近 `(3*sqrt(3)/2)*16*10`（1e-6）。
- 若 `r.report.ok` 不成立，打印 `r.report.error` 便于诊断。

CASE 3 `planarStageCanBeDisabled`：`raw = makeGridBoxSoup(8, 2.0)`（输入 768 三角形），`params.enablePlanarStage=false`：
- `#ifdef CAMX_HAS_CGAL`：`r.report.ok`，`r.report.planarTriangles == r.report.weldedTriangles`（768，跳过平面阶段时 spec 规定填 weldedTriangles），`r.report.simplifiedTriangles <= 768`（Task 2 无 QEM，等于 768；Task 3 加 QEM 后允许更小）。
- `#else`：stub 错误断言。

- [ ] **Step 2: 运行确认失败**

Run: `cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_PREFIX_PATH=D:/Qt/6.8.3/msvc2022_64 -DCAMX_BUILD_TESTS=ON`（让新 CMake 选项/文件生效）
然后 `cmake --build build --config Release --target test_sim_mesh_simplify`
Expected: 编译失败（`mesh_simplify_cgal.cpp` 不存在/缺实现）。首次加入 CGAL 前确认真实报错后再实现。

- [ ] **Step 3: 实现 `mesh_simplify_cgal.cpp`（阶段 1–3）**

流程（严格按 spec §6 阶段 1–3 与 §5 报告字段）：
1. `auto weld = weldExportMesh(rawSoup, params);` 拷贝阶段 1 统计到 `report`（`inputTriangles/weldedVertices/weldedTriangles/inputOpenEdges/inputNonManifoldEdges`）；`!weld.ok` → `report.error=weld.error; return`。
2. 把 `weld.mesh` 转为 `std::vector<Point3> points` 与 `std::vector<std::vector<std::size_t>> polygons`（每个 3 元素）。
3. `PMP::repair_polygon_soup(points, polygons);` `PMP::orient_polygon_soup(points, polygons);`（忽略其 bool 返回值，不因拆点而失败）；`if (!PMP::is_polygon_soup_a_polygon_mesh(polygons)) { report.error="输入网格非流形：无法转换为流形网格"; return; }`；`SurfaceMesh smesh; PMP::polygon_soup_to_polygon_mesh(points, polygons, smesh);`；`PMP::duplicate_non_manifold_vertices(smesh);`
4. 校验：`CGAL::is_closed(smesh)`、`CGAL::is_triangle_mesh(smesh)`、`CGAL::is_valid_polygon_mesh(smesh)`、`PMP::is_outward_oriented(smesh)`；失败 → `report.error="输入网格校验失败：<具体项>"; return;`（不调用 `reverse_face_orientations`——`orient_polygon_soup` 应已外向）。`components`：给 `smesh` 加 `Surface_mesh::Face_index→std::size_t` 属性图，调 `PMP::connected_components(smesh, faceCC)`。`volumeBefore = CGAL::to_double(PMP::volume(smesh));` `stageElapsedMs[0]` 含阶段 1、`[1]` 含阶段 2。
5. 阶段 3（`params.enablePlanarStage`）：创建输入边约束属性图 `auto ecmIn = smesh.add_property_map<EdgeDesc, bool>("e:planar_constrained", false).first;`；`SurfaceMesh planarOut;` 在 `try { PMP::remesh_planar_patches(smesh, planarOut, CGAL::parameters::geom_traits(Kernel()).edge_is_constrained_map(ecmIn).cosine_of_maximum_angle(params.planarCosThreshold), CGAL::parameters::default_values()); } catch (...) { ok=false; }`；校验 `planarOut` 非空、`is_triangle_mesh`、`is_closed`、`is_valid_polygon_mesh`、`is_outward_oriented`；通过则 `smesh = std::move(planarOut);`，否则 `report.warning = "平面片重网格失败，已回退到仅 QEM"` 并保留阶段 2 网格。本任务结束：`report.planarTriangles = num_faces(smesh)`；`volumeAfter = volumeBefore`；`simplifiedTriangles = planarTriangles`；`closed=manifold=outward=true`；`ok=true`；输出转换 `TriMesh mesh`（按 `smesh.vertices()` 与 `smesh.faces()` 内部索引顺序：`Vec3` 坐标来自 `smesh.point(v)`，三角形按面绕向的 3 个顶点索引用 `static_cast<std::size_t>(v)`；`stageElapsedMs[2]` 记录阶段 3）。

> 诊断：若 `remesh_planar_patches` 因非流形顶点返回空，应先确认 `duplicate_non_manifold_vertices` 已调用；此时输出空网格会触发回退与 warning，测试 `cgalPlanarCube` 会暴露。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify`；`ctest --test-dir build -C Release -R sim.mesh_simplify --output-on-failure`
Expected: PASS（含 `cgalPlanarCube`/`cgalPlanarPrism`/`planarStageCanBeDisabled`）。若 MSVC 报 CGAL 模板编译问题：先确保只有这一个 TU 包含 CGAL、已加 `/bigobj`；不要用修改 CGAL 头文件的方式绕过。

- [ ] **Step 5: 验证 CGAL OFF 构建（stub 路径）**

```bash
cmake -S . -B build-nocgal -G "Visual Studio 17 2022" -A x64 -DCMAKE_PREFIX_PATH=D:/Qt/6.8.3/msvc2022_64 -DCAMX_BUILD_TESTS=ON -DCAMX_WITH_CGAL=OFF
cmake --build build-nocgal --config Release --target test_sim_mesh_simplify
ctest --test-dir build-nocgal -C Release -R sim.mesh_simplify --output-on-failure
```
Expected: PASS（CGAL 测试分支被 `#else` 的 stub 断言替代）。

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt src/Sim/CMakeLists.txt src/Sim/Export/mesh_simplify_cgal.cpp tests/sim/CMakeLists.txt tests/sim/test_mesh_simplify.cpp
git commit -m "feat(sim): wire CGAL and add planar-patch remeshing stage"
```

---

### Task 3: 阶段 4 QEM 边折叠 + 阶段 5 校验/偏差/重试

**Files:**
- Modify: `src/Sim/Export/mesh_simplify_cgal.cpp`
- Modify: `tests/sim/test_mesh_simplify.cpp`（增加 CGAL QEM/校验测试与生成器）

**Interfaces:**
- Consumes: Task 2 的 `SurfaceMesh`、`surfaceMeshToTriMesh`、Stage 1–3 变量。
- Produces: `simplifyMeshForExport` 完整行为（spec §6 阶段 4–5）：`report.qemAttempts`、`maxDeviation*`、`rmsDeviationMm`、`selfIntersecting`、`volumeAfter`、`simplifiedTriangles`、`cancelled`。

需追加头文件：`CGAL/Surface_mesh_simplification/edge_collapse.h`、`CGAL/Surface_mesh_simplification/Policies/Edge_collapse/{GarlandHeckbert_plane_policies,Polyhedral_envelope_filter,Bounded_normal_change_filter,Constrained_placement}.h`、`CGAL/AABB_tree.h`、`CGAL/AABB_traits_3.h`、`CGAL/AABB_triangle_primitive_3.h`、`CGAL/number_utils.h`。在匿名命名空间加 `namespace SMS = CGAL::Surface_mesh_simplification;`。

CGAL 调用形态（名字必须与 vendored CGAL 6.1.3 一致；named parameter 函数名来自 `parameters_interface.h` 的第三个参数）：
- 约束边：`auto ecmPair = smesh.add_property_map<EdgeDesc, bool>("e:qem_constrained", false); auto ecm = ecmPair.first;` 遍历 `edges(smesh)`：边界边置 true；否则取 `halfedge(e,smesh)` 两侧面 `face(h)`、`face(opposite(h))`，用顶点叉积算法线归一化后 `acos(clamp(dot,-1,1))*180/pi > params.featureAngleDeg` 置 true；退化法线置 true。
- 代价/位置：`SMS::GarlandHeckbert_plane_policies<SurfaceMesh, Kernel> gh(smesh);`；`using PlacementBase = std::decay_t<decltype(gh.get_placement())>; SMS::Constrained_placement<PlacementBase, decltype(ecm)> placement(ecm, gh.get_placement());`
- 过滤：`using BaseFilter = SMS::Bounded_normal_change_filter<>; SMS::Polyhedral_envelope_filter<Kernel, BaseFilter> filter(eps, BaseFilter());`（在 `edge_collapse` 调用同一作用域内构造并存活到调用结束）。
- 停止谓词（自定义 struct，成员 `std::size_t maxFaces; const std::atomic<bool>* cancel;`，模板 `operator()(const std::optional<FT>&, const Profile& profile, std::size_t, std::size_t) const`）：`cancel && cancel->load()` → true；`maxFaces>0 && num_faces(profile.surface_mesh())<=maxFaces` → true；否则 false。
- 调用：
  ```cpp
  SMS::edge_collapse(smesh, stopPred,
      CGAL::parameters::geom_traits(Kernel())
          .edge_is_constrained_map(ecm)
          .get_cost(gh.get_cost())
          .get_placement(placement)
          .filter(filter));
  ```
  （若 `filter` 因拷贝语义编译/运行异常，改用 `CGAL::parameters::filter(std::cref(filter))` 并确认 `edge_collapse` 只在其作用域内使用。）

- [ ] **Step 1: 写失败测试**（追加到 `test_mesh_simplify.cpp`）

新增生成器：
- `TriMesh makeSphereMesh(double radius, int lat, int lon)`：闭合外向经纬球面（共享顶点，两极单顶点 + 三角扇，中间纬带四边形分 2 三角形；`lat` 为纬带数，`lon` 为经向段数，约 `2*lon*lat` 三角形）。
- `TriMesh makeTwoTetrahedraSharingVertex()`：两个闭合外向正四面体，A 顶点 `(0,0,0),(2,0,0),(0,2,0),(0,0,2)`，B 共享 `(0,0,0)`、其余 `(-2,0,0),(0,-2,0),(0,0,-2)`。
- `TriMesh makeThinSlabSoup()`：20×20×0.05 薄板长方体，每个面 `10×10` 细分 flat-shaded 外向。

断言（`#ifdef CAMX_HAS_CGAL` 包裹全部 CGAL 断言；`#else` 保留 stub 断言即可）：

1. `cgalSphereSimplify`：`raw = makeSphereMesh(10.0, 96, 192)`，`params.toleranceMm = 0.01`：
   - `r.report.ok`；`closed && manifold && outward`；`!selfIntersecting`；
   - `r.report.inputTriangles > 30000`；
   - `r.report.simplifiedTriangles * 5 <= r.report.inputTriangles`；
   - `r.report.maxDeviationOutToInMm <= 0.01 + 1e-5`；`r.report.maxDeviationInToOutMm <= 0.01 + 1e-5`；`r.report.rmsDeviationMm <= r.report.maxDeviationOutToInMm + 1e-12`；
   - `CHECK_NEAR(r.report.toleranceUsedMm, 0.01, 1e-12)`；`std::fabs(volumeAfter-volumeBefore)/volumeBefore < 0.01`；
   - `r.mesh.triangles.size() == r.report.simplifiedTriangles`。
2. `cgalToleranceMonotonic`：`raw = makeSphereMesh(10.0, 48, 96)`；`toleranceMm=0.02` 得 `a`，`toleranceMm=0.1` 得 `b`：两者 `ok`，`a.report.simplifiedTriangles >= b.report.simplifiedTriangles`，`b.report.maxDeviationOutToInMm <= 0.1+1e-5`，`b.report.simplifiedTriangles < a.report.simplifiedTriangles`。
3. `cgalAutoTolerance`：用任一闭合网格（如 `makeGridBoxSoup(2, 2.0)`）：
   - `dexelStepMm=0.5, toleranceMm=0` → `toleranceUsedMm==0.01`（1e-12）；
   - `dexelStepMm=0.05` → `0.001`；`dexelStepMm=2.0` → `0.02`；
   - `dexelStepMm=0.5, toleranceMm=0.005` → `toleranceUsedMm==0.005`（显式值优先）。
4. `cgalMaxFaces`：`raw = makeSphereMesh(10.0, 48, 96)`，`toleranceMm=1.0, maxFaces=500`：`ok`，`simplifiedTriangles <= 500`，闭合/流形/外向，偏差 ≤ `1.0+1e-5`。
5. `cgalPinchedVertexRepair`：`raw = makeTwoTetrahedraSharingVertex()`，`params.toleranceMm=0.01`：
   - `weldExportMesh(raw, {})` → `ok`，`weldedVertices==7`，`weldedTriangles==8`，`openEdges==0`，`nonManifoldEdges==0`；
   - `simplify` → `ok`，`closed && manifold && outward`，`report.components==2`；
   - `CHECK_NEAR(report.volumeAfter, 8.0/3.0, 1e-6)`（每个四面体 4/3）。
6. `cgalThinSlabContract`：`raw = makeThinSlabSoup()`，`toleranceMm=0.5, maxFaces=0`：
   - 必须满足二者之一：`!r.report.ok`（校验失败/自交等），或 `r.report.ok && r.report.maxDeviationOutToInMm <= 0.5+1e-5 && r.report.maxDeviationInToOutMm <= 0.5+1e-5 && r.report.closed && r.report.manifold && r.report.outward`。
7. `cgalCancel`：`std::atomic<bool> cancel{true}; auto r = simplifyMeshForExport(makeSphereMesh(10.0,24,48), params, &cancel);` → `!r.report.ok`，`r.report.cancelled`，`r.report.error=="已取消"`，`r.mesh.triangles.empty()`。
8. `cgalDeterminismAndStl`：`raw = makeSphereMesh(10.0, 24, 48)`，`toleranceMm=0.05` 跑两次 `a`,`b`：都 `ok`；`a.report.simplifiedTriangles==b.report.simplifiedTriangles`；`CHECK_NEAR(a.report.volumeAfter,b.report.volumeAfter,1e-9)`；`CHECK_NEAR(a.report.maxDeviationInToOutMm,b.report.maxDeviationInToOutMm,1e-9)`；把 `a.mesh` 写二进制 STL 后用 `readStlFile` 读回：`ok`，`triangles.size()==a.mesh.triangles.size()`，法线均单位长度（1e-4），包围盒落在 [-10.1,10.1] 内且跨度 > 19.0。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify`
Expected: FAIL（`cgalSphereSimplify` 面数不降/字段为 0/偏差断言失败）。

- [ ] **Step 3: 实现阶段 4–5**

按 spec §6 阶段 4–5：
1. 取消检查：入口/阶段间若 `cancel && cancel->load()` → `report.cancelled=true; report.error="已取消"; report.ok=false; mesh 留空; return`。
2. 在阶段 3 定稿后保存 `SurfaceMesh baseMesh = smesh;` 与 `maxAbsCoord`（来自 `weld.mesh.vertices`），`tol = toleranceUsedMm`（计算：`params.toleranceMm > 0 ? params.toleranceMm : clamp(params.autoToleranceRatio * params.dexelStepMm, 0.001, 0.02)`；若 `toleranceMm<=0 && dexelStepMm<=0` 取 0.001），`slack = std::max(1e-5, 8.0 * FLT_EPSILON * maxAbsCoord)`。
3. 重试循环 `for (int attempt = 0; attempt < 3; ++attempt)`：
   - `smesh = baseMesh; eps = tol / (1 << attempt); report.qemAttempts = attempt + 1;`
   - 建约束边/`gh`/`placement`/`filter`/`stopPred` 并调用 `SMS::edge_collapse`（见上方 Interfaces）；调用后若 `cancel && cancel->load()` → 取消返回。
   - 校验：`is_closed/is_triangle_mesh/is_valid_polygon_mesh/is_outward_oriented` 与流形（边/顶点计数，用 `PMP::is_valid_polygon_mesh` + `is_closed` + Surface_mesh 半结构即可；若失败记录 error 并继续重试/失败）。
   - 偏差测量（`AABB_tree`）：
     - 原始网格 = `weld.mesh` 三角面 → `std::vector<Kernel::Triangle_3>` → `AABB_tree<AABB_traits_3<Kernel, AABB_triangle_primitive_3<Kernel, const_iterator>>>`（`build()`）；
     - 简化网格 = 当前 `smesh` 面 → 另一棵树；
     - 采样点：网格的全部顶点 + 每三角形重心 + 每三角形 3 条边中点（重复采样允许）；`outToInMax/Rms` = 简化采样点到原始树距离（`sqrt(to_double(tree.squared_distance(p)))`）；`inToOutMax` = 原始 `weld.mesh` 的顶点/重心/边中点采样点到简化树距离。
     - 落报告：`maxDeviationOutToInMm`、`rmsDeviationMm`（简化侧）、`maxDeviationInToOutMm`。
   - 自交（`runSelfIntersectionCheck`）：阶段 2 网格计算一次 `inputSelf = PMP::does_self_intersect(stage2Mesh)`（在阶段 3 前保存副本或先计算）；每次尝试对当前 `smesh` 调 `PMP::does_self_intersect(smesh)`；若最终自交且 `!inputSelf` → 该次尝试失败（error `"简化结果校验失败：存在自交"`）并继续重试；若 `inputSelf` 且最终自交 → `report.selfIntersecting=true` 仍可接受。
   - 通过条件：拓扑/定向合法、无不可接受自交、`maxDeviationOutToIn <= tol+slack && maxDeviationInToOut <= tol+slack`。通过 → break；否则记录最后一次 error 并进入下一次尝试（`smesh` 下次从 `baseMesh` 恢复）。
4. 三次均失败 → `report.ok=false`，error 填最后失败原因（反向偏差超限时 `"简化结果校验失败：反向偏差 x mm 超过容限 y mm"`），`mesh` 留空；`stageElapsedMs[3]`/`[4]` 记录 QEM 与校验耗时。
5. 成功后：`report.simplifiedTriangles = num_faces(smesh)`；`volumeAfter = to_double(PMP::volume(smesh))`；`closed/manifold/outward=true`；`ok=true`；`mesh = surfaceMeshToTriMesh(smesh)`。`report.toleranceUsedMm = tol`；`report.planarTriangles` 在阶段 3 后即记录（未跳过时为阶段 3 输出面数，跳过时 = weldedTriangles）。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify`；`ctest --test-dir build -C Release -R sim.mesh_simplify --output-on-failure`
Expected: PASS（全部 CGAL 用例；若 `cgalSphereSimplify` 面数压缩比不达 5 倍，先检查包络 filter 是否真的启用/传播 `smesh` 没被无意重排；不要放宽容限断言掩盖问题，可把球细分/半径倍数按理论值调整并在测试注释写清）。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Export/mesh_simplify_cgal.cpp tests/sim/test_mesh_simplify.cpp
git commit -m "feat(sim): add envelope-bounded QEM edge collapse and validation"
```

---

### Task 4: 真实重建场景端到端测试（平面/曲面/自动容限）

**Files:**
- Modify: `tests/sim/test_mesh_simplify.cpp`（追加场景测试）
- 可能微调：`src/Sim/Export/mesh_simplify_cgal.cpp`（若场景暴露缺陷，按 spec 修实现而非放宽断言）

**Interfaces:**
- Consumes: `simplifyMeshForExport`、`buildFlatCircleDemo`/`buildBallHoleDemo`（`Sim/Demo/three_axis_demo.h`）、`ZMapSweepProcessor`（`Sim/ZMap/zmap_sweep.h`）、`buildZMapSurfaceMesh`（`Sim/ZMap/zmap_surface.h`）。
- 复用 `tests/sim/test_flat_circle_demo.cpp` 的 ZMap 驱动方式：对 `demo.op.poses` 相邻位姿调用 `ZMapSweepProcessor::process(demo.stock, demo.op.profile, poses[i], poses[i+1], ++sid)` 全部 Applied 后取 `buildZMapSurfaceMesh(demo.stock)`。

- [ ] **Step 1: 写失败/校准测试**

`#ifdef CAMX_HAS_CGAL` 下新增：
1. `sceneFlatCircle`：`FlatCircleDemo demo = buildFlatCircleDemo(1.0, 24);` 跑完所有段；`const TriMesh raw = buildZMapSurfaceMesh(demo.stock);`；`MeshSimplifyParams p; p.dexelStepMm = 1.0;`（自动容限 = 0.02）；`r = simplifyMeshForExport(raw, p)`：
   - `r.report.ok`；`closed && manifold && outward`；`!selfIntersecting`；
   - `r.report.inputTriangles > 5000`；`r.report.simplifiedTriangles * 2 <= r.report.inputTriangles`（平面片主导，至少减半）；
   - `r.report.maxDeviationOutToInMm <= 0.02 + 1e-5`；`r.report.maxDeviationInToOutMm <= 0.02 + 1e-5`；
   - `std::fabs(volumeAfter - volumeBefore) / volumeBefore < 0.02`。
   - 输出一行 `std::printf("sceneFlatCircle: %zu -> %zu tris, dev %.4g/%.4g mm, %.1f ms\n", ...)`。
2. `sceneBallHole`：`BallHoleDemo demo = buildBallHoleDemo(1.0, 12);` 跑完所有段；`raw = buildZMapSurfaceMesh(demo.stock)`；`p.dexelStepMm = 1.0`：
   - `r.report.ok`；闭合/流形/外向；`r.report.inputTriangles > 2000`；`r.report.simplifiedTriangles * 2 <= r.report.inputTriangles`；双程偏差 ≤ `0.02+1e-5`；体积相对误差 < 0.02；打印统计行。
3. `sceneFlatCircleSmallerTolerance`：同一 `FlatCircleDemo` 网格用 `p.toleranceMm = 0.002`（`dexelStepMm` 仍 1.0）：`ok`，闭合，双程偏差 ≤ `0.002+1e-5`，`simplifiedTriangles >= sceneFlatCircle 的 simplifiedTriangles`（保存两次结果比较；容限更小不应更激进）。若实现上相同（都触底）也允许相等。

- [ ] **Step 2: 运行确认（记录基线数据）**

Run: `cmake --build build --config Release --target test_sim_mesh_simplify`；`ctest --test-dir build -C Release -R sim.mesh_simplify --output-on-failure`
Expected: 初次可能因实现/阈值失败；记录打印的面数/偏差/耗时作为性能基线（Release 下 FlatCircle 1.0 步长场景目标在数秒内完成；若远超，记录并回报数据，不要静默放宽偏差断言）。另在本地把 `sceneFlatCircle` 的步长临时改为 0.5 跑一次，记录 0.5 mm 步长的网格规模/各阶段耗时/简化后面数/峰值内存（作为 spec §10 的性能基准报告，不把 0.5 的耗时写成硬断言）。

- [ ] **Step 3: 修复场景暴露的问题**

若失败，按顺序检查：焊接是否误并/漏并（开放边/非流形会直接 `ok=false` 且 error 给出数量）；ZMap 墙面/底面是否共面精确；包络 epsilon 是否正确传入（应为 `toleranceUsedMm`）；自交检测是否误报。修复后重跑 Step 2 直到 PASS，并在测试里保留统计打印。

- [ ] **Step 4: Commit**

```bash
git add tests/sim/test_mesh_simplify.cpp src/Sim/Export/mesh_simplify_cgal.cpp
git commit -m "test(sim): end-to-end mesh simplification on reconstructed demo scenes"
```

---

### Task 5: 快照/有效步长辅助 + NC 有效步长

**Files:**
- Create: `src/Sim/Export/export_mesh_capture.h` / `.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入这两个文件）
- Modify: `src/Sim/Demo/nc_milling_demo.h` / `.cpp`
- Modify: `tests/sim/test_nc_milling_demo.cpp`
- Modify: `tests/sim/test_mesh_simplify.cpp`（辅助函数测试）

**Interfaces:**
- Produces:
```cpp
// src/Sim/Export/export_mesh_capture.h
namespace camx::sim {
TriMesh mergeExportChunks(const std::map<ChunkCoord, ChunkMesh>& visible);
double effectiveSamplingStepMm(const TriDexelModel& model); // max(xGrid/yGrid/zGrid 的 du,dv)
double effectiveSamplingStepMm(const ZMapModel& model);    // max(dx, dy)
}
```
- `NcMillingSummary` 新字段 `double effectiveDexelStep = 0.0;`：在 `runNcMillingJob` 中 `adaptGridToSmallTool` 自适应块结束之后立即赋值 `summary.effectiveDexelStep = job.dexelStep;`（此后两条分支共用）。

- [ ] **Step 1: 写失败测试**

`tests/sim/test_mesh_simplify.cpp` 追加：
- `mergeExportChunksTest`：构造两个 `ChunkMesh`（各 1 个三角形、2 个/3 个顶点，`ChunkCoord{0,0,0}` 与 `{1,0,0}`），`std::map<ChunkCoord, ChunkMesh> visible`；`mergeExportChunks` 后 `vertices.size()==两网格顶点数之和`，`triangles.size()==2`，第二三角形索引偏移 = 第一网格顶点数，坐标与输入一致。
- `effectiveStepTest`：`TriDexelModel m = makeSolidStock(RectangularStockSpec{100.0, 60.0, 20.0}, 0.5);` → `CHECK_NEAR(effectiveSamplingStepMm(m), 0.5, 1e-12)`；`ZMapModel z; z.dx = 0.25; z.dy = 0.3;` → `CHECK_NEAR(effectiveSamplingStepMm(z), 0.3, 1e-12)`。

`tests/sim/test_nc_milling_demo.cpp` 第 1 个正常运行用例（`smallJob`，blank 100×60×20、Φ6 刀具、`dexelStep=2.0`、`adaptGridToSmallTool` 默认 true）追加：
- `CHECK_NEAR(r.effectiveDexelStep, 0.6, 1e-12);`（`clamp(minToolD/10, 0.05, 2.0)` 且 `nx*ny ≤ 250000` 成立）。
- 最终网格简化（runtime 兼容 CGAL OFF）：`MeshSimplifyParams p; p.dexelStepMm = r.effectiveDexelStep; auto s = simplifyMeshForExport(r.finalMesh, p);` → 若 `#ifdef CAMX_HAS_CGAL` 则 `CHECK(s.report.ok); CHECK(s.report.closed && s.report.manifold && s.report.outward); CHECK(s.report.simplifiedTriangles < s.report.inputTriangles); CHECK(s.report.maxDeviationOutToInMm <= 0.012 + 1e-5); CHECK(s.report.maxDeviationInToOutMm <= 0.012 + 1e-5);`（`clamp(0.02*0.6,0.001,0.02)=0.012`）；`#else` 则 `CHECK(!s.report.ok); CHECK(s.report.error=="CGAL 未启用（CAMX_WITH_CGAL=OFF）");`。需要给 `test_sim_nc_milling_demo` 在 `CAMX_CGAL_ENABLED` 时加 `CAMX_HAS_CGAL=1` 编译定义（tests/sim/CMakeLists.txt 与 test_sim_mesh_simplify 同样处理）。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_nc_milling_demo test_sim_mesh_simplify`
Expected: 编译失败（`export_mesh_capture.h`/`effectiveSamplingStepMm`/`effectiveDexelStep` 不存在）。

- [ ] **Step 3: 实现**

`export_mesh_capture.cpp`：
- `mergeExportChunks` 与 `SimulationController.cpp`/`nc_milling_demo.cpp` 现有 `mergeChunkList`/`mergeVisible` 同逻辑：按 `visible` 的 `std::map` 顺序遍历非空且 `indices.size()%3==0` 的 Chunk，记录 base 偏移追加顶点（`Vec3{v.px,v.py,v.pz}`）与三角形索引。
- `effectiveSamplingStepMm(TriDexelModel)`：取 `xGrid/yGrid/zGrid` 的 `du/dv` 中正值最大值（无正值返回 0）；`effectiveSamplingStepMm(ZMapModel)`：`std::max(dx, dy)`。
- `nc_milling_demo.h` 加字段；`nc_milling_demo.cpp` 在自适应块后赋值。

- [ ] **Step 4: 运行确认通过**

Run: `cmake --build build --config Release --target test_sim_nc_milling_demo test_sim_mesh_simplify`；`ctest --test-dir build -C Release -R "sim.(mesh_simplify|nc_milling_demo)" --output-on-failure`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Export/export_mesh_capture.h src/Sim/Export/export_mesh_capture.cpp src/Sim/CMakeLists.txt src/Sim/Demo/nc_milling_demo.h src/Sim/Demo/nc_milling_demo.cpp tests/sim/CMakeLists.txt tests/sim/test_mesh_simplify.cpp tests/sim/test_nc_milling_demo.cpp
git commit -m "feat(sim): export mesh capture helpers and NC effective dexel step"
```

---

### Task 6: SimulationController 集成（快照、后台简化、导出接口）

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`

**Interfaces:**
- Consumes: `simplifyMeshForExport`、`writeBinaryStl`（`Sim/Export/mesh_simplify.h`）、`mergeExportChunks`、`effectiveSamplingStepMm`（`Sim/Export/export_mesh_capture.h`）。
- Produces（QML Task 7 依赖）：
```cpp
Q_PROPERTY(bool exportBusy READ exportBusy NOTIFY exportBusyChanged)
Q_PROPERTY(bool exportReady READ exportReady NOTIFY exportReadyChanged)
Q_PROPERTY(QString exportStatus READ exportStatus NOTIFY exportStatusChanged)
Q_PROPERTY(qreal exportToleranceMm READ exportToleranceMm WRITE setExportToleranceMm NOTIFY exportToleranceMmChanged)
bool exportBusy() const; bool exportReady() const; QString exportStatus() const;
qreal exportToleranceMm() const; void setExportToleranceMm(qreal mm);
Q_INVOKABLE void exportStockStl(const QUrl& url);
signals: void exportBusyChanged(); void exportReadyChanged(); void exportStatusChanged();
         void exportToleranceMmChanged();
```
- 私有成员（名字固定，避免 getter/成员重名）：
  - `bool m_exportJobRunning = false;`
  - `bool m_exportResultReady = false;`
  - `QString m_exportStatus;`
  - `double m_exportToleranceMm = 0.0;`
  - `QString m_pendingExportPath;`
  - `std::shared_ptr<const camx::sim::TriMesh> m_simplifiedMesh;`
  - `camx::sim::MeshSimplifyReport m_simplifyReport;`
  - `std::thread m_exportThread;`
  - `std::atomic<bool> m_exportCancel{false};`

- [ ] **Step 1: 改造 worker 收尾捕获（10 个非暂停成功出口）**

在 `SimulationController.cpp`（worker 线程）：
- 非 NC 场景（`runWorkerS` 两个成功出口、`runWorkerTriDexelDemo` 成功出口、`runWorker3Axis/BallHole/FlatCircle/SquareRing/TriangleRing/Combined` 的 ZMap 成功出口）：在原有 `postFinished(generation, true, <summary>, false)` **之前**插入：
  ```cpp
  postExportMesh(generation,
                 std::make_shared<const camx::sim::TriMesh>(mergeExportChunks(visible)),
                 effectiveSamplingStepMm(model));
  ```
  `model` 为当前作用域内的 `TriDexelModel`（S / TriDexelDemo）或 `ZMapModel`（其余 ZMap 分支，均为 `&model = demo.stock`）。暂停出口（`paused=true`）与失败出口保持不变。
- NC（`runWorkerNcMilling`）：`job.retainFinalMesh = true;`；成功分支把 `const NcMillingSummary r` 改为非 const `NcMillingSummary r`，在 `postFinished(... summary ...)` 之前插入：
  ```cpp
  postExportMesh(generation,
                 std::make_shared<const camx::sim::TriMesh>(std::move(r.finalMesh)),
                 r.effectiveDexelStep > 0.0 ? r.effectiveDexelStep : dexelStep);
  ```
- 新增私有方法 `void postExportMesh(std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> soup, double effectiveDexelStepMm);`（worker 线程调用）：若 `!soup || soup->triangles.empty()` 直接 return（GUI 端将保持无结果）；否则 `QMetaObject::invokeMethod(this, [this, generation, soup = std::move(soup), effectiveDexelStepMm] { if (generation != m_generation.load()) return; startExportJob(generation, soup, effectiveDexelStepMm); }, Qt::QueuedConnection);`

- [ ] **Step 2: 实现 GUI 线程状态机与导出接口**

- `startExportJob(gen, soup, effectiveStep)`（仅 GUI 线程）：
  1. `cancelExportJob(); clearExportResult();`
  2. 记录 `m_exportJobRunning = true; m_exportStatus = "正在简化网格…"; emit exportBusyChanged(); emit exportStatusChanged();`
  3. 参数：`MeshSimplifyParams p; p.dexelStepMm = effectiveStep; p.toleranceMm = m_exportToleranceMm;`
  4. `m_exportCancel.store(false); m_exportThread = std::thread([this, gen, soup, p]() { auto res = camx::sim::simplifyMeshForExport(*soup, p, &m_exportCancel); QMetaObject::invokeMethod(this, [this, gen, res = std::move(res)]() mutable { onSimplifyFinished(gen, std::move(res)); }, Qt::QueuedConnection); });`
- `onSimplifyFinished(gen, result)`（仅 GUI 线程；queued）：
  1. `if (m_exportThread.joinable()) m_exportThread.join();`（worker 已投递完消息并返回；join 很快）；`if (gen != m_generation.load()) return;`（仍设置 join 完成）
  2. `m_exportJobRunning = false; emit exportBusyChanged();`
  3. 失败：`m_exportResultReady=false; m_exportStatus = "导出失败：" + QString::fromStdString(result.report.error.empty() ? "未知错误" : result.report.error); m_pendingExportPath.clear(); emit exportReadyChanged(); emit exportStatusChanged();`
  4. 成功：保存 `m_simplifiedMesh = std::make_shared<const TriMesh>(std::move(result.mesh)); m_simplifyReport = result.report; m_exportResultReady = true; emit exportReadyChanged();`
     - 若有 `m_pendingExportPath`：取 `QString path = std::exchange(m_pendingExportPath, QString()); writeExportFile(path);`（`writeExportFile` 内部用 `MeshSimplifyReport` 设置 `"已导出：<文件名>（N→M 三角形，最大偏差 x mm）"` 或 `"导出失败：<原因>"` 并 emit）。
     - 否则 `m_exportStatus = QStringLiteral("网格简化完成：%1→%2 三角形，最大偏差 %3 mm").arg(before).arg(after).arg(maxDev, 0, 'f', 4); emit exportStatusChanged();`（前缀不是"已导出"/"导出失败"，不触发 QML 气泡）。
- `cancelExportJob()`（GUI 线程）：`m_exportCancel.store(true); if (m_exportThread.joinable()) m_exportThread.join(); m_exportCancel.store(false);`
- `void clearExportResult()`（无参数）：`m_simplifiedMesh.reset(); m_exportResultReady=false; m_exportJobRunning=false; m_pendingExportPath.clear(); m_exportStatus.clear(); emit exportReadyChanged(); emit exportBusyChanged(); emit exportStatusChanged();`（保持 `m_exportToleranceMm` 不变）。
- `exportStockStl(const QUrl& url)`（GUI 线程）：
  - 本地路径：`const QString local = url.isLocalFile() ? url.toLocalFile() : url.toString();` 为空 → `m_exportStatus="导出失败：无法获取本地文件路径"; emit exportStatusChanged(); return;`
  - 若 `m_exportJobRunning`：`m_pendingExportPath = local; m_exportStatus = "正在简化网格…"; emit exportStatusChanged(); return;`
  - 若 `!m_exportResultReady || !m_simplifiedMesh`：`m_exportStatus="导出失败：当前没有可导出的仿真结果"; emit exportStatusChanged(); return;`
  - 否则 `writeExportFile(local);`
- `writeExportFile(const QString& path)`：`std::string err; const bool ok = writeBinaryStl(QFile::encodeName(path).toStdString(), *m_simplifiedMesh, &err);` 成功设置 `"已导出：%1（%2→%3 三角形，最大偏差 %4 mm）"`（文件名 `QFileInfo(path).fileName()`，三角形 `m_simplifyReport.inputTriangles`→`simplifiedTriangles`，偏差 `max(maxDeviationOutToInMm,maxDeviationInToOutMm)`，保留 4 位小数），失败设置 `"导出失败：" + QString::fromStdString(err)`；emit `exportStatusChanged()`。
- 生命周期：`startScenario` 开头（`if (m_running) return;` 之后）与 `reset()` 开头调用 `cancelExportJob(); clearExportResult();`；`~SimulationController()` 在 join `m_thread` 前后也要 `m_exportCancel.store(true); if (m_exportThread.joinable()) m_exportThread.join();`。`setExportToleranceMm` 只更新值并 emit `exportToleranceMmChanged()`（spec §9.3：只影响之后启动的简化任务）。`postExportMesh` 在 worker 退出后可能排队到 GUI；若此时 `reset()` 已自增 generation，lambda 的 generation 检查丢弃它。

- [ ] **Step 3: 编译验证**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功（无新警告/错误）。
`ctest --test-dir build -C Release -R "sim.(mesh_simplify|nc_milling_demo)" --output-on-failure` 保持 PASS。

- [ ] **Step 4: Commit**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp
git commit -m "feat(gui): capture final simulation mesh and simplify for STL export"
```

---

### Task 7: QML 导出入口 + 手动验证

**Files:**
- Modify: `src/Gui/qml/Ribbon.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `SimulationController::exportStockStl(QUrl)`、`exportStatus`/`exportStatusChanged`（Task 6）。
- Produces: 用户可点击「仿真 → 导出 → 导出毛坯 STL…」选择路径导出。

- [ ] **Step 1: 修改 Ribbon**

- `props/tabs` 的「仿真」标签 `groups` 增加一组：`{ name: "导出", actions: ["导出毛坯 STL…"] }`（放在「控制」组之后即可）。
- `iconForAction` 增加 `case "导出毛坯 STL…": return "export"`。
- `triggerAction` 增加分支：
  ```qml
  } else if (text === "导出毛坯 STL…") {
      if (ribbon.target && ribbon.target.exportStockStl)
          ribbon.target.exportStockStl()
  ```

- [ ] **Step 2: 修改 CamxWindow**

- 顶部增加 `import QtQuick.Dialogs`。
- 增加函数（放在 `resetSimulation()` 附近）：
  ```qml
  function exportStockStl() {
      stockStlDialog.open()
  }
  ```
- 增加 `FileDialog`（放在 `SimulationController` 附近，与 `NcSimulationDialog` 同层）：
  ```qml
  FileDialog {
      id: stockStlDialog
      title: "导出毛坯 STL"
      fileMode: FileDialog.SaveFile
      nameFilters: ["STL 文件 (*.stl)"]
      onAccepted: {
          var p = selectedFile.toString()
          if (!/\.stl$/i.test(p))
              p += ".stl"
          simulation.exportStockStl(p)
      }
  }
  ```
- 在 `SimulationController { id: simulation ... }` 后的 `Connections` 区域增加第二个 `Connections`（不合并现有 simulationCompleted 那个也可）：
  ```qml
  Connections {
      target: simulation
      function onExportStatusChanged() {
          var s = simulation.exportStatus
          if (s.indexOf("导出失败：") === 0)
              toastLayer.push("error", "导出失败", s.replace("导出失败：", ""))
          else if (s.indexOf("已导出：") === 0)
              toastLayer.push("success", "导出成功", s.replace("已导出：", ""))
      }
  }
  ```

- [ ] **Step 3: 构建并手动验证**

Run: `cmake --build build --config Release --target CAMX`；用 `run_release.bat` 或 `build\run_camx.bat` 启动。
手动检查清单：
1. 触发「平底刀铣圆」完成 → 观察日志/状态出现简化完成（`exportReady` 变 true）；点击「仿真 → 导出 → 导出毛坯 STL…」保存到临时目录 → 出现"导出成功"气泡；用文本/二进制查看：80 字节头非 `solid`，三角形数与报告一致；再在 CAMX 中「导入模型」或任意 STL 阅读器打开确认水密无破面。
2. 仿真进行中（或刚点重置）直接点导出 → 出现"导出失败：当前没有可导出的仿真结果"（不产生文件）。
3. 仿真完成后立刻点导出再等简化完成（若简化仍在进行）：导出应等简化完成后自动写文件并弹成功气泡；不得写出旧结果。
4. `NC 文件仿真…` 完成后导出 → 成功且不发散（NC 路径用 `retainFinalMesh` + 有效步长）。
5. 若出现旧 generation 结果写入现象：检查 `onSimplifyFinished` 的 generation 检查与 `startScenario`/`reset` 的 `cancelExportJob()`。

- [ ] **Step 4: 全量回归**

Run:
```bash
cmake --build build --config Release --target CAMX
ctest --test-dir build -C Release --output-on-failure
```
Expected: 全部测试 PASS（既有测试零回归）。
再验证 CGAL OFF 构建（Task 2 Step 5 的 `build-nocgal`）：重新构建 `test_sim_mesh_simplify test_sim_nc_milling_demo CAMX` 并运行对应 ctest，全部 PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): add stock STL export action and status toast"
```
