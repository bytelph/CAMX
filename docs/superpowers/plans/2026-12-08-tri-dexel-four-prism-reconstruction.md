# Tri-Dexel 四棱柱法表面重建 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按文档 v2.0 用「四棱柱 + 自适应子单元 + 材料场分类 + 跨方向闭合」替换现有 cap+stitch 表面重建，所有验收夹具开放边 = 0、非流形边 = 0。

**Architecture:** 单方向 `PrismBuilder` 从 Dexel 深度事件和 4-bit 占用掩码构造四棱柱/子单元；`PrismBoolean` 分类并裁剪候选面；`DirectionalSurfaceBuilder` 三角化并做整 quad 可靠性筛选。三方向在 `TriDexelSurfaceMerger` 中按材料场分类、近共面归属裁剪，再由 `SurfaceClosure` 做三角形求交拆分/T 型接点/顶点焊接。`DexelSurfaceReconstructor` 只保留公共门面，Chunk/GUI 接口不变。

**Tech Stack:** C++17、MSVC 2022、CMake（现有 `build/` 为 Visual Studio 17 2022 x64，Release）、无 Qt/OCCT/第三方依赖。

**Spec:** `docs/superpowers/specs/2026-12-08-tri-dexel-four-prism-reconstruction-design.md`

## Global Constraints

- `src/Sim` 保持 Qt-free / OCCT-free / 无第三方依赖，可在 Worker 线程编译测试。
- Include 约定：`#include "Sim/..."`（`src/` 为根）。
- 所有几何计算使用 `double`；点/法向使用 `Vec3`，2D 使用 `Vec2`。
- 不新增扇形/中心点补面；闭合只允许拆分已有面、在已有边上插入顶点、焊接重合顶点。
- 不引入 Marching Cubes / 全局平滑 / 体素化主路径；自适应子单元只用于四角不全的局部。
- 代码注释必须把论文原理（文档 §2/§4/§5）与本设计工程扩展（自适应子单元、材料场、
  求交闭合）分开标注。
- 四棱柱侧壁按文档筛选；`FaceKind::SubCellBoundary` 例外，由材料场/归属裁剪决定。
- 所有验收夹具：开放边 = 0、非流形边 = 0（含五轴 S 件、Chunk 合并）。
- 公共入口保持不变：`DexelSurfaceReconstructor::reconstruct(...)`、`reconstructAxis(...)`、`ChunkMeshBuilder::build(...)`。
- Windows 构建命令固定使用 `build/`、`Release`；每个任务先重新配置 CMake 再构建目标。
- 提交信息结尾：`Co-Authored-By: Claude Code <noreply@anthropic.com>`。
- 若 Phase E 无法达到 0 开放边，停止并向用户报告，不降低阈值、不补面。

## Review Focus

1. **对角双占用鞍点 cell**（掩码 `0101`/`1010`）：必须按显式 Connected/Separated 规则生成不自交的占用多边形；测试在 Task 2。
2. **45° 竖壁**：X/Y 两方向 cap 都通过 `|n·d|` 阈值，必须由近共面归属裁剪只保留一层；测试在 Task 9。
3. **相邻 Chunk 重建**：边界顶点必须由全局网格坐标导出，合并后开放边 = 0；测试在 Task 11/12。
4. **近共面/相切三角形**：闭合拆分不得震荡、不得产生非流形边；测试在 Task 7/8。
5. **退化输入**：`uCount < 2`、空网格、单条射线、全空气模型不得崩溃，必须返回警告；测试在 Task 10。

---

## File Structure

新增（`src/Sim/Surface/`）：

| 文件 | 责任 |
|---|---|
| `surface_reconstruction_types.h` | `SurfaceReconstructionConfig`、`ReconstructionStats`、`ReconstructionResult` |
| `prism_types.h` | `PrismCell`、`SubCellLayer`、`ExposedFace`、`FaceKind`、`PrismBuildResult`、`PrismBooleanResult` |
| `prism_builder.h/.cpp` | 深度事件、占用掩码、四棱柱/子单元构造 |
| `prism_boolean.h/.cpp` | 候选面 Internal/External/Partial 分类与裁剪 |
| `gray_region_extractor.h/.cpp` | 外露边界顶点/多边形/来源 |
| `prism_face_extractor.h/.cpp` | 外露面 → `MetaTriangle` |
| `triangle_builder.h/.cpp` | 四边形/多边形三角化、法向定向 |
| `polygon_triangulation.h/.cpp` | 2D 耳切 |
| `directional_surface_builder.h/.cpp` | 单方向编排 + 整 quad 可靠性筛选 |
| `material_field_classifier.h/.cpp` | 只读 Tri-Dexel 材料场分类 |
| `tri_tri_intersector.h/.cpp` | 三角形交线段、按点拆分 |
| `surface_closure.h/.cpp` | 求交拆分、T 型接点、焊接、开放环审计 |
| `tri_dexel_surface_merger.h/.cpp` | 材料场分类、归属裁剪、闭合、校验 |

修改：

- `src/Sim/Surface/dexel_surface_reconstructor.h/.cpp`：改为门面；删除旧 stitch 代码。
- `src/Sim/Surface/prism_overlap_resolver.h/.cpp`：新增近共面优先级裁剪函数，保留旧函数。
- `src/Sim/CMakeLists.txt`：加入新源文件。
- `tests/sim/CMakeLists.txt`：加入新测试目标/注册；改写旧切削测试注册。

测试新增：

- `tests/sim/analytic_models.h`（解析 Dexel 夹具，供多个测试复用）
- `tests/sim/test_prism_builder.cpp`
- `tests/sim/test_sub_cell_builder.cpp`
- `tests/sim/test_prism_boolean.cpp`
- `tests/sim/test_triangle_builder.cpp`
- `tests/sim/test_directional_surface.cpp`
- `tests/sim/test_material_field.cpp`
- `tests/sim/test_tri_tri_intersection.cpp`
- `tests/sim/test_surface_merger.cpp`
- `tests/sim/test_surface_closure.cpp`

改写：

- `tests/sim/test_surface_reconstruction.cpp`（解析几何全量）
- `tests/sim/test_rim_closure.cpp` → 内容改为严格切削质量测试（文件名保留，避免 CMake 大改）

---

### Task 0: 备份旧 stitch 工作与捕获基线

**Files:**
- Create: `build/legacy-rim-closure/`（build 已被 git 忽略）

**Interfaces:**
- Consumes: 无
- Produces: 备份目录，后续 Task 11 删除旧代码前可回溯

- [ ] **Step 1: 创建备份目录并保存已跟踪/未跟踪改动**

```bash
mkdir -p build/legacy-rim-closure
git diff > build/legacy-rim-closure/tracked.diff
cp src/Sim/Surface/dexel_surface_reconstructor.cpp build/legacy-rim-closure/
cp src/Sim/Surface/dexel_surface_reconstructor.h build/legacy-rim-closure/
cp tests/sim/test_rim_closure.cpp build/legacy-rim-closure/
cp tests/sim/CMakeLists.txt build/legacy-rim-closure/tests_CMakeLists.txt
```

- [ ] **Step 2: 记录旧实现基线输出**

```bash
./build/tests/sim/Release/test_sim_rim_closure.exe > build/legacy-rim-closure/baseline.txt 2>&1
./build/tests/sim/Release/test_sim_surface_reconstruction.exe >> build/legacy-rim-closure/baseline.txt 2>&1
```

Expected: `baseline.txt` 包含 `3-axis 1.0mm: ... open=9 ...`、`5-axis S ... open=504 ...`、`272 checks, 0 failures`。

- [ ] **Step 3: 验证备份非空**

```bash
wc -l build/legacy-rim-closure/tracked.diff build/legacy-rim-closure/baseline.txt
```

Expected: 两个文件都 > 0 行。不提交（build 被忽略）。

---

### Task 1: 测试夹具头 + 类型 + 四棱柱构造（四角完整路径）

**Files:**
- Create: `tests/sim/analytic_models.h`
- Modify: `tests/sim/test_surface_reconstruction.cpp`（改为包含头文件，行为不变）
- Create: `src/Sim/Surface/surface_reconstruction_types.h`
- Create: `src/Sim/Surface/prism_types.h`
- Create: `src/Sim/Surface/prism_builder.h`
- Create: `src/Sim/Surface/prism_builder.cpp`
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.h`（把 config/result 移到 types 头，保留旧字段）
- Create: `tests/sim/test_prism_builder.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `DexelGrid`、`TriDexelModel`、`Vec3`、`Vec2`、`Aabb`
- Produces:
  - `SurfaceReconstructionConfig`（字段见下）
  - `PrismBuildResult buildPrisms(const DexelGrid&, DexelAxis, const SurfaceReconstructionConfig&, const Aabb* roi)`
  - `PrismCell { Vec3 bottom[4]; Vec3 top[4]; DexelAxis axis; int cellU, cellV, layer; Aabb bounds; }`

`surface_reconstruction_types.h`（把现有 `SurfaceReconstructionConfig`/`ReconstructionResult`
从 `dexel_surface_reconstructor.h` 移到这里；旧 stitch 字段临时保留到 Task 11，保证旧实现
仍可编译）：

```cpp
struct SurfaceReconstructionConfig {
    double intervalMatchEpsilon = 1e-9;
    SubCellSaddleMode subCellSaddleMode = SubCellSaddleMode::Connected;
    bool materialFieldClassify = true;
    double materialSampleEpsilonCells = 0.02;
    bool crossAxisOwnershipClip = true;
    double duplicateNormalAngleDeg = 20.0;
    double duplicatePlaneDistanceCells = 0.5;
    bool closeCrossAxisSeams = true;
    double crossAxisWeldToleranceCells = 0.15;
    int closureIterations = 3;
    // 旧 stitch 字段：临时保留，Task 11 删除
    double matchSlopeTolerance = 2.0;
    bool stitchRimCracks = true;
    double rimStitchMaxGapCells = 1.5;
    double lateralSlantDropCells = 0.5;
    bool fillSmallHoles = true;
};
struct ReconstructionStats {
    std::size_t prisms = 0;
    std::size_t subCellLayers = 0;
    std::size_t saddleAmbiguous = 0;
    std::size_t internalFaces = 0;
    std::size_t spuriousFaces = 0;
    std::size_t droppedUnreliable = 0;
    std::size_t ownershipClipped = 0;
    std::size_t closureSplits = 0;
    std::size_t closureWelds = 0;
};
struct ReconstructionResult {
    SurfaceMesh mesh;
    std::vector<std::string> warnings;
    MeshValidationReport validation;
    ReconstructionStats stats;
};
```

`surface_reconstruction_types.h` 需 `#include "Sim/Surface/prism_types.h"`（拿
`SubCellSaddleMode`）和 `#include "Sim/Surface/surface_mesh.h"`（拿 `MeshValidationReport`）。
`prism_types.h` 只依赖 `Sim/Common/*`，不得反向包含 types 头。
`dexel_surface_reconstructor.h` 改为 `#include "Sim/Surface/surface_reconstruction_types.h"` 并删除
本地的 config/result 定义；类声明保持不变。

`prism_types.h` 还需 `enum class FaceKind { PrismCap, PrismSide, SubCellCap, SubCellBoundary }`、`enum class SubCellSaddleMode { Connected, Separated }`、`SubCellLayer`、`ExposedFace`、`PrismBuildResult`、`PrismBooleanResult`（字段见 Spec §6.2/§7）。

- [ ] **Step 1: 提取解析夹具头**

把 `test_surface_reconstruction.cpp` 匿名命名空间中的 `linspace/buildGrid/makeModel/makeCube/makeSphere/makeCylinder/makeTwoSlabs` 原样移到 `tests/sim/analytic_models.h`，放进 `namespace camx::testfixture`。`test_surface_reconstruction.cpp` 改为 `#include "analytic_models.h"` 并删除重复定义。

- [ ] **Step 2: 运行旧测试确认夹具重构无回归**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_surface_reconstruction
ctest --test-dir build -C Release -R sim.surface_reconstruction --output-on-failure
```

Expected: `272 checks, 0 failures`（与基线一致）。

- [ ] **Step 3: 写失败测试**

`tests/sim/test_prism_builder.cpp`：

```cpp
#include "Sim/Common/dexel_axis.h"
#include "Sim/Surface/prism_builder.h"
#include "Sim/Surface/surface_reconstruction_types.h"
#include "analytic_models.h"
#include "test_runner.h"

int main() {
    using namespace camx::sim;
    // 2x2 射线、一个 cell，四角 [0,1] → 1 个四棱柱
    DexelGrid g = camx::testfixture::buildGrid(
        {0.0, 1.0}, {0.0, 1.0},
        [](double, double) { return DexelIntervals{{0.0, 1.0}}; });
    const PrismBuildResult r = buildPrisms(g, DexelAxis::Z, SurfaceReconstructionConfig{}, nullptr);
    CHECK(r.prisms.size() == 1);
    CHECK(r.subCells.empty());
    CHECK_NEAR(r.prisms[0].bottom[0].z, 0.0, 1e-12);
    CHECK_NEAR(r.prisms[0].top[3].z, 1.0, 1e-12);
    CHECK_NEAR(r.prisms[0].bounds.min.z, 0.0, 1e-12);
    CHECK_NEAR(r.prisms[0].bounds.max.z, 1.0, 1e-12);

    // 两层：同一 cell 两个深度区间 → 2 个棱柱，layer 0/1
    DexelGrid two = camx::testfixture::buildGrid(
        {0.0, 1.0}, {0.0, 1.0},
        [](double, double) { return DexelIntervals{{0.0, 1.0}, {2.0, 3.0}}; });
    const PrismBuildResult r2 = buildPrisms(two, DexelAxis::Z, SurfaceReconstructionConfig{}, nullptr);
    CHECK(r2.prisms.size() == 2);
    CHECK(r2.subCells.empty());
    CHECK(r2.prisms[0].layer == 0);
    CHECK(r2.prisms[1].layer == 1);

    // X 轴投影：u=Y, v=Z, depth=X
    DexelGrid gx = camx::testfixture::buildGrid(
        {10.0, 11.0}, {20.0, 21.0},
        [](double, double) { return DexelIntervals{{5.0, 6.0}}; });
    const PrismBuildResult rx = buildPrisms(gx, DexelAxis::X, SurfaceReconstructionConfig{}, nullptr);
    CHECK(rx.prisms.size() == 1);
    CHECK_NEAR(rx.prisms[0].bottom[0].x, 5.0, 1e-12);
    CHECK_NEAR(rx.prisms[0].bottom[0].y, 10.0, 1e-12);
    CHECK_NEAR(rx.prisms[0].bottom[0].z, 20.0, 1e-12);

    return camx::test::reportAndExit();
}
```

- [ ] **Step 4: 注册 CMake 并确认失败**

在 `src/Sim/CMakeLists.txt` 的 `add_library(camx_sim STATIC` 列表加入 Task 1 三个新头/源；在 `tests/sim/CMakeLists.txt` 增加：

```cmake
add_executable(test_sim_prism_builder test_prism_builder.cpp)
target_link_libraries(test_sim_prism_builder PRIVATE camx_sim)
```

并在 MSVC 循环与 `add_test(NAME sim.prism_builder COMMAND test_sim_prism_builder)` 中加入该目标。

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_prism_builder
```

Expected: 编译失败（`prism_builder.h`/`buildPrisms` 未定义）。

- [ ] **Step 5: 实现深度事件 + 1111 四棱柱路径**

`prism_builder.cpp` 对每个 cell：

1. 收集四角全部区间端点，按 `intervalMergeEpsilon` 排序去重为事件；
2. 相邻事件中间取中点，判断四角是否被某区间覆盖；
3. 掩码 `1111`：为每个角找到覆盖该 slab 的区间，用 `begin/end` 生成 `PrismCell`；`top`/`bottom` 世界坐标用 `axisProjection` 反投影；
4. 掩码 `0000`：跳过；
5. 其它掩码：本任务暂跳过并计入 `warnings`（Task 2 实现）；
6. `roi != nullptr` 时，若 cell 的世界 AABB 与 `roi` 不相交则跳过（AABB 用四角区间 min/max 深度）。

- [ ] **Step 6: 运行测试**

```bash
cmake --build build --config Release --target test_sim_prism_builder
ctest --test-dir build -C Release -R sim.prism_builder --output-on-failure
```

Expected: PASS。

- [ ] **Step 7: 提交**

```bash
git add tests/sim/analytic_models.h tests/sim/test_surface_reconstruction.cpp \
        src/Sim/Surface/surface_reconstruction_types.h src/Sim/Surface/prism_types.h \
        src/Sim/Surface/prism_builder.h src/Sim/Surface/prism_builder.cpp \
        tests/sim/test_prism_builder.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add prism builder and analytic test fixtures" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 2: 自适应子单元（占用多边形）

**Files:**
- Modify: `src/Sim/Surface/prism_builder.cpp`
- Create: `tests/sim/test_sub_cell_builder.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `buildPrisms`、`PrismBuildResult`
- Produces: `PrismBuildResult::subCells`（`SubCellLayer`），`saddleAmbiguous` 计数

- [ ] **Step 1: 写失败测试**

`tests/sim/test_sub_cell_builder.cpp`：用 2x2 射线构造每个掩码（占用角 `[0,1]`，空气角空区间），调用 `buildPrisms`，断言：

```cpp
CHECK(r.prisms.empty());
CHECK(r.subCells.size() == 1);
CHECK_NEAR(polygonArea(r.subCells[0]), expectedArea, 1e-12);
```

期望面积（cell 面积 = 1）：

| 掩码 | 占用角 | Connected 面积 | Separated 面积 |
|---|---|---|---|
| 0001 | 0 | 1/8 | 1/8 |
| 0011 | 0,1 | 1/2 | 1/2 |
| 0111 | 0,1,2 | 7/8 | 7/8 |
| 0101 | 0,3 | 3/4 | 1/4（两个 1/8） |
| 1010 | 1,2 | 3/4 | 1/4（两个 1/8） |

同时断言：
- `saddleAmbiguous == 1` 仅对 `0101/1010` 的 Connected 模式；
- 占用角顶点的 `topDepth/bottomDepth` 等于该角区间端点；
- 相邻占用角边中点深度 = 两端平均；
- 占用/空气过渡边中点深度 = 占用角深度（不向空气插值）。

- [ ] **Step 2: 注册 CMake 并确认失败**

加入 `test_sim_sub_cell_builder` 目标、MSVC `/utf-8`、`add_test`。运行：

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_sub_cell_builder
```

Expected: 编译失败或测试失败（`subCells` 为空）。

- [ ] **Step 3: 实现 16 种占用多边形**

在 `prism_builder.cpp` 为掩码 `0001..1110` 实现查表式多边形：

- 单角：角点 + 两条相邻边中点（三角形）；
- 相邻双角：两角点 + 两条对边中点（半格矩形）；
- 三角：正方形去空气角小三角形（5 顶点）；
- 对角双角：`Connected` 生成 6 顶点对角带（面积 3/4），`Separated` 生成两个三角形（各 1/8）；`Connected` 记录 `saddleAmbiguous`；
- 顶点深度按 Spec §6.2.2 规则；
- 每个 slab 生成一个 `SubCellLayer`，`layer` 按该 cell 的 slab 序号递增；
- 掩码 `1111` 继续走四棱柱路径，`0000` 跳过。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_sub_cell_builder
ctest --test-dir build -C Release -R sim.sub_cell_builder --output-on-failure
```

Expected: PASS，全部掩码面积/深度正确。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/prism_builder.cpp tests/sim/test_sub_cell_builder.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add adaptive sub-cell occupancy polygons" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 3: 候选面分类与裁剪（PrismBoolean）

**Files:**
- Create: `src/Sim/Surface/prism_boolean.h`
- Create: `src/Sim/Surface/prism_boolean.cpp`
- Create: `tests/sim/test_prism_boolean.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `PrismBuildResult`、`DexelGrid`
- Produces:
  - `PrismBooleanResult classifyPrismFaces(const PrismBuildResult&, const DexelGrid&, DexelAxis, double epsilon)`
  - `PrismBooleanResult { std::vector<ExposedFace> faces; size_t internalSides; exposedSides; localWalls; }`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_prism_boolean.cpp`：

1. **外露侧壁**：3x3 射线（2x2 cell），cell(0,0) 全材料 `[0,1]`，cell(1,0) 空；`Z` 轴。断言至少一个 `ExposedFace` 的 `kind == PrismSide`，其 4 个顶点在 `u = uMax` 平面上，法向朝 `+u`。
2. **内部侧壁**：两 cell 都全材料；断言 `internalSides >= 1` 且没有该平面的 `PrismSide` 面。
3. **部分深度**：cell A `[0,1]`，cell B `[0,0.5]`；断言暴露侧壁深度为 `[0.5,1]`（顶点深度 min ≈ 0.5，max ≈ 1）。
4. **子单元局部壁**：2x2 射线，三角占用（掩码 `0111`）；断言 `localWalls == 2`，法向朝空气角。
5. **网格外边界**：单 cell 全材料；断言没有 `PrismSide` 面（外边界侧壁不生成）。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_prism_boolean
```

Expected: 编译失败（`classifyPrismFaces` 未定义）。

- [ ] **Step 3: 实现分类**

1. 四棱柱：顶/底 cap 直接输出（`PrismCap`）；对每个 cell 边，按规则网格邻接直接取两侧 cell（O(1)，不做全局面配对），取 slab 覆盖区间按并集事件切分，仅一侧覆盖 → 输出 `PrismSide` 四边形；两侧都覆盖 → `internalSides++`；网格边界 → 不生成。
2. 子单元：顶/底占用多边形 cap 输出（`SubCellCap`）；占用多边形中位于 cell 内部的过渡边 → `SubCellBoundary` 竖直壁，`localWalls++`。
3. 子单元与 cell 边邻接面：计算 A/B 占用多边形在共享边上的 1D 覆盖区间，用区间差输出仅一侧占用的子四边形。
4. 所有 `ExposedFace` 记录 `axis/cellU/cellV/layer/bounds`，法向由材料侧朝向空气侧显式确定。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_prism_boolean
ctest --test-dir build -C Release -R sim.prism_boolean --output-on-failure
```

Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/prism_boolean.h src/Sim/Surface/prism_boolean.cpp \
        tests/sim/test_prism_boolean.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): classify and clip prism/sub-cell candidate faces" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 4: 三角形构造与 2D 耳切

**Files:**
- Create: `src/Sim/Surface/polygon_triangulation.h`
- Create: `src/Sim/Surface/polygon_triangulation.cpp`
- Create: `src/Sim/Surface/triangle_builder.h`
- Create: `src/Sim/Surface/triangle_builder.cpp`
- Create: `tests/sim/test_triangle_builder.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `Vec2`、`Vec3`、`PrismTriangle`（已有 `prism_overlap_resolver.h`）
- Produces:
  - `bool earClip2D(const std::vector<Vec2>& polygon, double areaEps, std::vector<std::array<int,3>>& out)`
  - `std::vector<PrismTriangle> triangulateQuad(const std::array<Vec3,4>&, const Vec3& desiredNormal)`
  - `bool triangulatePolygon(const std::vector<Vec3>&, const Vec3& desiredNormal, double areaEps, std::vector<PrismTriangle>& out)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_triangle_builder.cpp`：

1. 凸四边形 `(0,0,0),(1,0,0),(1,1,0),(0,1,0)`，`desiredNormal = +Z` → 2 个三角形，面积和 = 1，法向 +Z；传入 `-Z` → 绕向翻转、法向 -Z。
2. 凹五边形（L 形）→ `triangulatePolygon` 返回 true，三角形面积和 = 多边形面积，无退化。
3. 自交多边形 → 返回 false，`out` 为空。
4. 退化/重复顶点 → 不生成零面积三角形。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_triangle_builder
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

- `polygon_triangulation.cpp`：Newell 法向选投影平面、统一 CCW、耳切循环，失败返回 false（不猜测）。
- `triangle_builder.cpp`：四边形固定对角线 `(0,1,3)+(0,3,2)`；按 `desiredNormal` 调整绕向；多边形投影 + `earClip2D`，再把 2D 索引映射回 3D。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_triangle_builder
ctest --test-dir build -C Release -R sim.triangle_builder --output-on-failure
```

Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/polygon_triangulation.* src/Sim/Surface/triangle_builder.* \
        tests/sim/test_triangle_builder.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add polygon ear clipping and triangle builder" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 5: 外露面三角化、灰域与单方向重建

**Files:**
- Create: `src/Sim/Surface/prism_face_extractor.h`
- Create: `src/Sim/Surface/prism_face_extractor.cpp`
- Create: `src/Sim/Surface/gray_region_extractor.h`
- Create: `src/Sim/Surface/gray_region_extractor.cpp`
- Create: `src/Sim/Surface/directional_surface_builder.h`
- Create: `src/Sim/Surface/directional_surface_builder.cpp`
- Create: `tests/sim/test_directional_surface.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1–4
- Produces:
  - `struct MetaTriangle { PrismTriangle tri; Vec3 normal; FaceKind kind; DexelAxis axis; }`
  - `std::vector<MetaTriangle> extractFaceTriangles(const PrismBooleanResult&, double areaEps, std::size_t* degenerate)`
  - `GrayRegionResult { std::vector<Vec3> boundaryVertices; std::vector<ExposedFace> exposedPolygons; std::vector<std::uint32_t> sourceIds; }`
  - `GrayRegionResult extractGrayRegion(const PrismBooleanResult&, double weldEps)`
  - `struct DirectionalResult { SurfaceMesh mesh; std::vector<FaceKind> faceKinds; ReconstructionStats stats; std::vector<std::string> warnings; }`
  - `DirectionalResult buildDirectionalSurface(const DexelGrid&, DexelAxis, const SurfaceReconstructionConfig&, const GeometryTolerance&, const Aabb* roi)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_directional_surface.cpp`：

1. 立方体 `makeCube(0,1,2)` 的 Z 方向：`buildDirectionalSurface(m.zGrid, Z, ...)` → 4 个三角形（顶/底两个 quad），无侧壁；所有 `|n·z| == 1`；`stats.prisms == 1`。
2. X 方向：4 个三角形（x=0/x=1 两个竖壁 cap），`|n·x| == 1`。
3. 整 quad 筛选：构造一个 cell，四角顶深度 `{0,0,10,10}`（du=1），顶 cap 近垂直；断言 `stats.droppedUnreliable > 0` 且该 quad 的两个三角形都不在 mesh 中。
4. 灰域：立方体 Z 方向 `boundaryVertices` 去重后为 8 个（顶/底各四个角，按 1e-9 焊接）；无重复。
5. 子单元局部壁不被整 quad 阈值删除：三角占用 cell，`faceKinds` 包含 `SubCellBoundary`。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_directional_surface
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

- `prism_face_extractor.cpp`：对每个 `ExposedFace`：3 顶点直接输出；4 顶点 `triangulateQuad`；>4 顶点 `triangulatePolygon`；失败则计数并跳过（不猜测）。
- `gray_region_extractor.cpp`：收集所有面顶点，按 `weldEps` 量化去重；输出面与来源 id。
- `directional_surface_builder.cpp`：`buildPrisms → classifyPrismFaces → extractGrayRegion → extractFaceTriangles`；**三角化前**按整个 `ExposedFace` 计算 `|n·d|`，除 `SubCellBoundary` 外低于 `tol.faceReliabilityCosThreshold` 整体剔除；焊接顶点（`tol.vertexWeldEpsilon`）、去重、删除退化面、重算法向；填 `DirectionalResult` 与 stats；`roi` 透传给 `buildPrisms`。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_directional_surface
ctest --test-dir build -C Release -R sim.directional_surface --output-on-failure
```

Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/prism_face_extractor.* src/Sim/Surface/gray_region_extractor.* \
        src/Sim/Surface/directional_surface_builder.* \
        tests/sim/test_directional_surface.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): build directional surface from exposed prism faces" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 6: 材料场分类

**Files:**
- Create: `src/Sim/Surface/material_field_classifier.h`
- Create: `src/Sim/Surface/material_field_classifier.cpp`
- Create: `tests/sim/test_material_field.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TriDexelModel`
- Produces:
  - `bool isMaterialAt(const TriDexelModel&, const Vec3&, double tolerance)`
  - `enum class FaceClass { Internal, Boundary, Spurious }`
  - `FaceClass classifyFace(const TriDexelModel&, const Vec3& centroid, const Vec3& unitNormal, double sampleEps, double tolerance)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_material_field.cpp`，使用 `makeCube(0,1,2)`：

```cpp
CHECK(isMaterialAt(m, {0.5, 0.5, 0.5}, 1e-9));
CHECK(!isMaterialAt(m, {0.5, 0.5, 1.5}, 1e-9));
CHECK(classifyFace(m, {0.5, 0.5, 1.0}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Boundary);
CHECK(classifyFace(m, {0.5, 0.5, 0.5}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Internal);
CHECK(classifyFace(m, {0.5, 0.5, 1.5}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Spurious);
```

同时断言三轴多数表决：在立方体棱边附近单轴可能误判，但 2/3 结果与解析内外一致。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_material_field
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

`isMaterialAt`：对 X/Y/Z 三个网格，把点投影到 (u,v)，取最近射线（`std::llround((p[u]-uMin)/du)`），检查深度是否落在任一区间内（容差 `tolerance`）；至少 2 个轴在材料内 → true。越界射线按空气处理。

`classifyFace`：在 `centroid ± sampleEps * unitNormal` 调 `isMaterialAt`；内/内 → Internal，外/外 → Spurious，一内一外 → Boundary。采样点非有限或模型为空 → Spurious 并保证不崩溃。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_material_field
ctest --test-dir build -C Release -R sim.material_field --output-on-failure
```

Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/material_field_classifier.* tests/sim/test_material_field.cpp \
        src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add read-only Tri-Dexel material field classifier" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 7: 三角形求交与按点拆分

**Files:**
- Create: `src/Sim/Surface/tri_tri_intersector.h`
- Create: `src/Sim/Surface/tri_tri_intersector.cpp`
- Create: `tests/sim/test_tri_tri_intersection.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `Vec3`、`PrismTriangle`
- Produces:
  - `struct IntersectionSegment { Vec3 a; Vec3 b; bool valid = false; }`
  - `IntersectionSegment intersectTriangles(const Vec3& a0, const Vec3& a1, const Vec3& a2, const Vec3& b0, const Vec3& b1, const Vec3& b2, double eps)`
  - `std::vector<PrismTriangle> splitTriangleAtPoints(const PrismTriangle&, const std::vector<Vec3>& points, double eps)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_tri_tri_intersection.cpp`：

1. A 在 `z=0`：`(0,0,0),(1,0,0),(0,1,0)`；B 竖直穿过：`(0.2,0.2,-1),(0.2,0.2,1),(0.8,0.2,0)`。断言 `valid`，两个端点 `|z| <= 1e-9`，且都在 A 的平面内。
2. 不相交的三角形 → `valid == false`。
3. 共面三角形 → `valid == false`（共面由归属裁剪处理）。
4. 在 A 内插入两个点 → `splitTriangleAtPoints` 返回 ≥2 个三角形，面积和 ≈ 原面积，无退化。
5. 点落在三角形边上 → 允许；点在外部 → 忽略。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_tri_tri_intersection
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

- `intersectTriangles`：Möller 三角形-三角形求交；先平面/AABB 快速拒绝；共面返回 invalid；返回交线段端点（按参数排序）。
- `splitTriangleAtPoints`：把落在三角形内部/边上的点插入，按边参数排序，用扇形/耳切重三角化；保持原绕向；退化子三角形丢弃。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_tri_tri_intersection
ctest --test-dir build -C Release -R sim.tri_tri_intersection --output-on-failure
```

Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/tri_tri_intersector.* tests/sim/test_tri_tri_intersection.cpp \
        src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add triangle intersection and split utilities" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 8: 水密闭合

**Files:**
- Create: `src/Sim/Surface/surface_closure.h`
- Create: `src/Sim/Surface/surface_closure.cpp`
- Create: `tests/sim/test_surface_closure.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 7、`SurfaceMesh`、`validateMesh`
- Produces:
  - `struct ClosureResult { SurfaceMesh mesh; size_t splits; size_t welds; size_t openEdges; std::vector<std::string> warnings; }`
  - `ClosureResult closeSurface(SurfaceMesh mesh, double weldTolerance, int maxIterations)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_surface_closure.cpp`：

1. **T 型接点**：两个共面 quad 共享一条边，但一侧边中间多一个顶点；闭合后开放边 = 0，三角形面积和不变。
2. **交叉面**：两个不同平面、AABB 相交的 quad 相交；闭合后两侧都沿交线拆分，开放边减少，且没有新增面积（只拆分）。
3. **真实缺口**：两个平面之间有 0.5 单位空隙，大于 `weldTolerance`；闭合后开放边 > 0，`warnings` 非空，**不新增面**。
4. **重复调用幂等**：对已闭合网格再次调用，`splits == 0`，开放边不变。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_surface_closure
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

1. 每轮用空间哈希（按 AABB 桶）找跨三角形对；跳过共享边/共享顶点的相邻三角形对；`intersectTriangles` 得交线；把端点加入两侧三角形，`splitTriangleAtPoints` 拆分。
2. 收集开放边；若顶点落在另一开放边内部且距离 ≤ `weldTolerance`，拆分该边所属三角形。
3. 按 `weldTolerance` 焊接同位顶点（并查集/空间哈希）；删除退化/重复面。
4. 重复直到无拆分或达到 `maxIterations`；最后统计开放边，生成警告（坐标/长度）。
5. 不调用任何补面。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_surface_closure
ctest --test-dir build -C Release -R sim.surface_closure --output-on-failure
```

Expected: PASS；真实缺口测试确认不会填面。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/surface_closure.* tests/sim/test_surface_closure.cpp \
        src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): close cross-axis seams by splitting and welding" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 9: 归属裁剪与三向合并

**Files:**
- Modify: `src/Sim/Surface/prism_overlap_resolver.h`
- Modify: `src/Sim/Surface/prism_overlap_resolver.cpp`
- Create: `src/Sim/Surface/tri_dexel_surface_merger.h`
- Create: `src/Sim/Surface/tri_dexel_surface_merger.cpp`
- Create: `tests/sim/test_surface_merger.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 5 `DirectionalResult`、Task 6、Task 8、`resolvePrismOverlaps`
- Produces:
  - `OverlapResolveResult resolveNearCoplanarOverlaps(const std::vector<PrismTriangle>& facesInPriorityOrder, double normalAngleCos, double planeDistance, double areaEps)`
  - `ReconstructionResult mergeDirectional(const std::vector<DirectionalResult>&, const TriDexelModel&, const SurfaceReconstructionConfig&, const GeometryTolerance&)`

- [ ] **Step 1: 写失败测试**

`tests/sim/test_surface_merger.cpp`：

1. **近共面裁剪**：两个平行、相距 0.1 的共面三角形，`normalAngleCos = cos(5°)`、`planeDistance = 0.2`；第二个被第一个完全覆盖 → `fullyRemoved == 1`；部分覆盖 → 第二个只剩非重叠片段。
2. **45° 双覆盖**：用 `makeCylinder(1,0,2,5,5,5)` 构造三方向 `DirectionalResult`（Task 5），`mergeDirectional` 后断言 `nonManifoldEdges == 0`，且不存在同一位置法向点积 > 0.99 的两层（用三角形质心+法向哈希统计）。
3. **立方体**：`makeCube(0,1,2)` 三向合并 → `watertight`，`signedVolume ≈ 1`。
4. **双板**：`makeTwoSlabs` → `watertight`，体积 ≈ 0.5。
5. **材料场**：在合并结果中，随机抽 20 个三角形，`classifyFace == Boundary`（不允许 Internal/Spurious 残留）。

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_surface_merger
```

Expected: 编译失败。

- [ ] **Step 3: 实现**

1. `resolveNearCoplanarOverlaps`：复用 `prism_overlap_resolver.cpp` 内部 2D 裁剪辅助函数。按输入优先级顺序处理；对每个面，与更早的面比较：`normal·normal >= normalAngleCos` 且平面偏移差 ≤ `planeDistance` 才裁剪；把较早面投影到当前面平面做差集；其余行为与 `resolvePrismOverlaps` 一致（凸片段扇形三角化、退化丢弃、警告）。保留旧函数不变。
2. `mergeDirectional`：
   - 按 `direction.mesh.triangles` 生成带 `axis/kind/reliability` 的候选面；
   - `materialFieldClassify` 为 true 时调 `classifyFace`：四棱柱面删除 Internal/Spurious；
     `SubCellBoundary` 以构建时的占用掩码为准，只有被更可靠 cap 覆盖时才通过归属裁剪删除，
     材料场分类不作为删除依据（否则会误删闭合兜底壁）；
   - 按 reliability 降序（`SubCellBoundary` 排在 Prism* 之后）组成 `PrismTriangle` 列表；
   - `resolveNearCoplanarOverlaps`；
   - 焊接/去重/退化删除 → `SurfaceMesh`；
   - `closeCrossAxisSeams` 时调 `closeSurface`（容差 `crossAxisWeldToleranceCells × cell`）；
   - `validateMesh`；填 `ReconstructionResult` 与 stats/warnings。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_surface_merger
ctest --test-dir build -C Release -R sim.surface_merger --output-on-failure
```

Expected: PASS；立方体/双板水密，45° 圆柱无非流形。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/prism_overlap_resolver.* src/Sim/Surface/tri_dexel_surface_merger.* \
        tests/sim/test_surface_merger.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): merge directional surfaces with ownership clipping" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 10: 门面接入与解析几何测试

**Files:**
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.h`
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.cpp`
- Modify: `tests/sim/analytic_models.h`（新增 `makeBoxWithTunnel`）
- Modify: `tests/sim/test_surface_reconstruction.cpp`（改写为门面测试）
- Modify: `tests/sim/CMakeLists.txt`（注册 `test_sim_sub_cell_builder` 等此前新增目标若尚未注册）

**Interfaces:**
- Consumes: Task 5、Task 9
- Produces: 公共入口行为：
  - `reconstructAxis(grid, axis)` → 单方向网格（无闭合）
  - `reconstruct(model)` → 三向 + 材料场 + 归属裁剪 + 闭合 + 校验
  - `reconstruct(model, clipBounds)` → 同上，`roi` 外扩一个单元后传给 builder，再按三角形质心裁剪

- [ ] **Step 1: 写失败测试（改写 `test_surface_reconstruction.cpp`）**

保留原有端点提取测试；删除旧实现细节断言，改为：

```cpp
// 立方体
const ReconstructionResult r = rec.reconstruct(makeCube(0,1,2));
CHECK(r.validation.watertight);
CHECK_NEAR(r.validation.signedVolume, 1.0, 1e-9);

// 双板
CHECK(rec.reconstruct(makeTwoSlabs(...)).validation.watertight);

// 球/圆柱/圆锥：顶点落曲面、外法向、watertight
// 水平孔洞：makeBoxWithTunnel(...) 体积 = box - tunnel，watertight
// 退化输入：
CHECK(rec.reconstruct(emptyModel).mesh.triangles.empty());
CHECK(!rec.reconstruct(emptyModel).warnings.empty());

// 只读性：重建前后三轴所有射线区间不变
TriDexelModel snapshot = makeCube(0, 1, 2);
const TriDexelModel before = snapshot;
rec.reconstruct(snapshot);
for (DexelAxis a : kAllAxes)
    for (int v = 0; v < before.grid(a).vCount; ++v)
        for (int u = 0; u < before.grid(a).uCount; ++u)
            CHECK(intervalsEqual(before.grid(a).ray(u, v), snapshot.grid(a).ray(u, v), 1e-12));
```

`makeBoxWithTunnel(lo, hi, tunnelLo, tunnelHi, n)`：X 向矩形隧道；按 Spec 讨论的三种射线区间构造；体积真值 = 盒体积 − 隧道体积。

- [ ] **Step 2: 确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_surface_reconstruction
ctest --test-dir build -C Release -R sim.surface_reconstruction --output-on-failure
```

Expected: FAIL（旧 test 断言/新 API 不匹配）。

- [ ] **Step 3: 实现门面**

- `dexel_surface_reconstructor.h` 已在 Task 1 包含 `surface_reconstruction_types.h`；本任务只确认类声明不变。
- `reconstructAxis`：校验 `uCount/vCount >= 2`，否则 warning；调 `buildDirectionalSurface` 返回 mesh。
- `reconstruct(model, clipBounds)`：对每个 axis 调 `buildDirectionalSurface`（ROI = clipBounds 外扩一个 cell）；收集 `DirectionalResult`；调 `mergeDirectional`；把结果转成 `ReconstructionResult`；`clipBounds != nullptr` 时按三角形质心过滤。
- 删除旧 `buildAxisPatch` 调用；旧 stitch 辅助函数暂时保留但不再调用（Task 11 删除）。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_surface_reconstruction
ctest --test-dir build -C Release -R sim.surface_reconstruction --output-on-failure
```

Expected: 立方体/双板/圆柱/球/圆锥/隧道全部 `watertight`，体积正确；退化输入不崩溃。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/dexel_surface_reconstructor.* tests/sim/analytic_models.h \
        tests/sim/test_surface_reconstruction.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): route reconstruction through prism pipeline" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 11: 删除旧 stitch 代码、严格切削验收

**Files:**
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.h`（删除旧 config 字段）
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.cpp`（删除全部旧辅助函数）
- Modify: `tests/sim/test_rim_closure.cpp`（改写为严格切削质量测试）
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 10 门面
- Produces: 无旧 stitch 符号；切削测试严格 0

- [ ] **Step 1: 改写切削测试为硬性 0**

`tests/sim/test_rim_closure.cpp` 保留 demo 夹具，改为：

```cpp
CHECK(s.openEdges == 0);
CHECK(s.nonManifoldEdges == 0);
```

覆盖：三轴 1.0/0.5、球头孔、五轴 S、Chunk 合并。移除旧基线比较与旧配置字段引用（`stitchRimCracks` 等）。

- [ ] **Step 2: 确认当前失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_rim_closure
ctest --test-dir build -C Release -R sim.rim_closure --output-on-failure
```

Expected: FAIL，输出实际开放边/非流形边（这是闭合阶段的调试入口）。

- [ ] **Step 3: 删除旧代码**

从 `dexel_surface_reconstructor.cpp` 删除：`emitCellCap`、`buildAxisPatch`、`weldAndDedupe`（若已迁移）、`collectOpenEdges`（若已迁移）、`dropRimConflictRamps`、`mergeRimVertices`、`stitchOpenBoundaries`、`splitTJunctions`、`collapseCollinearTJunctions`、`removeDanglingSlivers`、`triangulateLoop`、`weldNearVertices`，以及 `AxisPatch`/`RawTri` 等仅旧路径使用的类型。删除 config 中 `matchSlopeTolerance/stitchRimCracks/rimStitchMaxGapCells/lateralSlantDropCells/fillSmallHoles`。全文件搜索确认无引用：

```bash
grep -rn "stitchRimCracks\|fillSmallHoles\|dropRimConflictRamps\|mergeRimVertices\|stitchOpenBoundaries\|removeDanglingSlivers" src tests
```

Expected: 无输出。

- [ ] **Step 4: 调试闭合直到 0**

反复运行切削测试，按失败类型定位：

- 开放边集中于五轴倾斜面 → 调整 `duplicateNormalAngleDeg`/`duplicatePlaneDistanceCells` 或检查归属裁剪顺序；
- 开放边为亚单元 Rim → 调整 `crossAxisWeldToleranceCells`（不得用补面）；
- 非流形边 → 检查闭合拆分的重复面/焊接，修正后重跑；
- 若达到 `closureIterations` 上限仍有开放边 → 按 Spec §9.2.8 停止并报告用户，附实测数字与失败位置，不降阈值。

- [ ] **Step 5: 运行严格测试**

```bash
cmake --build build --config Release --target test_sim_rim_closure
ctest --test-dir build -C Release -R sim.rim_closure --output-on-failure
```

Expected: 三轴 1.0/0.5、球头孔、五轴 S、Chunk 全部 `open=0 nonManifold=0`。

- [ ] **Step 6: 提交**

```bash
git add src/Sim/Surface/dexel_surface_reconstructor.* tests/sim/test_rim_closure.cpp tests/sim/CMakeLists.txt
git commit -m "refactor(sim): remove legacy rim stitching, enforce watertight cutting surfaces" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 12: Chunk 回归、全量测试与 GUI 确认

**Files:**
- Modify: `tests/sim/CMakeLists.txt`（若 Task 10/11 未完成注册）
- No source changes expected

**Interfaces:**
- Consumes: 全部
- Produces: 全量回归通过、性能与 GUI 证据

- [ ] **Step 1: 全量构建与测试**

```bash
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

Expected: 全部测试 PASS（含 `sim.chunk_manager`、`sim.async_chunk_builder`、`sim.sweep_*`、`sim.rim_closure`）。

- [ ] **Step 2: Chunk 专项复核**

```bash
./build/tests/sim/Release/test_sim_rim_closure.exe
```

Expected: Chunk 合并行 `open=0 nonManifold=0`；单独 Chunk 不崩溃。

- [ ] **Step 3: 性能基线**

```bash
./build/tests/sim/Release/bench_chunk_size.exe > build/prism_bench.txt 2>&1
```

Expected: 单 Chunk 重建时间不劣于旧实现 1.5 倍（对照 Task 0 基线；若明显回退，先记录再优化空间哈希/ROI）。

- [ ] **Step 4: GUI 0.5 mm 目视确认**

```bash
./build/run_camx.bat
```

在 GUI 中运行三轴 demo、步距 0.5 mm，确认：无台阶中心补面、无翻边、Rim 无可见裂缝。截图保存到 `build/gui_final_prism.png`（不提交）。

- [ ] **Step 5: 最终提交（仅当本任务有文件改动）**

```bash
git status --short
# 若有改动：
git add tests/sim/CMakeLists.txt
git commit -m "test(sim): complete prism reconstruction regression coverage" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
# 若无改动则跳过提交
```

---

## Self-Review

- **Spec coverage:** §4 四棱柱/多区间 → Task 1/2；§5 布尔/灰域/部分裁剪 → Task 3/5；§6 三角化/法向 → Task 4/5；§7 方向互补/重复面 → Task 5/9；§8 闭合 → Task 8；§9 Chunk → Task 10/12；§12 校验 → Task 6/9/10；自适应子单元 → Task 2；严格 0 → Task 11。
- **Review Focus 落点:** 鞍点 → Task 2；45° → Task 9；Chunk → Task 11/12；近共面 → Task 7/8；退化输入 → Task 10。
- **类型一致性:** `PrismBuildResult/SubCellLayer/ExposedFace/MetaTriangle/DirectionalResult/ClosureResult` 在首次定义任务与消费任务中签名一致。
- **未决项:** 若 Phase E 无法达到 0，按 Spec §9.2.8 停下来报告；不降阈值、不补面。
