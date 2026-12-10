# 部分单元 cap 补全与可信闭合 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 修复 Tri-Dexel 圆弧边部分 cell 被整格丢弃造成的孔洞，并让全模型/导出网格通过材料场、归属裁剪和容差闭合成为可信几何。

**Architecture:** 保留现有「每格 cap + 三向互补」管线。先把 `emitCellCap` 改成按 4-bit 占用掩码生成占用多边形（3/2/1 角不再丢格）；再为全模型路径增加材料场分类、近共面归属裁剪、容差焊接/T 型接点/交线拆分闭合；CGAL 只做精确 stitch 与独立校验。每段刷新的 Chunk 显示路径只做部分 cap，不做闭合。

**Tech Stack:** C++17、MSVC 2022、CMake（现有 `build/` 为 Visual Studio 17 2022、`CAMX_BUILD_TESTS=ON`）、CGAL 6.1.3（`src/3rdparty/CGAL_6.1.3`，GPL-3，用户已确认开源/GPL 兼容）、Boost 1.89 头文件。

**Spec:** `docs/superpowers/specs/2026-12-09-partial-cell-cap-repair-design.md`

## Global Constraints

- `src/Sim` 核心保持 Qt-free / OCCT-free；CGAL 只在 `cgal_mesh_repair.cpp` 一个编译单元中出现，由 `CAMX_WITH_CGAL` 控制（默认 ON）。
- `CAMX_WITH_CGAL=OFF` 时所有验收测试也必须通过；CGAL 只是独立交叉校验，不是闭合的必要条件。
- 绝不调用 `CGAL::Polygon_mesh_processing::triangulate_hole` / `triangulate_refine_and_fair_hole`；不写中心扇形/猜测补面。
- 所有几何计算使用 `double`；2D 多边形用 cell 局部 `(u,v)`，3D 用 `Vec3`。
- Include 约定：`#include "Sim/..."`（`src/` 为根）。
- 公共入口保持不变：`DexelSurfaceReconstructor::reconstruct(...)`、`reconstructAxis(...)`、`ChunkMeshBuilder::build(...)`。
- 验收：全模型 `flat circle 0.5 mm` 网格开放边 = 0、非流形边 = 0；Chunk 显示网格不做水密断言。
- 每步先写失败测试再实现（TDD）；每个任务结束提交一次。
- 提交信息结尾：`Co-Authored-By: Claude Code <noreply@anthropic.com>`。
- 构建命令在 `E:/CAMX` 下执行：`cmake --build build --config Release --target <target>`，测试用 `ctest --test-dir build -C Release -R <name> --output-on-failure`。

## Review Focus

以下五类输入最容易在实现中被漏掉或做错，对应任务中必须有测试：

1. **圆弧边 2/3 角占用**：不能整格丢弃；3 角/2 角/1 角都要生成 cap（Task 2、Task 9、Task 10）。
2. **球/圆柱曲面**：材料场不能把曲面外侧误判为材料并删掉真实面；部分 cap 的中点顶点必须落在 cell 级误差界内（Task 3、Task 9、Task 10）。
3. **真实窄槽/薄壁**：宽度小于焊接容差时不能被容差焊接焊死（Task 5）。
4. **真实缝隙 > 容差**：闭合必须保留开放边并 warning，不能生成面（Task 5、Task 6）。
5. **Chunk 显示路径的裁剪边界**：不能被当作缺陷闭合或统计（Task 2、Task 9、Task 10）。

---

## File Structure

新增 `src/Sim/Surface/`：

| 文件 | 责任 |
|---|---|
| `occupancy_polygon.h/.cpp` | 4-bit 掩码 → 占用 cap 多边形（uv + 深度） |
| `material_field_classifier.h/.cpp` | 只读 Tri-Dexel 材料投票与面分类 |
| `tri_tri_intersection.h/.cpp` | 三角形求交线段、按点拆分 |
| `surface_closure.h/.cpp` | 容差焊接、T 型接点、交线拆分、非流形分离 |
| `cgal_mesh_repair.h/.cpp` | CGAL 精确 stitch 与闭合/流形/自交校验（可选） |

修改：

- `src/Sim/Surface/dexel_surface_reconstructor.h/.cpp`：配置/统计、部分 cap、全模型可信路径。
- `src/Sim/Surface/prism_overlap_resolver.h/.cpp`：`PrismTriangle::axis`、近共面裁剪。
- `src/Sim/Surface/surface_mesh.h`：`faceAxes`。
- `src/Sim/CMakeLists.txt`、根 `CMakeLists.txt`、`tests/sim/CMakeLists.txt`。
- 测试：`tests/sim/test_occupancy_polygon.cpp`、`test_partial_cell_caps.cpp`、`test_material_field.cpp`、`test_tri_tri_intersection.cpp`、`test_surface_closure.cpp`、`test_ownership_clip.cpp`、`test_cgal_mesh_repair.cpp`；改写 `test_surface_reconstruction.cpp` 与 `test_flat_circle_demo.cpp`。

---

### Task 1: 占用多边形生成

**Files:**
- Create: `src/Sim/Surface/occupancy_polygon.h`
- Create: `src/Sim/Surface/occupancy_polygon.cpp`
- Test: `tests/sim/test_occupancy_polygon.cpp`
- Modify: `src/Sim/CMakeLists.txt`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `Vec2`（`Sim/Common/sim_types.h`）
- Produces:
```cpp
enum class SubCellSaddleMode { Connected, Separated };
struct OccupancyCapVertex { Vec2 uv; double depth; }; // uv ∈ [0,1]^2
struct OccupancyCapPolygon { std::array<OccupancyCapVertex, 6> vertices{}; int count = 0; };
struct OccupancyCapSet { std::array<OccupancyCapPolygon, 2> polygons{}; int count = 0; bool saddleAmbiguous = false; };
OccupancyCapSet buildOccupancyPolygons(std::uint8_t mask, const double cornerDepth[4], SubCellSaddleMode mode);
double occupancyPolygonArea(const OccupancyCapPolygon& polygon);
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_occupancy_polygon.cpp
#include "Sim/Surface/occupancy_polygon.h"
#include "test_runner.h"
#include <cmath>
#include <cstdint>

int main() {
    using namespace camx::sim;
    const double cd[4] = {10.0, 20.0, 30.0, 40.0};
    struct Case { std::uint8_t mask; int count; double area; };
    const Case cases[] = {
        {0, 0, 0.0},   {1, 1, 0.125}, {2, 1, 0.125}, {3, 1, 0.5},
        {4, 1, 0.125}, {5, 1, 0.5},   {6, 1, 0.75},  {7, 1, 0.875},
        {8, 1, 0.125}, {9, 1, 0.75},  {10, 1, 0.5},  {11, 1, 0.875},
        {12, 1, 0.5},  {13, 1, 0.875},{14, 1, 0.875},{15, 1, 1.0}};
    for (const Case& c : cases) {
        const OccupancyCapSet s = buildOccupancyPolygons(c.mask, cd, SubCellSaddleMode::Connected);
        CHECK(s.count == c.count);
        double area = 0.0;
        for (int i = 0; i < s.count; ++i) area += occupancyPolygonArea(s.polygons[i]);
        CHECK_NEAR(area, c.area, 1e-12);
    }
    // 单角: 角点深度 = d0, 两个占-空中点深度 = d0
    const OccupancyCapSet one = buildOccupancyPolygons(1, cd, SubCellSaddleMode::Connected);
    CHECK(one.polygons[0].count == 3);
    CHECK_NEAR(one.polygons[0].vertices[0].depth, 10.0, 1e-12);
    CHECK_NEAR(one.polygons[0].vertices[1].depth, 10.0, 1e-12);
    CHECK_NEAR(one.polygons[0].vertices[2].depth, 10.0, 1e-12);
    // 相邻双角 mask 3: c0(d0), c1(d1), m13(d1), m20(d0)
    const OccupancyCapSet pair = buildOccupancyPolygons(3, cd, SubCellSaddleMode::Connected);
    CHECK(pair.polygons[0].count == 4);
    CHECK_NEAR(pair.polygons[0].vertices[2].depth, 20.0, 1e-12);
    CHECK_NEAR(pair.polygons[0].vertices[3].depth, 10.0, 1e-12);
    // 对角 mask 9 Connected: 6 顶点, 没有中心顶点
    const OccupancyCapSet diag = buildOccupancyPolygons(9, cd, SubCellSaddleMode::Connected);
    CHECK(diag.saddleAmbiguous);
    CHECK(diag.count == 1 && diag.polygons[0].count == 6);
    // Separated: 两个三角形, 面积 1/4
    const OccupancyCapSet sep = buildOccupancyPolygons(9, cd, SubCellSaddleMode::Separated);
    CHECK(sep.count == 2);
    CHECK_NEAR(occupancyPolygonArea(sep.polygons[0]) +
               occupancyPolygonArea(sep.polygons[1]), 0.25, 1e-12);
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

`src/Sim/CMakeLists.txt` 的 `camx_sim` 源列表加入 `Surface/occupancy_polygon.h`、`Surface/occupancy_polygon.cpp`。`tests/sim/CMakeLists.txt` 加入 `test_sim_occupancy_polygon` 目标、MSVC `/utf-8` 列表、`add_test(NAME sim.occupancy_polygon ...)`。

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_occupancy_polygon
```
Expected: 编译失败（`buildOccupancyPolygons` 未定义）。

- [ ] **Step 3: 实现**

角序 `c0=(0,0) c1=(1,0) c2=(0,1) c3=(1,1)`；边中点 `m01=(0.5,0) m13=(1,0.5) m32=(0.5,1) m20=(0,0.5)`。按掩码生成 CCW 多边形：

| mask | 顶点序列（Connected） |
|---|---|
| 0 | 无 |
| 1 | c0,m01,m20 |
| 2 | c1,m13,m01 |
| 3 | c0,c1,m13,m20 |
| 4 | c2,m20,m32 |
| 5 | c0,m01,m32,c2 |
| 6 | c1,m13,m32,c2,m20,m01 |
| 7 | c0,c1,m13,m32,c2 |
| 8 | c3,m32,m13 |
| 9 | c0,m01,m13,c3,m32,m20 |
| 10 | c1,c3,m32,m01 |
| 11 | c0,c1,c3,m32,m20 |
| 12 | c2,m20,m13,c3 |
| 13 | c0,m01,m13,c3,c2 |
| 14 | c1,c3,c2,m20,m01 |
| 15 | c0,c1,c3,c2 |

`Separated` 只对 mask 6、9 生效：

- mask 6 → `[c1,m13,m01]` 和 `[c2,m20,m32]`
- mask 9 → `[c0,m01,m20]` 和 `[c3,m32,m13]`

深度规则：角点用 `cornerDepth[corner]`；边中点 `mAB` 若 A、B 都占用（不会出现在 cap 多边形里）取平均，否则取占用角的深度。`occupancyPolygonArea` 用鞋带公式取绝对值的一半。`saddleAmbiguous = (mask==6 || mask==9) && mode==Connected`。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_occupancy_polygon
ctest --test-dir build -C Release -R sim.occupancy_polygon --output-on-failure
```
Expected: PASS，16 种掩码面积/深度正确。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/occupancy_polygon.* tests/sim/test_occupancy_polygon.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add occupancy cap polygons for partial cells" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 2: 部分 cap 接入重建器 + 来源/统计

**Files:**
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.h`
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.cpp:49-145`
- Modify: `src/Sim/Surface/surface_mesh.h`
- Modify: `src/Sim/Surface/prism_overlap_resolver.h/.cpp`（`PrismTriangle::axis`）
- Test: `tests/sim/test_partial_cell_caps.cpp`
- Modify: `tests/sim/test_surface_reconstruction.cpp`（放松部分 cap 顶点断言）
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1 的 `buildOccupancyPolygons`、`OccupancyCapSet`。
- Produces:
```cpp
// dexel_surface_reconstructor.h
struct SurfaceReconstructionConfig {
    double intervalMatchEpsilon = 1e-9;
    double matchSlopeTolerance = 2.0;
    bool partialCellCaps = true;
    SubCellSaddleMode subCellSaddleMode = SubCellSaddleMode::Connected;
    // 后续任务的字段在此任务先加，默认关闭/不影响现有行为：
    bool materialFieldClassify = true;
    double materialSampleEpsilonCells = 0.02;
    bool ownershipClip = true;
    double duplicateNormalAngleDeg = 20.0;
    double duplicatePlaneDistanceCells = 0.5;
    bool closeSeams = true;
    double crossAxisWeldToleranceCells = 0.5;
    int closureIterations = 3;
};
struct ReconstructionStats {
    std::size_t partialCaps = 0;
    std::size_t saddleAmbiguous = 0;
    std::size_t internalFacesRemoved = 0;
    std::size_t spuriousFacesRemoved = 0;
    std::size_t ownershipClipped = 0;
    std::size_t closureWelds = 0;
    std::size_t closureSplits = 0;
    std::size_t openEdgesAfterClosure = 0;
    std::size_t nonManifoldEdgesAfterClosure = 0;
};
struct ReconstructionResult { SurfaceMesh mesh; std::vector<std::string> warnings; ReconstructionStats stats; };
```
```cpp
// surface_mesh.h
std::vector<DexelAxis> faceAxes; // 可选，与 triangles 对齐；空表示未知
```
```cpp
// prism_overlap_resolver.h
struct PrismTriangle { Vec3 a, b, c; DexelAxis axis = DexelAxis::Z; };
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_partial_cell_caps.cpp
#include "Sim/Common/dexel_axis.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

camx::sim::DexelGrid makeGrid(const camx::sim::DexelIntervals* rays, int n) {
    camx::sim::DexelGrid g;
    g.configure(2, 2, 0.0, 0.0, 1.0, 1.0);
    for (int i = 0; i < n; ++i) g.rays[static_cast<std::size_t>(i)] = rays[i];
    return g;
}

int main() {
    using namespace camx::sim;
    const DexelIntervals full{{0.0, 1.0}};
    const DexelIntervals air{};

    // 3 个角有材料、1 个角是空气：mask 7
    const DexelIntervals three[4] = {full, full, full, air};
    DexelSurfaceReconstructor rec;
    const ReconstructionResult r3 = rec.reconstructAxis(makeGrid(three, 4), DexelAxis::Z);
    CHECK(r3.mesh.triangles.size() == 6); // 顶/底各五边形 = 3 个三角形
    CHECK(r3.stats.partialCaps == 2);

    // 2 个相邻角：mask 3
    const DexelIntervals two[4] = {full, full, air, air};
    const ReconstructionResult r2 = rec.reconstructAxis(makeGrid(two, 4), DexelAxis::Z);
    CHECK(r2.mesh.triangles.size() == 4); // 顶/底各半格 = 2 个三角形
    CHECK(r2.stats.partialCaps == 2);

    // 四角齐全：行为与旧实现一致，2 顶 + 2 底
    const DexelIntervals all[4] = {full, full, full, full};
    const ReconstructionResult r4 = rec.reconstructAxis(makeGrid(all, 4), DexelAxis::Z);
    CHECK(r4.mesh.triangles.size() == 4);
    CHECK(r4.stats.partialCaps == 0);

    // 来源方向写入 faceAxes
    CHECK(r4.mesh.faceAxes.size() == r4.mesh.triangles.size());
    for (DexelAxis a : r4.mesh.faceAxes) CHECK(a == DexelAxis::Z);

    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_partial_cell_caps
```
Expected: 编译失败（`stats` / `faceAxes` 未定义）。

- [ ] **Step 3: 实现**

1. `PrismTriangle` 增加 `DexelAxis axis`；`SurfaceMesh` 增加 `faceAxes`。
2. `emitCellCap` 签名增加 `DexelAxis axis`、`SubCellSaddleMode saddleMode`、`ReconstructionStats& stats`。**删除旧的 `eps.size() < 4` 早退**（部分簇可以只有 2~3 个端点）。簇内计算 `mask` 与 `depth[4]` 后：
   - `mask == 0` → 跳过；
   - 否则 `OccupancyCapSet set = buildOccupancyPolygons(mask, depth, saddleMode)`；
   - `mask != 15` 时 `++stats.partialCaps`；`set.saddleAmbiguous` 时 `++stats.saddleAmbiguous`；
   - 每个 polygon 用扇形三角化（首顶点扇出），`unproject(u0 + uv.x*du, v0 + uv.y*dv, depth, pr)`，按 desired normal 定向，退化丢弃；每个 `PrismTriangle` 写入 `axis`。
3. `buildAxisPatch` 把 `axis`/`saddleMode`/stats 透传；`weldAndDedupe` 在 push 三角形时同时 push `faceAxes.push_back(t.axis)`。
4. `reconstructAxis` 把 `stats` 填进结果。
5. `test_surface_reconstruction.cpp` 中球/圆柱的 `CHECK_NEAR(p.length(), 1.0, 1e-9)` 与 `|rho-1| < 1e-9` 改为 `0.5 * max(du,dv) + 1e-9`；轴对齐夹具的精确断言保留。球/圆柱的 bounds 断言若因部分 cap 变化而失败，同样放宽到 cell 级误差界，并在测试输出里记录实际偏差。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_partial_cell_caps test_sim_surface_reconstruction
ctest --test-dir build -C Release -R "sim.partial_cell_caps|sim.surface_reconstruction" --output-on-failure
```
Expected: PASS；立方体/双板仍精确水密；球/圆柱在 cell 误差界内。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/dexel_surface_reconstructor.* src/Sim/Surface/surface_mesh.h \
        src/Sim/Surface/prism_overlap_resolver.* tests/sim/test_partial_cell_caps.cpp \
        tests/sim/test_surface_reconstruction.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): emit partial-cell caps instead of dropping cells" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 3: 材料场分类

**Files:**
- Create: `src/Sim/Surface/material_field_classifier.h`
- Create: `src/Sim/Surface/material_field_classifier.cpp`
- Test: `tests/sim/test_material_field.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TriDexelModel`、`DexelGrid`、`DexelIntervals`、`Vec3`。
- Produces:
```cpp
enum class MaterialVote { Material, Air, Unknown };
MaterialVote materialVoteAt(const TriDexelModel& model, const Vec3& p, double tol);
enum class FaceClass { Internal, Boundary, Spurious };
FaceClass classifyFace(const TriDexelModel& model, const Vec3& centroid,
                       const Vec3& unitNormal, double sampleEps, double tol);
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_material_field.cpp
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/material_field_classifier.h"
#include "test_runner.h"

camx::sim::DexelIntervals allRun(double lo, double hi) { return {{lo, hi}}; }

camx::sim::TriDexelModel cube() {
    using namespace camx::sim;
    TriDexelModel m;
    m.zGrid.configure(5, 5, 0.0, 0.0, 0.25, 0.25);
    m.xGrid.configure(5, 5, 0.0, 0.0, 0.25, 0.25);
    m.yGrid.configure(5, 5, 0.0, 0.0, 0.25, 0.25);
    for (auto& r : m.zGrid.rays) r = allRun(0.0, 1.0);
    for (auto& r : m.xGrid.rays) r = allRun(0.0, 1.0);
    for (auto& r : m.yGrid.rays) r = allRun(0.0, 1.0);
    return m;
}

int main() {
    using namespace camx::sim;
    const TriDexelModel m = cube();
    CHECK(materialVoteAt(m, {0.5, 0.5, 0.5}, 1e-9) == MaterialVote::Material);
    CHECK(materialVoteAt(m, {0.5, 0.5, 1.5}, 1e-9) == MaterialVote::Air);
    CHECK(classifyFace(m, {0.5, 0.5, 1.0}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Boundary);
    CHECK(classifyFace(m, {0.5, 0.5, 0.5}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Internal);
    CHECK(classifyFace(m, {0.5, 0.5, 1.5}, {0, 0, 1}, 0.01, 1e-9) == FaceClass::Spurious);
    // 曲面外侧不能用最近一条射线误判为材料
    CHECK(materialVoteAt(m, {1.1, 0.5, 0.5}, 1e-9) == MaterialVote::Air);
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_material_field
```
Expected: 编译失败。

- [ ] **Step 3: 实现**

`materialVoteAt`：对每个方向 `DexelAxis a`：
- 计算 `fu=(p[pr.uAxis]-uMin)/du`、`fv=(p[pr.vAxis]-vMin)/dv`；若 `fu` 或 `fv` 超出 `[-tol, count-1+tol]`，该方向记 `Air`。
- 取 `i0=floor(fu), i1=i0+1, j0=floor(fv), j1=j0+1`，clamp 到 `[0,count-1]`，去重得到最多 4 条射线。
- 对每条射线，用 `tol` 检查 `p[pr.depthAxis]` 是否落在任一区间 `[begin,end]` 内。
- 全部射线命中 → `Material`；全部不命中 → `Air`；混合 → `Unknown`。
- 三方向：任一 `Unknown` → `Unknown`；全 `Material` → `Material`；全 `Air` → `Air`；否则 `Unknown`。

`classifyFace`：`p1=centroid + sampleEps*n`、`p2=centroid - sampleEps*n`；两侧 `Material` → Internal；两侧 `Air` → Spurious；其它 → Boundary；非有限输入 → Spurious。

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
git commit -m "feat(sim): add conservative Tri-Dexel material field classifier" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 4: 三角形求交与按点拆分

**Files:**
- Create: `src/Sim/Surface/tri_tri_intersection.h`
- Create: `src/Sim/Surface/tri_tri_intersection.cpp`
- Test: `tests/sim/test_tri_tri_intersection.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `PrismTriangle`（含 `axis`）、`Vec3`。
- Produces:
```cpp
struct IntersectionSegment { Vec3 a; Vec3 b; bool valid = false; };
IntersectionSegment intersectTriangles(const PrismTriangle& a, const PrismTriangle& b, double eps);
std::vector<PrismTriangle> splitTriangleAtPoints(const PrismTriangle& tri,
                                                 const std::vector<Vec3>& points, double eps);
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_tri_tri_intersection.cpp
#include "Sim/Surface/tri_tri_intersection.h"
#include "test_runner.h"
#include <cmath>

int main() {
    using namespace camx::sim;
    const PrismTriangle a{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    const PrismTriangle b{{0.2, 0.2, -1}, {0.2, 0.2, 1}, {0.8, 0.2, 0}};
    const IntersectionSegment s = intersectTriangles(a, b, 1e-9);
    CHECK(s.valid);
    CHECK_NEAR(s.a.z, 0.0, 1e-9);
    CHECK_NEAR(s.b.z, 0.0, 1e-9);

    const PrismTriangle far{{2, 2, 2}, {3, 2, 2}, {2, 3, 2}};
    CHECK(!intersectTriangles(a, far, 1e-9).valid);
    // 共面不算交线，交给归属裁剪
    const PrismTriangle coplanar{{0.1, 0.1, 0}, {0.9, 0.1, 0}, {0.1, 0.9, 0}};
    CHECK(!intersectTriangles(a, coplanar, 1e-9).valid);

    // 内插两点：面积守恒
    const auto parts = splitTriangleAtPoints(a, {{0.2, 0.2, 0}, {0.5, 0.2, 0}}, 1e-9);
    CHECK(parts.size() >= 2);
    double area = 0.0;
    for (const auto& t : parts)
        area += (t.b - t.a).cross(t.c - t.a).length() * 0.5;
    CHECK_NEAR(area, 0.5, 1e-9);

    // 外部点忽略
    CHECK(splitTriangleAtPoints(a, {{2, 2, 0}}, 1e-9).size() == 1);
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_tri_tri_intersection
```
Expected: 编译失败。

- [ ] **Step 3: 实现**

`intersectTriangles`：先做 AABB/平面快速拒绝；共面返回 invalid；否则用 Möller 三角形-三角形求交，返回按参数排序的交线段端点（两端点重合时视为退化 invalid）。`splitTriangleAtPoints`：把落在三角形内部/边上的点投影到三角形平面，按边参数排序；用耳切/扇形重三角化；子三角形保留原 `axis` 与绕向；面积 ≤ `eps` 的子三角形丢弃；点全部在外部时返回原三角形。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_tri_tri_intersection
ctest --test-dir build -C Release -R sim.tri_tri_intersection --output-on-failure
```
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/tri_tri_intersection.* tests/sim/test_tri_tri_intersection.cpp \
        src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): add triangle intersection and point splitting" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 5: 容差焊接、T 型接点与非流形分离

**Files:**
- Create: `src/Sim/Surface/surface_closure.h`
- Create: `src/Sim/Surface/surface_closure.cpp`
- Test: `tests/sim/test_surface_closure.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SurfaceMesh`（含 `faceAxes`）、`GeometryTolerance`。
- Produces:
```cpp
struct ClosureConfig { double weldTolerance = 1e-6; int maxIterations = 3; };
struct ClosureStats {
    std::size_t welds = 0;
    std::size_t tJunctionSplits = 0;
    std::size_t intersectionSplits = 0;
    std::size_t nonManifoldSeparations = 0;
    std::size_t openEdgesAfter = 0;
    std::size_t nonManifoldEdgesAfter = 0;
};
struct ClosureResult { SurfaceMesh mesh; ClosureStats stats; std::vector<std::string> warnings; };
ClosureResult closeSurface(const SurfaceMesh& input, const ClosureConfig& cfg,
                           const GeometryTolerance& tol);
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_surface_closure.cpp
#include "Sim/Surface/surface_closure.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

using namespace camx::sim;

SurfaceMesh twoQuadsWithTJunction() {
    SurfaceMesh m;
    // 左 quad 0-1-2-3；右边共享边 1-2，但被中点 4 切成 1-4-2
    m.positions = {{0,0,0},{1,0,0},{1,1,0},{0,1,0},{1,0.5,0},{2,0,0},{2,1,0}};
    m.triangles = {{0,1,2},{0,2,3},{1,5,4},{4,5,6},{4,6,2}};
    m.faceAxes = {DexelAxis::Z, DexelAxis::Z, DexelAxis::X, DexelAxis::X, DexelAxis::X};
    return m;
}

int main() {
    const GeometryTolerance tol;
    const SurfaceMesh tj = twoQuadsWithTJunction();
    const MeshValidationReport before = validateMesh(tj, tol);
    const ClosureResult r = closeSurface(tj, {1e-6, 3}, tol);
    const MeshValidationReport after = validateMesh(r.mesh, tol);
    CHECK(r.stats.tJunctionSplits >= 1);
    CHECK(after.openEdges < before.openEdges);

    // 真实缝隙 > 容差：不补面, 保留开放边并 warning
    SurfaceMesh gap;
    gap.positions = {{0,0,0},{1,0,0},{0,1,0},{0,0,1},{1,0,1},{0,1,1}};
    gap.triangles = {{0,1,2},{3,4,5}};
    gap.faceAxes = {DexelAxis::Z, DexelAxis::X};
    const ClosureResult g = closeSurface(gap, {1e-6, 3}, tol);
    CHECK(validateMesh(g.mesh, tol).openEdges > 0);
    CHECK(!g.warnings.empty());
    CHECK(g.mesh.triangles.size() == 2); // 没有新增面

    // 窄槽：两壁法向相反, 即使距离 < 容差也不焊
    SurfaceMesh slot;
    slot.positions = {{0,0,0},{0,1,0},{0,0,1},{0.2,0,0},{0.2,1,0},{0.2,0,1}};
    slot.triangles = {{0,1,2},{3,5,4}};
    slot.faceAxes = {DexelAxis::Z, DexelAxis::X};
    const ClosureResult s = closeSurface(slot, {0.3, 3}, tol);
    CHECK(s.stats.welds == 0);

    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_surface_closure
```
Expected: 编译失败。

- [ ] **Step 3: 实现**

1. 构建边表（排序顶点对 → 入射面）；统计开放边（1 面）与非流形边（>2 面）。相邻面法向一律由三角形几何叉积计算，不依赖可能为空的 `faceNormals`。
2. 顶点焊接：边界顶点空间哈希；候选对需 `faceAxes` 不同（任一侧未知则跳过）、距离 ≤ `weldTolerance`、两侧相邻面法向 `dot > -0.3`；并查集合并；试合并若产生非流形边则撤销；合并后删除退化/重复面。
3. T 型接点：对每个边界顶点，找落在其 `weldTolerance` 内的另一条边界边（排除端点），用 `splitTriangleAtPoints` 拆分所属三角形。
4. 非流形：对 >2 面的边，按法向一致性分组（组内夹角 ≤30°，组间 >60°），复制边顶点分离两组；无法分组则 warning。
5. 重复步骤 1–4 至无变化或 `maxIterations`；最后重算法向；开放边/非流形写入 stats 与 warning（坐标、轴、长度）。
6. **保留来源**：拆分/焊接产生的新三角形继承源三角形的 `faceAxes`；`SurfaceMesh::faceAxes` 与 `triangles` 始终保持等长（未知来源时写 `DexelAxis::Z` 仅作占位并在实现注释说明）。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_surface_closure
ctest --test-dir build -C Release -R sim.surface_closure --output-on-failure
```
Expected: PASS；真实缝隙不补面、窄槽不焊。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/surface_closure.* tests/sim/test_surface_closure.cpp \
        src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
git commit -m "feat(sim): close seams by tolerant welding and T-junction splitting" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 6: 交线拆分接入闭合

**Files:**
- Modify: `src/Sim/Surface/surface_closure.cpp`
- Modify: `tests/sim/test_surface_closure.cpp`
- Modify: `src/Sim/Surface/surface_closure.h`（如 stats 需要新字段）

**Interfaces:**
- Consumes: Task 4 `intersectTriangles`、`splitTriangleAtPoints`。
- Produces: `closeSurface` 在迭代中增加交线拆分；`ClosureStats::intersectionSplits`。

- [ ] **Step 1: 写失败测试**

在 `test_surface_closure.cpp` 增加：

```cpp
// 两个不同平面、AABB 相交的 quad：沿交线拆分，开放边减少且不新增面积
SurfaceMesh cross;
cross.positions = {{0,0,0},{1,0,0},{1,1,0},{0,1,0},
                   {0.5,-0.5,-1},{0.5,-0.5,1},{0.5,1.5,1},{0.5,1.5,-1}};
cross.triangles = {{0,1,2},{0,2,3},{4,5,6},{4,6,7}};
cross.faceAxes = {DexelAxis::Z, DexelAxis::Z, DexelAxis::X, DexelAxis::X};
const ClosureResult c = closeSurface(cross, {1e-6, 3}, tol);
CHECK(c.stats.intersectionSplits > 0);
CHECK(validateMesh(c.mesh, tol).openEdges <= validateMesh(cross, tol).openEdges);
```

- [ ] **Step 2: 运行并确认失败**

```bash
cmake --build build --config Release --target test_sim_surface_closure
ctest --test-dir build -C Release -R sim.surface_closure --output-on-failure
```
Expected: FAIL（`intersectionSplits == 0`）。

- [ ] **Step 3: 实现**

每轮在 T 型接点之后：
1. 为所有三角形建 AABB 空间哈希；只配对 AABB 相交、不共享顶点/边、`faceAxes` 不同的三角形（未知来源时允许配对）。
2. `intersectTriangles`；对每个有效交线段，把两个端点加入两侧三角形的待拆分点列表。
3. 对每个有待拆分点的三角形调 `splitTriangleAtPoints`，`axis` 继承原三角形；替换原三角形。
4. `++stats.intersectionSplits`（按拆分的三角形对数计）；重建边表，进入非流形处理。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_surface_closure
ctest --test-dir build -C Release -R sim.surface_closure --output-on-failure
```
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/surface_closure.* tests/sim/test_surface_closure.cpp
git commit -m "feat(sim): split intersecting faces during closure" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 7: 近共面归属裁剪

**Files:**
- Modify: `src/Sim/Surface/prism_overlap_resolver.h`
- Modify: `src/Sim/Surface/prism_overlap_resolver.cpp`
- Test: `tests/sim/test_ownership_clip.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `PrismTriangle`（含 `axis`）。
- Produces:
```cpp
OverlapResolveResult resolveNearCoplanarOverlaps(
    const std::vector<PrismTriangle>& facesInPriorityOrder,
    double normalAngleCos, double planeDistance, double areaEps);
```

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_ownership_clip.cpp
#include "Sim/Surface/prism_overlap_resolver.h"
#include "test_runner.h"

int main() {
    using namespace camx::sim;
    // 两个平行、相距 0.1 的三角形, 第二个被完全覆盖
    std::vector<PrismTriangle> faces = {
        {{0,0,0},{1,0,0},{0,1,0}},
        {{0,0,0.1},{1,0,0.1},{0,1,0.1}}};
    const OverlapResolveResult r =
        resolveNearCoplanarOverlaps(faces, std::cos(20.0 * 3.14159265358979323846 / 180.0), 0.5, 1e-12);
    CHECK(r.fullyRemoved == 1);
    CHECK(r.faces.size() == 1);
    // 非共面保留
    std::vector<PrismTriangle> perp = {
        {{0,0,0},{1,0,0},{0,1,0}},
        {{0,0,0},{1,0,0},{0,0,1}}};
    CHECK(resolveNearCoplanarOverlaps(perp, 0.94, 0.5, 1e-12).faces.size() == 2);
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_ownership_clip
```
Expected: 编译失败（`resolveNearCoplanarOverlaps` 未定义）。

- [ ] **Step 3: 实现**

按输入顺序处理：对第 i 个面，与所有 j<i 的面比较：单位法向点积 ≥ `normalAngleCos`，且第 i 个面质心到第 j 个面所在平面的距离 ≤ `planeDistance`。满足时把第 j 个三角形投影到第 i 个三角形所在平面，做 2D 凸多边形差集；剩余片段仍留在第 i 个三角形平面内并用扇形三角化，`axis` 继承第 i 个面。完全覆盖 → `fullyRemoved++`；部分 → `fragmented++`。非共面/远距离原样保留。复用 `prism_overlap_resolver.cpp` 现有的凸多边形差集辅助函数（如果它是匿名命名空间的，提取为内部 `static` 函数）。旧 `resolvePrismOverlaps` 不变。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_ownership_clip
ctest --test-dir build -C Release -R sim.ownership_clip --output-on-failure
```
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/prism_overlap_resolver.* tests/sim/test_ownership_clip.cpp \
        tests/sim/CMakeLists.txt
git commit -m "feat(sim): clip near-coplanar faces by reliability priority" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 8: CGAL 精确 stitch 与校验

**Files:**
- Modify: `CMakeLists.txt`
- Modify: `src/Sim/CMakeLists.txt`
- Create: `src/Sim/Surface/cgal_mesh_repair.h`
- Create: `src/Sim/Surface/cgal_mesh_repair.cpp`
- Test: `tests/sim/test_cgal_mesh_repair.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SurfaceMesh`。
- Produces:
```cpp
struct CgalValidation { bool closed = false; bool valid = false; std::size_t selfIntersections = 0; };
CgalValidation validateWithCgal(const SurfaceMesh& mesh);
bool stitchExactBorders(SurfaceMesh& mesh);
```
`CAMX_HAS_CGAL` 编译定义在 ON 时由 CMake 提供；OFF 时测试与调用代码用 `#ifdef CAMX_HAS_CGAL` 跳过。

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_cgal_mesh_repair.cpp
#include "Sim/Surface/cgal_mesh_repair.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

#ifdef CAMX_HAS_CGAL
using namespace camx::sim;

SurfaceMesh cube() {
    // 8 顶点、12 三角形闭合立方体
    SurfaceMesh m;
    for (int i = 0; i < 8; ++i)
        m.positions.push_back({(i & 1) ? 1.0 : 0.0, (i & 2) ? 1.0 : 0.0, (i & 4) ? 1.0 : 0.0});
    m.triangles = {{0,2,3},{0,3,1},{4,5,7},{4,7,6},{0,1,5},{0,5,4},
                   {1,3,7},{1,7,5},{2,6,7},{2,7,3},{0,4,6},{0,6,2}};
    return m;
}

int main() {
    const CgalValidation v = validateWithCgal(cube());
    CHECK(v.closed);
    CHECK(v.valid);
    CHECK(v.selfIntersections == 0);

    SurfaceMesh split = cube();
    split.positions.push_back({0,0,0}); // 重复顶点
    split.triangles[0] = {static_cast<std::uint32_t>(split.positions.size() - 1), 2, 3};
    CHECK(stitchExactBorders(split));
    CHECK(validateWithCgal(split).closed);
    return camx::test::reportAndExit();
}
#else
int main() { return camx::test::reportAndExit(); }
#endif
```

- [ ] **Step 2: 配置 CMake 并确认失败**

根 `CMakeLists.txt` 增加：

```cmake
option(CAMX_WITH_CGAL "构建 CGAL 网格修复/校验（GPL-3）" ON)
set(CAMX_CGAL_DIR "${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3" CACHE PATH "CGAL 根目录")
set(CAMX_BOOST_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0"
    CACHE PATH "Boost 头文件根目录")
```

`src/Sim/CMakeLists.txt` 增加（仅当两个目录都存在时）：

```cmake
if(CAMX_WITH_CGAL AND EXISTS "${CAMX_CGAL_DIR}/include/CGAL/version.h"
   AND EXISTS "${CAMX_BOOST_INCLUDE_DIR}/boost/version.hpp")
    target_sources(camx_sim PRIVATE Surface/cgal_mesh_repair.cpp)
    target_include_directories(camx_sim PRIVATE
        "${CAMX_CGAL_DIR}/include" "${CAMX_BOOST_INCLUDE_DIR}")
    target_compile_definitions(camx_sim PUBLIC CAMX_HAS_CGAL=1 CGAL_HEADER_ONLY=1)
    if(MSVC)
        target_compile_options(camx_sim PRIVATE /bigobj)
    endif()
elseif(CAMX_WITH_CGAL)
    message(WARNING "CAMX_WITH_CGAL=ON 但找不到 CGAL/Boost，已跳过")
endif()
```

确保 `CMAKE_SOURCE_DIR` 在 `src/Sim/CMakeLists.txt` 中可用（是）；重新配置后编译应因 `CgalValidation` 未定义失败。

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_cgal_mesh_repair
```
Expected: 编译失败。

- [ ] **Step 3: 实现**

`cgal_mesh_repair.cpp` 用 `CGAL::Simple_cartesian<double>` + `CGAL::Surface_mesh`：
- `toCgal`：逐个 `add_vertex(Point_3)`，按 `triangles` 加面（跳过退化索引）。
- `validateWithCgal`：`CGAL::is_closed(mesh)`、`CGAL::is_valid_polygon_mesh(mesh)`、`CGAL::Polygon_mesh_processing::does_self_intersect(mesh)`。
- `stitchExactBorders`：`CGAL::Polygon_mesh_processing::stitch_borders(mesh)`；把结果写回 `SurfaceMesh`（重建 positions/triangles/faceNormals；`faceAxes` 清空，标注未知）。返回 stitch 数量 > 0。
- 不调用任何 hole filling。

- [ ] **Step 4: 运行测试（CGAL ON 与 OFF 各一次）**

```bash
cmake -S . -B build -DCAMX_WITH_CGAL=ON
cmake --build build --config Release --target test_sim_cgal_mesh_repair
ctest --test-dir build -C Release -R sim.cgal_mesh_repair --output-on-failure
```
Expected: PASS。
再配置一个 `build-nocgal` 目录（沿用现有 Qt/OCCT 参数，只把 CGAL 关掉）：

```bash
cmake -S . -B build-nocgal -G "Visual Studio 17 2022" -A x64 \
      -DCMAKE_PREFIX_PATH=D:/Qt/6.8.2/msvc2022_64 \
      -DCAMX_WITH_OCCT=ON -DCAMX_BUILD_TESTS=ON -DCAMX_WITH_CGAL=OFF
cmake --build build-nocgal --config Release --target test_sim_cgal_mesh_repair
ctest --test-dir build-nocgal -C Release -R sim.cgal_mesh_repair --output-on-failure
```
Expected: PASS（空 main）。

- [ ] **Step 5: 提交**

```bash
git add CMakeLists.txt src/Sim/CMakeLists.txt src/Sim/Surface/cgal_mesh_repair.* \
        tests/sim/test_cgal_mesh_repair.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add optional CGAL stitch and validation" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 9: 全模型可信重建路径

**Files:**
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.cpp:216-255`
- Modify: `src/Sim/Surface/dexel_surface_reconstructor.h`
- Modify: `tests/sim/test_surface_reconstruction.cpp`
- Test: `tests/sim/test_trusted_reconstruction.cpp`
- Test: `tests/sim/test_flat_circle_demo.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 2 部分 cap、Task 3 材料场、Task 5/6 闭合、Task 7 归属裁剪、Task 8 CGAL。
- Produces: `reconstruct(model)` 返回可信网格；`reconstruct(model, clipBounds)` 保持显示路径（部分 cap + 现有 `resolvePrismOverlaps`，不做材料场/闭合）。

- [ ] **Step 1: 写失败测试**

```cpp
// tests/sim/test_trusted_reconstruction.cpp
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

// 复用最小立方体模型：三向 2×2 网格、全 [0,1] 区间
camx::sim::TriDexelModel cube() {
    using namespace camx::sim;
    TriDexelModel m;
    m.zGrid.configure(2, 2, 0.0, 0.0, 1.0, 1.0);
    m.xGrid.configure(2, 2, 0.0, 0.0, 1.0, 1.0);
    m.yGrid.configure(2, 2, 0.0, 0.0, 1.0, 1.0);
    for (auto& r : m.zGrid.rays) r = {{0.0, 1.0}};
    for (auto& r : m.xGrid.rays) r = {{0.0, 1.0}};
    for (auto& r : m.yGrid.rays) r = {{0.0, 1.0}};
    return m;
}

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;
    DexelSurfaceReconstructor rec(tol);
    const ReconstructionResult r = rec.reconstruct(cube());
    const MeshValidationReport rep = validateMesh(r.mesh, tol);
    CHECK(rep.watertight);
    CHECK(rep.openEdges == 0);
    CHECK(rep.nonManifoldEdges == 0);
    CHECK_NEAR(rep.signedVolume, 1.0, 1e-9);
    CHECK(r.mesh.faceAxes.size() == r.mesh.triangles.size());
    return camx::test::reportAndExit();
}
```

再把真实失败用例加进 `test_flat_circle_demo.cpp`（切削循环之后）：

```cpp
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
...
    DexelSurfaceReconstructor surfRec;
    const ReconstructionResult surf = surfRec.reconstruct(demo.stock);
    const MeshValidationReport srep = validateMesh(surf.mesh, GeometryTolerance{});
    std::printf("flat-circle surface: tris=%zu open=%zu nonManifold=%zu\n",
                surf.mesh.triangles.size(), srep.openEdges, srep.nonManifoldEdges);
    CHECK(srep.openEdges == 0);
    CHECK(srep.nonManifoldEdges == 0);
```

- [ ] **Step 2: 注册 CMake 并确认失败**

```bash
cmake -S . -B build
cmake --build build --config Release --target test_sim_trusted_reconstruction test_sim_flat_circle_demo
ctest --test-dir build -C Release -R "sim.trusted_reconstruction|sim.flat_circle_demo" --output-on-failure
```
Expected: `sim.trusted_reconstruction` PASS（立方体回归）；`sim.flat_circle_demo` FAIL 于 open/nonManifold。记录实际数字。

- [ ] **Step 3: 实现 `reconstruct(model)`**

按以下顺序：

1. 每个方向 `buildAxisPatch`（部分 cap + 可靠性过滤），收集 `RawTri`（含 `axis`）与 stats。
2. `cfg_.materialFieldClassify`：对每个三角形，`centroid=(a+b+c)/3`、`n=(b-a).cross(c-a).normalized()`、`eps=max(tol_.vertexWeldEpsilon, cfg_.materialSampleEpsilonCells*maxCell)`；`classifyFace`；Internal/Spurious 删除并计数。
3. `cfg_.ownershipClip`：计算每个三角形 `reliability=|n·axisDir(axis)|`，按降序（tie 按 X→Y→Z）排序；调 `resolveNearCoplanarOverlaps(faces, cos(angle), planeDist, tol_.degenerateTriangleArea)`；合并 warnings 与 `ownershipClipped`。
4. `weldAndDedupe`。
5. `cfg_.closeSeams`：`closeSurface(mesh, {cfg_.crossAxisWeldToleranceCells*maxCell, cfg_.closureIterations}, tol_)`；合并 stats/warnings。
6. `#ifdef CAMX_HAS_CGAL`：只调 `validateWithCgal(mesh)`，不 closed/valid 时写 warning。**不在全模型路径调用 `stitchExactBorders`**（它会清空 `faceAxes`；精确 stitch 留给合并 Chunk 的导出路径，后续单独接入）。
7. `validateMesh` 写入 stats；open/non-manifold 写 warning（含计数）。
8. `reconstruct(model, clipBounds)` **不调用** 2/3/5/6，只做部分 cap + 现有 `resolvePrismOverlaps` + weld/dedupe，保持显示路径性能。

`maxCell = max(du,dv)` over three grids。

- [ ] **Step 4: 运行测试**

```bash
cmake --build build --config Release --target test_sim_trusted_reconstruction test_sim_flat_circle_demo test_sim_surface_reconstruction
ctest --test-dir build -C Release -R "sim.trusted_reconstruction|sim.flat_circle_demo|sim.surface_reconstruction" --output-on-failure
```
Expected: 立方体/双板水密精确；flat-circle 开放边/非流形边为 0；球/圆柱不崩溃。若 flat-circle 仍非 0，按 Spec §2.1.3 停止并报告，不补面、不降阈值。

- [ ] **Step 5: 提交**

```bash
git add src/Sim/Surface/dexel_surface_reconstructor.* tests/sim/test_trusted_reconstruction.cpp \
        tests/sim/test_flat_circle_demo.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): route full-model reconstruction through trusted closure" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

### Task 10: 验收调试、性能与 GUI

**Files:**
- Modify: `tests/sim/test_flat_circle_demo.cpp`（仅在需要调整夹具/容差时）
- No production source changes expected

**Interfaces:**
- Consumes: 全部前面的任务；`DexelSurfaceReconstructor`、`validateMesh`。

- [ ] **Step 1: 重跑验收并记录**

```bash
cmake --build build --config Release --target test_sim_flat_circle_demo
ctest --test-dir build -C Release -R sim.flat_circle_demo --output-on-failure
```
Expected: PASS（open=0, nonManifold=0）。若 FAIL，进入 Step 2。

- [ ] **Step 2: 调试闭合**

按失败类型定位：
- 开放边集中在圆弧 Rim → 检查部分 cap 的掩码/中点深度；调 `crossAxisWeldToleranceCells`（≤0.5）。
- 开放边伴随非流形 → 检查归属裁剪与闭合拆分，修正后重跑。
- 性能明显回退 → 检查空间哈希是否退化为全配对。
不得调用任何补面；达到 `closureIterations` 上限仍非 0 时停止并向用户报告。

- [ ] **Step 3: 全量回归**

```bash
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```
Expected: 全部 PASS。

- [ ] **Step 4: 性能对照**

```bash
./build/tests/sim/Release/bench_chunk_size.exe > build/partial_cap_bench.txt 2>&1
```
与现有基线比较，单 Chunk 重建 ≤ 1.5×。若回退明显，先记录再优化空间哈希/ROI。

- [ ] **Step 5: GUI 目视确认**

```bash
./build/run_camx.bat
```
在「仿真 → 三轴切削 → 平底刀铣圆」运行 0.5 mm 演示，确认圆弧处无孔洞、无翻边、无 z-fighting；截图保存到 `build/partial_cap_final.png`（不提交）。

- [ ] **Step 6: 提交（仅当本任务有测试改动）**

```bash
git add tests/sim/test_flat_circle_demo.cpp
git commit -m "test(sim): tune flat-circle watertight acceptance" \
           -m "Co-Authored-By: Claude Code <noreply@anthropic.com>"
```

---

## Self-Review

- **Spec coverage:** 部分 cap（Task 1/2）、材料场（Task 3）、求交/闭合（Task 4/5/6）、归属裁剪（Task 7）、CGAL（Task 8）、全模型路径（Task 9）、验收/性能/GUI（Task 10）。§2.1 的 6 条目标都有对应任务。
- **Review Focus:** 圆弧 2/3 角（Task 2/9/10）、曲面误判（Task 3/9/10）、窄槽（Task 5）、真实缝隙（Task 5/6）、Chunk 边界（Task 2/9/10）。
- **Type consistency:** `OccupancyCapSet`、`PrismTriangle::axis`、`SurfaceMesh::faceAxes`、`ClosureConfig/Stats/Result`、`MaterialVote/FaceClass` 在所有任务中签名一致。
- **未决风险:** 若 Task 9/10 在 0.5 cell 容差内无法达到 0 开放边/0 非流形，按 Spec §2.1.3 停止报告；升级到完整四棱柱闭合模块（方案 B）需用户另行确认。
