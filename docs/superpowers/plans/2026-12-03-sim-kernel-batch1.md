# CAMX 仿真内核批次 1（正确性闭环）实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让 Sim 内核具备多区间扫掠深度、显式单/多区间分类与 CPU 精确 fallback、结果校验、PBO 元数据/过期丢弃，以及可端到端执行的 `MotionSegmentProcessor`。

**Architecture:** 把 `SweepDepthResult` 从单区间 Bottom/Top 改为每射线多区间；GPU 只服务已证明单区间的段，其余走 CPU 逐位姿进入/离开交点配对与并集；orchestrator 串起插值→AABB→三向采样→校验→事务布尔→变化区域→Dirty Chunk。

**Tech Stack:** C++17（MSVC 2022 x64）、CMake + Visual Studio 17 2022 生成器、OpenGL（GPU 采样，可选）、自包含轻量测试（`tests/sim/test_runner.h`）。

**Spec:** `docs/superpowers/specs/2026-12-03-sim-kernel-completion-design.md`

## Global Constraints

- 仅修改 `src/Sim/` 与 `tests/sim/`；Sim 内核保持 Qt-free、OCCT-free、无第三方依赖（不引入 Eigen/OpenVDB）。
- 头文件包含约定：`#include "Sim/<目录>/<文件>.h"`；`src/Sim/CMakeLists.txt` 已提供 `src/` 根包含路径。
- 所有源文件 UTF-8；MSVC 需 `/utf-8`（现有 CMake 已加）。
- 不得删除测试或放宽容差来“修复”算法失败（方案 §19.20）。
- 规则 #7：不得存在“恒为单区间”的常量或静默填满 Bottom/Top 中间空隙的路径；多区间必须显式标记 fallback。
- 统一容差来自 `GeometryTolerance`，不得散落魔法数；新增阈值放入对应 `Config` 并给默认值。
- 构建/测试命令（x64）：
  - 配置：`"D:/Program Files/CMake/bin/cmake.exe" -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_PREFIX_PATH=D:/Qt/6.8.3/msvc2022_64 -DCAMX_WITH_OCCT=ON -DCAMX_BUILD_TESTS=ON`
  - 单目标：`"D:/Program Files/CMake/bin/cmake.exe" --build build --config Release --target test_sim_<name>`
  - 单测试：`build/tests/sim/Release/test_sim_<name>.exe`
  - 全量：`"D:/Program Files/CMake/bin/ctest.exe" --test-dir build -C Release --output-on-failure`
- 每个任务结束必须全量测试通过后提交；提交信息用 `feat(sim): ...`。
- 仓库索引当前已有旧 `src/Sim` 文件删除等大量已暂存变更。每个提交必须使用 `git commit --only -m "<msg>" -- <paths>`（而非 `git add && git commit`），确保只提交本任务路径。

## Review Focus

以下 5 类是方案隐含、但单任务测试容易漏掉的输入/失败模式；对应测试必须落在拥有该代码的任务里。

1. **带空隙的非凸/旋转扫掠**：一条射线穿过两个分离的扫掠区间时，结果必须是 2 个区间，不能合并成 1 个跨空隙区间 → Task 1 的 `test_sweep_depth_multi_interval`。
2. **过期回读结果**：GPU 提交后 Tri-Dexel 版本已前进，旧结果必须丢弃且不改变模型 → Task 4 的 `test_sweep_async` 过期用例。
3. **单方向校验失败**：三方向中任一方向结果非法时，模型必须完全不变（无部分提交）→ Task 3 的校验用例 + Task 6 的 orchestrator 拒绝路径。
4. **不闭合刀具网格**：fallback 遇到未配对的进入/离开不得猜造区间，只记 warning → Task 1 的配对告警用例。
5. **无实际材料变化**：变化射线为空时，版本/Chunk 行为必须明确（事务成功但无 dirty）→ Task 5/6 的空变化用例。

---

### Task 1: 多区间 `SweepDepthResult` 与 CPU 精确采样

**Files:**
- Modify: `src/Sim/Sweep/sweep_depth_result.h`（整体替换结构）
- Modify: `src/Sim/Sweep/sweep_depth_sampler.h`（Config 增加字段）
- Modify: `src/Sim/Sweep/sweep_depth_sampler.cpp`（改为多区间配对）
- Modify: `src/Sim/Sweep/analytic_sweep_depth_sampler.cpp`（改用 `bottomAt/topAt`，多区间跳过修正）
- Modify: `src/Sim/Sweep/sweep_gpu.h`（注释、构造函数接受 `const GeometryTolerance& tol = {}`；`complete` 签名后续任务再动）
- Modify: `src/Sim/Sweep/sweep_gpu.cpp`（读回后填区间）
- Modify: `src/Sim/Sweep/sweep_gpu_corrected.h/.cpp`（构造函数接受 tol；读回后填区间）
- Modify: `tests/sim/test_sweep_depth_sampler.cpp`、`test_analytic_sweep_depth.cpp`、`test_sweep_gpu.cpp`、`test_sweep_gpu_corrected.cpp`、`test_sweep_async.cpp`（迁移到新 API）
- Create: `tests/sim/test_sweep_depth_multi_interval.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `DexelIntervals`、`DexelGrid`、`ToolMesh`、`ToolPose`、`GeometryTolerance`。
- Produces:
  ```cpp
  struct SweepDepthResult {
      DexelAxis axis;
      int u0, v0, width, height;
      double uMin, vMin, du, dv;
      double depthMin, depthMax;
      std::vector<DexelIntervals> rays; // 行主序，size = width*height
      std::uint64_t motionSegmentId;
      std::uint64_t triDexelBaseVersion;
      bool singleIntervalVerified;
      bool fallbackUsed;
      std::string fallbackReason;
      std::vector<std::string> warnings;
      static constexpr double kNoDepth = 1e30;
      bool hasCoverage(int px, int py) const;
      const DexelIntervals& intervalsAt(int px, int py) const;
      double bottomAt(int px, int py) const; // 无覆盖返回 kNoDepth
      double topAt(int px, int py) const;    // 无覆盖返回 kNoDepth
      DexelGrid toSweepGrid(const DexelGrid& modelGrid, const GeometryTolerance& tol) const;
  };
  ```
  - `SweepDepthSampler::Config` 增加 `double hitClusterEpsilon = 1e-7; double tangentEpsilon = 1e-9;`
  - `SweepGpuSampler(const GeometryTolerance& tol = {})` 与 `SweepGpuCorrectedSampler(const GeometryTolerance& tol = {})` 保存 tol，用于 `minIntervalLength` 判定。

- [ ] **Step 1: 写失败测试 `test_sweep_depth_multi_interval.cpp`**

```cpp
// 两个分离的闭合盒体放在同一 ToolMesh 中；沿 +Z 的射线应得到两个区间。
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "test_runner.h"

#include <vector>

namespace {
using namespace camx::sim;

void addQuad(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    const std::uint32_t i = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.insert(m.vertices.end(), {a, b, c, d});
    m.triangles.push_back({i, i + 1, i + 2});
    m.triangles.push_back({i, i + 2, i + 3});
}

// 外向绕序的轴对齐盒体。
void addBox(TriMesh& m, const Vec3& lo, const Vec3& hi) {
    const Vec3 p000{lo.x, lo.y, lo.z}, p100{hi.x, lo.y, lo.z};
    const Vec3 p010{lo.x, hi.y, lo.z}, p110{hi.x, hi.y, lo.z};
    const Vec3 p001{lo.x, lo.y, hi.z}, p101{hi.x, lo.y, hi.z};
    const Vec3 p011{lo.x, hi.y, hi.z}, p111{hi.x, hi.y, hi.z};
    addQuad(m, p000, p010, p011, p001); // -X
    addQuad(m, p100, p101, p111, p110); // +X
    addQuad(m, p000, p001, p101, p100); // -Y
    addQuad(m, p010, p110, p111, p011); // +Y
    addQuad(m, p000, p100, p110, p010); // -Z
    addQuad(m, p001, p011, p111, p101); // +Z
}
} // namespace

int main() {
    using namespace camx::sim;
    TriMesh mesh;
    addBox(mesh, {-1, -1, 0}, {1, 1, 1});
    addBox(mesh, {-1, -1, 2}, {1, 1, 3});
    ToolMesh tool;
    tool.mesh = mesh;
    tool.bounds = mesh.boundingBox();
    tool.vertexSegmentId.assign(mesh.vertices.size(), 0);

    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    DexelGrid grid;
    grid.configure(3, 3, 0.0, 0.0, 1.0, 1.0);
    const Aabb swept{{-1, -1, 0}, {1, 1, 3}};
    const SweepDepthResult r =
        SweepDepthSampler(GeometryTolerance{}).sample(DexelAxis::Z, grid, swept, tool, poses);

    const DexelIntervals& iv = r.intervalsAt(0, 0);
    CHECK(iv.size() == 2);
    CHECK_NEAR(iv[0].begin, 0.0, 1e-9);
    CHECK_NEAR(iv[0].end, 1.0, 1e-9);
    CHECK_NEAR(iv[1].begin, 2.0, 1e-9);
    CHECK_NEAR(iv[1].end, 3.0, 1e-9);
    CHECK(!r.hasCoverage(2, 2));

    const DexelGrid sweepGrid = r.toSweepGrid(grid, GeometryTolerance{});
    CHECK(sweepGrid.ray(0, 0).size() == 2);

    // 不闭合网格：删除 +Z 顶面后，本应配对的离开缺失，必须只产生 warning，不猜测区间。
    TriMesh open;
    addBox(open, {-1, -1, 0}, {1, 1, 1});
    open.triangles.resize(open.triangles.size() - 2);
    ToolMesh openTool;
    openTool.mesh = open;
    openTool.bounds = open.boundingBox();
    const SweepDepthResult ro =
        SweepDepthSampler(GeometryTolerance{}).sample(DexelAxis::Z, grid, swept, openTool, poses);
    CHECK(!ro.warnings.empty());
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册测试并确认失败**

在 `tests/sim/CMakeLists.txt` 增加 `test_sim_sweep_depth_multi_interval`（与其它 target 同构，加入 MSVC `/utf-8` 列表和 `add_test`）。
运行：`cmake --build build --config Release --target test_sim_sweep_depth_multi_interval`
Expected: 编译失败，`SweepDepthResult` 无 `rays/intervalsAt/toSweepGrid` 新实现。

- [ ] **Step 3: 实现新 `SweepDepthResult`**

在 `sweep_depth_result.h` 中按 Interfaces 定义字段与内联函数：
- `hasCoverage`：索引有效且 `!rays[idx].empty()`。
- `intervalsAt`：越界返回静态空 `DexelIntervals`。
- `bottomAt/topAt`：无覆盖返回 `kNoDepth`；否则取所有区间 begin 的最小 / end 的最大。
- `toSweepGrid`：按 `modelGrid` 配置新网格，遍历 ROI 把 `rays[idx]` 整体 `sortAndMerge` 后复制到 `g.ray(u0+px, v0+py)`。
- 构造函数不预分配；采样器负责 `rays.assign(width*height, {})`。

- [ ] **Step 4: 实现 CPU 多区间采样**

改写 `SweepDepthSampler::sample`：
- 结果初始化 `rays.assign(roi.width*roi.height, {})`，并填 `uMin/vMin/du/dv/depthMin/depthMax`。
- 每条射线、每个位姿：收集命中 `(depth, entering)`，其中 `entering = (n_world·rayDir < 0)`；`|n_world·rayDir| <= tangentEpsilon` 丢弃。
- 命中按深度排序，`hitClusterEpsilon` 内聚簇；簇内混有进入/离开则丢弃（相切/共享边），否则取簇朝向。
- 配对规则：未开区间遇进入 → 开；开区间遇离开 → 关闭并推入区间；重复进入/离开忽略。
- 单位姿区间 `sortAndMerge(poseIntervals, tol.intervalMergeEpsilon)`；跨位姿合并后再 `sortAndMerge`。
- 未配对的进入/离开计数，若 >0 追加 warning（`"N unbalanced crossings..."`），不补区间。
- 计算法向：用三角形局部叉积，经 `pose.toolToWorld.transformDirection` 变换。

- [ ] **Step 5: 迁移解析修正采样器**

`analytic_sweep_depth_sampler.cpp`：种子改为 `res.bottomAt(px,py)` / `res.topAt(px,py)`；若该射线 `intervalsAt(...).size() != 1`，跳过修正并计数；结束时若有跳过，追加一条 warning `"analytic correction skipped on N multi-interval rays"`。修正后把该射线替换为单区间 `{{bestB,bestT}}`。

- [ ] **Step 6: 迁移 GPU 采样器**

`sweep_gpu.cpp` 与 `sweep_gpu_corrected.cpp`：
- 初始化 `result.rays.assign(npix, {})`，填采样参数与深度范围。
- 读回后逐像素：`b < sentinel/2 && t < sentinel/2 && t - b > tol_.minIntervalLength` → `rays[i].push_back({b,t})`；只有一个哨兵 → 追加 warning。
- 删除 `bottom/top.assign(...)` 与数组写入。
- `sweep_gpu.h` 顶部注释改为“结果为空射线表示无覆盖”。

- [ ] **Step 7: 迁移既有测试**

- `test_sweep_depth_sampler.cpp`：`r.bottom[i]` → `r.bottomAt(px,py)`，`r.top[i]` → `r.topAt(px,py)`；`rayIndex` 保留。
- `test_analytic_sweep_depth.cpp`、`test_sweep_gpu.cpp`、`test_sweep_gpu_corrected.cpp`、`test_sweep_async.cpp`：同样替换；覆盖判断继续用 `hasCoverage`。
- `test_sweep_depth_sampler.cpp` 中 `toSweepGrid` 的期望改为区间数/端点断言。

- [ ] **Step 8: 构建并运行全部测试**

运行：`cmake --build build --config Release`，然后 `ctest --test-dir build -C Release --output-on-failure`
Expected: 17 个测试全部 PASS（16 旧 + 1 新）。

- [ ] **Step 9: 提交**

```bash
git commit --only -m "feat(sim): multi-interval sweep depth result and CPU exact sampler" -- src/Sim/Sweep tests/sim
```

---

### Task 2: 单/多区间分类器

**Files:**
- Create: `src/Sim/Sweep/sweep_interval_classifier.h`
- Create: `src/Sim/Sweep/sweep_interval_classifier.cpp`
- Create: `tests/sim/test_sweep_interval_classifier.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `ToolProfile`、`ProfileSegment`、`ToolPose`、`buildGeneratrix(profile, arcSubdiv)`。
- Produces:
  ```cpp
  struct SweepIntervalAnalysis {
      bool singleIntervalProven = false;
      bool profileConvex = false;
      bool orientationConstant = false;
      std::string reason;
  };
  bool isProfileConvex(const ToolProfile& profile, double turnTolerance = 1e-9);
  SweepIntervalAnalysis analyzeSweepIntervals(const ToolProfile& profile,
                                              const std::vector<ToolPose>& poses,
                                              double angleEpsilon = 1e-6);
  ```

- [ ] **Step 1: 写失败测试**

```cpp
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Tool/tool_factory.h"
#include "test_runner.h"

int main() {
    using namespace camx::sim;
    CHECK(isProfileConvex(makeFlatEndProfile(10, 20)));
    CHECK(isProfileConvex(makeBallEndProfile(10, 20)));
    CHECK(isProfileConvex(makeCornerRadiusProfile(10, 2, 20)));
    CHECK(isProfileConvex(makeTaperProfile(2, 10, 10, 20)));
    CHECK(isProfileConvex(makeTaperCornerProfile(4, 2, 10, 10, 20)));

    // T 型槽：侧面内凹，母线非凸。
    ToolProfile tslot;
    tslot.segments.push_back(ProfileSegment::line(0, 0, 0, 5, 0));
    tslot.segments.push_back(ProfileSegment::line(1, 5, 0, 5, 2));
    tslot.segments.push_back(ProfileSegment::line(2, 5, 2, 2, 2));
    tslot.segments.push_back(ProfileSegment::line(3, 2, 2, 2, 4));
    tslot.segments.push_back(ProfileSegment::line(4, 2, 4, 0, 4));
    CHECK(!isProfileConvex(tslot));

    const auto p = makeFlatEndProfile(10, 20);
    const std::vector<ToolPose> still{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const auto a = analyzeSweepIntervals(p, still);
    CHECK(a.profileConvex);
    CHECK(a.orientationConstant);
    CHECK(a.singleIntervalProven);

    const std::vector<ToolPose> tilted{makeToolPose({0, 0, 0}, {0, 0, 1}),
                                       makeToolPose({0, 0, 0}, {1, 0, 0})};
    const auto b = analyzeSweepIntervals(p, tilted);
    CHECK(!b.orientationConstant);
    CHECK(!b.singleIntervalProven);
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 运行确认失败**

Expected: 编译失败（头文件不存在）。

- [ ] **Step 3: 实现凸性判定**

`isProfileConvex`：用 `buildGeneratrix(profile, 128)` 取点列；追加轴闭合点 `(0,last.z)` 与 `(0,first.z)`（若首/尾不在轴上也追加）；计算有符号面积，统一为正向绕序；对相邻三点叉积 `(p1-p0)×(p2-p1)` 的 z 分量，若 `< -turnTolerance` 返回 false；任一点半径 `< -turnTolerance` 返回 false。退化（<3 点）返回 false。

- [ ] **Step 4: 实现分类**

`analyzeSweepIntervals`：`profileConvex = isProfileConvex(profile)`；`orientationConstant` = 所有 `pose.toolAxis` 与首姿态夹角 `acos(clamp(dot)) <= angleEpsilon`；`singleIntervalProven = profileConvex && orientationConstant && !poses.empty()`；`reason` 填第一个失败原因（`"non-convex profile"` / `"rotational motion"` / `"empty pose set"`）。

- [ ] **Step 5: 注册、构建、运行**

加入两个 CMakeLists；运行该测试通过；再跑全量。

- [ ] **Step 6: 提交**

```bash
git commit --only -m "feat(sim): explicit single/multi-interval sweep classifier" -- src/Sim/Sweep/sweep_interval_classifier.h src/Sim/Sweep/sweep_interval_classifier.cpp tests/sim/test_sweep_interval_classifier.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
```

---

### Task 3: 扫掠结果校验

**Files:**
- Create: `src/Sim/Sweep/sweep_result_validation.h`
- Create: `src/Sim/Sweep/sweep_result_validation.cpp`
- Create: `tests/sim/test_sweep_result_validation.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SweepDepthResult`、`DexelGrid`、`GeometryTolerance`、`validateIntervals`。
- Produces:
  ```cpp
  struct SweepValidationReport {
      bool ok = true;
      std::vector<std::string> errors;
      std::vector<std::string> warnings;
      std::size_t coveredRays = 0;
      std::size_t maxIntervalsPerRay = 0;
  };
  SweepValidationReport validateSweepDepthResult(
      const SweepDepthResult& result, const DexelGrid& modelGrid,
      std::uint64_t currentTriDexelVersion, const GeometryTolerance& tol);
  ```

- [ ] **Step 1: 写失败测试**

构造结果 `r`：`axis=Z`、`u0=v0=0`、`width=height=2`、`uMin=vMin=0`、`du=dv=1`、`depthMin=0`、`depthMax=10`、`rays` 4 个空、`triDexelBaseVersion=7`。用例：
1. 合法单区间 `{{1,2}}`，版本 7 → `ok`。
2. 版本 8 → `ok=false`，errors 非空。
3. 区间乱序 `{{3,4},{1,2}}` → error。
4. 区间重叠 `{{1,3},{2,4}}` → error。
5. `begin >= end` → error。
6. 端点 `{-1,2}` 超出 `depthMin` → error。
7. `singleIntervalVerified=true` 且某射线 2 个区间 → error。
8. `rays.size() != width*height` → error。
9. 统计：两条覆盖射线、最大区间数 2。

- [ ] **Step 2: 运行确认失败**

Expected: 编译失败（头文件不存在）。

- [ ] **Step 3: 实现校验器**

逐项检查 Interfaces 与设计 §8；错误写入 `errors`，`ok = errors.empty()`；多区间但未标记 fallback 写 warning。使用 `std::isfinite`、`validateIntervals` 与 `tol.intervalMergeEpsilon`。

- [ ] **Step 4: 注册、构建、运行**

该测试通过；全量通过。

- [ ] **Step 5: 提交**

```bash
git commit --only -m "feat(sim): validate sweep depth results before boolean transaction" -- src/Sim/Sweep/sweep_result_validation.h src/Sim/Sweep/sweep_result_validation.cpp tests/sim/test_sweep_result_validation.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
```

---

### Task 4: GPU 提交元数据与过期结果丢弃

**Files:**
- Modify: `src/Sim/Sweep/sweep_gpu.h`（新增 `#include <optional>`、`SweepSubmitInfo`、新 `complete` 签名）
- Modify: `src/Sim/Sweep/sweep_gpu.cpp`
- Modify: `src/Sim/Sweep/sweep_gpu_corrected.h`、`src/Sim/Sweep/sweep_gpu_corrected.cpp`
- Modify: `tests/sim/test_sweep_async.cpp`、`tests/sim/test_sweep_gpu_corrected.cpp`

**Interfaces:**
- Consumes: Task 1 的 `SweepDepthResult` 元数据字段。
- Produces:
  ```cpp
  struct SweepSubmitInfo {
      std::uint64_t motionSegmentId = 0;
      std::uint64_t triDexelBaseVersion = 0;
  };
  // SweepGpuSampler
  SweepDepthResult sample(..., const SweepSubmitInfo& info = {});
  SweepAsync submit(..., const SweepSubmitInfo& info = {});
  bool complete(SweepAsync& async, std::uint64_t timeoutNanos = ~0ull,
                std::optional<std::uint64_t> currentTriDexelVersion = std::nullopt);
  // SweepGpuCorrectedSampler
  SweepDepthResult sample(..., const SweepSubmitInfo& info = {});
  ```
- 签名末尾追加默认参数，保持现有调用可编译。

- [ ] **Step 1: 写失败测试（追加到 `test_sweep_async.cpp`）**

构造一个正常 GPU 提交（沿用现有用例的刀具/网格），传入 `SweepSubmitInfo{42, 7}`：
- `complete(a, ~0ull, 8)` → false 且 `a.result.rays` 全空、warnings 非空。
- 再提交一次，`complete(b, ~0ull, 7)` → true 且与 `sample()` 结果一致。
- 断言 `result.motionSegmentId == 42`、`triDexelBaseVersion == 7`。
若 GPU 不可用，测试保持现有跳过策略（`available()` 为 false 时只验证无崩溃）。

- [ ] **Step 2: 运行确认失败**

Expected: 编译失败（`SweepSubmitInfo` / `complete` 新签名不存在）。

- [ ] **Step 3: 实现元数据与过期判定**

- `submit`/`sample` 把 `info` 写入 `result.motionSegmentId/triDexelBaseVersion`；同时填 `uMin/vMin/du/dv/depthMin/depthMax`（Task 1 已做）。
- `complete` 读回成功后，若传入了 `currentTriDexelVersion` 且不等于 `result.triDexelBaseVersion`：`result.rays.assign(npix, {})`、追加 `"stale readback discarded"`、返回 false。
- 修正采样器同步路径也填元数据。

- [ ] **Step 4: 构建运行**

`test_sim_sweep_async`、`test_sim_sweep_gpu_corrected` 通过；全量通过。

- [ ] **Step 5: 提交**

```bash
git commit --only -m "feat(sim): sweep readback metadata and stale-result discard" -- src/Sim/Sweep tests/sim/test_sweep_async.cpp tests/sim/test_sweep_gpu_corrected.cpp
```

---

### Task 5: 变化区域 helper

**Files:**
- Create: `src/Sim/Dexel/changed_region.h`
- Create: `src/Sim/Dexel/changed_region.cpp`
- Create: `tests/sim/test_changed_region.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `TriDexelModel`、`ChangedDexelRay`、`chunk_mapping.h` 的 `axisDepthExtent`/`changedRayWorldAabb`。
- Produces: `Aabb computeChangedRegion(const TriDexelModel& model, const std::vector<ChangedDexelRay>& rays);`
  - 每个方向只扫描一次深度范围；对每条变化射线取 `changedRayWorldAabb` 并并集；空输入/无材料返回空盒（`min > max`）。

- [ ] **Step 1: 写失败测试**

构造 3 方向均为 `[0,10]³` 的实心模型（每方向网格 2×2，uMin/vMin=0，du=dv=5，所有射线 `{{0,10}}`）：
- 传入一条 Z 向射线 `{Z,0,0}`，期望 AABB 包含 `(x∈[-5,5], y∈[-5,5], z∈[0,10])`（由 `changedRayWorldAabb` 的 ±du/±dv 扩展定义）。
- 空射线列表 → 空盒。
- 对比手工调用 `changedRayWorldAabb` 的结果完全一致。

- [ ] **Step 2: 运行确认失败**（头文件不存在）。

- [ ] **Step 3: 实现并注册**

按 Interfaces 实现；加入 CMake。

- [ ] **Step 4: 构建运行该测试与全量。**

- [ ] **Step 5: 提交**

```bash
git commit --only -m "feat(sim): compute changed region from changed dexel rays" -- src/Sim/Dexel/changed_region.h src/Sim/Dexel/changed_region.cpp tests/sim/test_changed_region.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
```

---

### Task 6: `MotionSegmentProcessor` orchestrator

**Files:**
- Create: `src/Sim/Pipeline/motion_segment_types.h`
- Create: `src/Sim/Pipeline/motion_segment_processor.h`
- Create: `src/Sim/Pipeline/motion_segment_processor.cpp`
- Create: `tests/sim/test_motion_segment_processor.cpp`
- Modify: `src/Sim/CMakeLists.txt`、`tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1–5 的产物；`ToolPoseInterpolator`、`computeSweptAabb`、`SweepGpuSampler`、`SweepGpuCorrectedSampler`、`SweepDepthSampler`、`TriDexelBoolean`、`ChunkManager::markDirty`、`triDexelModelAabb`、`computeChangedRegion`。
- Produces（类型见设计 §9）：
  ```cpp
  enum class MotionSegmentStatus { NoInteraction, Applied, Rejected, Error };
  struct MotionSegmentOptions {
      InterpolationConfig interpolation;
      double sweptAabbMargin = 0.0;
      bool useGpu = true;
      bool preferAnalyticCorrection = true;
      double roiMargin = 1e-3;
  };
  struct MotionSegmentStats { /* 设计 §9 的字段 */ };
  struct MotionSegmentResult { /* 设计 §9 的字段 */ };
  class MotionSegmentProcessor {
  public:
      explicit MotionSegmentProcessor(const GeometryTolerance& tol = {},
                                      const MotionSegmentOptions& options = {});
      MotionSegmentResult process(TriDexelModel& model, const ToolProfile& profile,
                                  const ToolMesh& tool, const ToolPose& start,
                                  const ToolPose& end, std::uint64_t segmentId,
                                  ChunkManager* chunks = nullptr);
      MotionSegmentResult applySweepResults(TriDexelModel& model,
                                            const std::array<SweepDepthResult, 3>& results,
                                            std::uint64_t segmentId,
                                            ChunkManager* chunks = nullptr);
      bool gpuAvailable();
  };
  ```

- [ ] **Step 1: 写失败测试**

本地 helper：`makeSolidCube(double lo, double hi, double step)` 构造三方向实心 `TriDexelModel`（可参考 `tests/sim/test_chunk_manager.cpp` 的 `buildGrid/makeModel`，但本文件内自包含）。

用例：
1. **开槽**：立方体 `[0,20]³`，平底刀 `makeFlatEndProfile(6,20)`，`start=makeToolPose({10,10,15},{0,0,1})`，`end=makeToolPose({12,10,15},{0,0,1})`，`options.useGpu=false`，`chunks=nullptr`。期望：`Applied`、`afterVersion == beforeVersion+1`、`changedRays` 非空、`changedRegion` 与 `[0,20]³` 相交、`stats.fallback` 三方向为 true（因为 useGpu=false）。
2. **无交互**：刀具在 `(100,100,100)` → `NoInteraction`、version 不变。
3. **五轴 fallback**：`start` 轴 `{0,0,1}`、`end` 轴 `{1,0,0}`，`useGpu=true` → `Applied` 且三方向 `fallback` 为 true。
4. **Dirty Chunk**：用例 1 传入 `ChunkManager`（`chunkSize=8`），process 后 `consumeDirtyChunks()` 非空。
5. **校验拒绝**：用 `applySweepResults` 直接注入非法结果。先用 CPU 采样器为三方向各生成一个合法结果，把其中 X 方向的 `triDexelBaseVersion` 改为 `model.version - 1`，调用 `applySweepResults` → `Rejected`，且三方向区间与 version 全部保持不变。

- [ ] **Step 2: 运行确认失败**（头文件不存在）。

- [ ] **Step 3: 实现类型与采样阶段**

按设计 §9 定义 `motion_segment_types.h`；实现 `process` 的前半段：插值 → `computeSweptAabb` → 与 `triDexelModelAabb` 求交（空 → `NoInteraction`）→ 分类 → 三向采样。GPU 采样器用 `std::unique_ptr` 惰性创建；采样选择：
- `analysis.singleIntervalProven && options.useGpu`：优先修正采样器（`available()`、`profile.segments.size()<=8`、`poses.size()<=64`），否则基础 GPU 采样器；GPU 结果为空或校验失败 → CPU fallback。
- 其它情况：CPU 采样器，`fallbackUsed=true`。
每个方向结果填 `motionSegmentId/baseVersion`。用 `std::chrono::steady_clock` 填采样阶段 stats。

- [ ] **Step 4: 实现事务阶段 `applySweepResults`**

三方向逐项 `validateSweepDepthResult`；任一 `!ok` → `Rejected`（model 不变）。通过后构造 `TriDexelModel sweepModel` 并调用 `TriDexelBoolean::subtract`；成功后 `computeChangedRegion`、`markDirty`、填写 changedRays/changedRegion/stats/afterVersion。`process` 末尾转调该方法。

- [ ] **Step 5: 注册、构建、运行该测试与全量。**

- [ ] **Step 6: 提交**

```bash
git commit --only -m "feat(sim): end-to-end motion segment processor" -- src/Sim/Pipeline tests/sim/test_motion_segment_processor.cpp src/Sim/CMakeLists.txt tests/sim/CMakeLists.txt
```

---

### Task 7: X/Y/Z 三方向覆盖与批次 1 收尾

**Files:**
- Create: `tests/sim/test_sweep_axis_xyz.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `SweepDepthSampler`、`SweepGpuSampler`、`makeFlatEndProfile`、`revolveProfile`。

- [ ] **Step 1: 写测试**

平底刀 D=10、L=20、单姿态 `makeToolPose({0,0,0},{0,0,1})`：
- **Z**：网格 u=X、v=Y，`uMin=vMin=-5, du=dv=1, 11×11`；射线 `(x=0,y=0)` → 区间 `[0,20]`。
- **X**：网格 u=Y、v=Z，`uMin=-5, vMin=0, du=dv=1, 11×21`；射线 `(y=0,z=5)` → 区间 `[-5,5]`。
- **Y**：网格 u=X、v=Z，`uMin=-5, vMin=0, du=dv=1, 11×21`；射线 `(x=0,z=5)` → 区间 `[-5,5]`。
- 对每个方向再用 `SweepGpuSampler`（若 `available()`）采样并与 CPU 逐像素比较（覆盖一致、`bottomAt/topAt` 误差 ≤ 1e-3）。

提供 helper：按世界坐标经 `axisProjection(axis)` 得到 `u,v`，再 `px = u - result.u0`、`py = v - result.v0` 定位 ROI 索引（不要假设 u0/v0 为 0）。

- [ ] **Step 2: 运行确认失败**（测试未注册/编译失败）。

- [ ] **Step 3: 注册并通过。**

- [ ] **Step 4: 全量测试**

运行 `ctest --test-dir build -C Release --output-on-failure`
Expected: 22 个测试全部 PASS（16 旧 + 6 新）。

- [ ] **Step 5: 更新设计文档验收清单并提交**

勾选设计 §19 中已完成的条目（批次 1 部分）。

```bash
git commit --only -m "test(sim): X/Y/Z sweep sampling coverage for batch 1" -- tests/sim/test_sweep_axis_xyz.cpp tests/sim/CMakeLists.txt docs/superpowers/specs/2026-12-03-sim-kernel-completion-design.md
```

---

## 批次 2/3 说明

批次 2（`AsyncChunkBuilder` worker 池、X/Y/多姿态/刀具类型测试）与批次 3（instancing+SSBO、多段批处理、Chunk 尺寸基准、误差报告、部分重叠面）在本计划完成后各自单独成计划，避免一个计划跨太多子系统。设计文档 §11–§16 已给出接口与验收点。
