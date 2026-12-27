# 三轴铣正方形（平底刀）演示 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在「仿真」页新增固定的方形环槽铣削案例：Φ6 平底刀沿边长 30 的正方形走一圈，中心保留方形岛。

**Architecture:** 沿用「平底刀铣圆」链路：`Sim/Demo` 场景定义 → `SimulationController` worker 逐段调用 `MotionSegmentProcessor` → Ribbon 按钮 → 视口/回放。扫掠体按 4 条边分别构建再合并，避免 90° 转角导致整条包络回退。

**Tech Stack:** C++17、Qt 6 Quick/QML、Tri-Dexel 仿真内核、CMake。

**Spec:** `docs/superpowers/specs/2026-12-10-square-ring-demo-design.md`

## Global Constraints

- 毛坯 `[0,100]×[0,60]×[0,20]`；路径为正方形，中心 (50,30)、边长 30，四角 (35,15)/(65,15)/(65,45)/(35,45)。
- 刀具 Φ6 平底刀、长 20；刀尖 z=18；刀轴 +Z；每边 12 段，共 48 段 / 49 个位姿，首尾重合于 (35,15)。
- 走向逆时针：(35,15) → (65,15) → (65,45) → (35,45) → (35,15)。
- Sim 内核保持 Qt-free / OCCT-free；include 约定 `#include "Sim/..."`、`#include "Gui/..."`。
- 构建：`cmake --build build --config Release --target CAMX`；测试：`ctest --test-dir build -C Release --output-on-failure`。
- **不自动创建 git 提交；Commit 步骤只在用户明确要求时执行。**

## Review Focus

- **闭合起止角**：最后一帧必须回到 (35,15)，否则起点角会有缺口 → Task 1 测试断言首尾坐标。
- **90° 转角**：转角由刀半径自然形成圆角，不得出现漏切或凸刺 → Task 1 测试在角点/距角 2/距角 4 处探测。
- **四条边的槽宽 = 刀径 6**：沿每条边法向 ±2 已切、±4 未切 → Task 1 测试四边分别探测。
- **中心方岛完整**：中心及岛内点保持 z=20 → Task 1 测试 (50,30)/(40,20)/(60,40)。
- **总段数与分发**：进度必须是 48 段，Ribbon 动作名与 `Q_INVOKABLE` 一致 → Task 2 映射 + Task 3 手动验证。

---

### Task 1: 场景构造器 + 集成测试

**Files:**
- Modify: `src/Sim/Demo/three_axis_demo.h`（`FlatCircleDemo` 声明之后）
- Modify: `src/Sim/Demo/three_axis_demo.cpp`（`buildFlatCircleDemo` 之后）
- Create: `tests/sim/test_square_ring_demo.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `RectangularStockSpec`、`TriDexelModel`、`DemoOperation`、`makeToolPose`、`makeFlatEndProfile`、`makeSolidStock`。
- Produces:
  ```cpp
  struct SquareRingDemo {
      RectangularStockSpec spec;
      TriDexelModel stock;
      DemoOperation op;
  };
  SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide = 12);
  ```

- [ ] **Step 1: 写失败测试**

新建 `tests/sim/test_square_ring_demo.cpp`：

```cpp
// 三轴方形环槽(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿中心 (50,30)、边长 30 的正方形走一圈,
// 刀尖 z=18(切深 2 mm),刀轴 +Z,每边 12 段、共 48 段。
// 验证:闭合位姿、逐段 Applied、四边槽底 z=18、槽宽=刀径、中心岛完整、四角圆角。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace {

using namespace camx::sim;

struct Probe {
    bool hit = false;
    double top = 0.0;
};

Probe probeZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return {};
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return {};
    const DexelIntervals& ray = grid.ray(u, v);
    if (ray.empty()) return {};
    return {true, ray.back().end};
}

double perimeterDist(double x, double y) {
    return std::max(std::fabs(x - 50.0), std::fabs(y - 30.0));
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kHalf = 15.0;   // 边长 30
    constexpr double kCutZ = 18.0;
    constexpr double kTopZ = 20.0;
    constexpr int kPerSide = 12;
    constexpr int kSegments = 4 * kPerSide;

    SquareRingDemo demo = buildSquareRingDemo(kStep, kPerSide);

    // ---- 场景与位姿:48 段 => 49 点,全部在正方形周界上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), kHalf, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, 35.0, 1e-9);
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, 15.0, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, 35.0, 1e-9);  // 闭合
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, 15.0, 1e-9);

    // ---- 逐段切削:全部 Applied,走连续扫掠 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    MotionSegmentProcessor proc(GeometryTolerance{}, opts);

    const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
    double maxR = 0.0; // Φ6
    for (const Vec3& v : tool.mesh.vertices)
        maxR = std::max(maxR, std::hypot(v.x, v.y));
    CHECK_NEAR(maxR, 3.0, 1e-6);

    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(demo.stock, demo.op.profile, tool, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 四边槽底:各边中点与沿边采样均为 z=18 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock.zGrid, x, 15.0); // 下边
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double y : {20.0, 25.0, 30.0, 35.0, 40.0}) {
        const Probe right = probeZ(demo.stock.zGrid, 65.0, y);
        CHECK(right.hit);
        CHECK_NEAR(right.top, kCutZ, 0.06);
        const Probe left = probeZ(demo.stock.zGrid, 35.0, y);
        CHECK(left.hit);
        CHECK_NEAR(left.top, kCutZ, 0.06);
        const Probe top = probeZ(demo.stock.zGrid, 35.0 + (y - 20.0), 45.0);
        CHECK(top.hit);
        CHECK_NEAR(top.top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6:四边法向偏移 2 已切、偏移 4 未切 ----
    for (double v : {17.0, 13.0})  // 下边 y=15 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kCutZ, 0.06);
    for (double v : {19.0, 11.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {43.0, 47.0})  // 上边 y=45 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kCutZ, 0.06);
    for (double v : {41.0, 49.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {37.0, 33.0})  // 左边 x=35 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kCutZ, 0.06);
    for (double v : {39.0, 31.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kTopZ, 1e-9);
    for (double v : {63.0, 67.0})  // 右边 x=65 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kCutZ, 0.06);
    for (double v : {61.0, 69.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kTopZ, 1e-9);

    // ---- 中心方岛完整 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 40.0, 20.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 60.0, 40.0).top, kTopZ, 1e-9);

    // ---- 转角:角点已切,距边 2 已切,距边 4 未切(圆角半径=刀半径) ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 35.0, 15.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 33.0, 13.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 31.0, 11.0).top, kTopZ, 1e-9);

    // ---- 分边扫掠:每条边的连续包络可用,不触发离散回退 ----
    for (int k = 0; k < 4; ++k) {
        std::vector<ToolPose> side(demo.op.poses.begin() + k * kPerSide,
                                   demo.op.poses.begin() + (k + 1) * kPerSide + 1);
        const SweptVolumeMesh sv = SweptVolumeBuilder().build(demo.op.profile, side);
        CHECK(!sv.fallbackRecommended);
        CHECK(!sv.mesh.triangles.empty());
    }

    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册测试并确认失败**

`tests/sim/CMakeLists.txt` 在 `test_sim_flat_circle_demo` 之后加：

```cmake
add_executable(test_sim_square_ring_demo
    test_square_ring_demo.cpp
)
target_link_libraries(test_sim_square_ring_demo PRIVATE camx_sim)
```

加入 MSVC `/utf-8` 的 `foreach(t ...)` 列表，并加：

```cmake
add_test(NAME sim.square_ring_demo COMMAND test_sim_square_ring_demo)
```

Run: `cmake --build build --config Release --target test_sim_square_ring_demo`
Expected: 编译失败，`SquareRingDemo` / `buildSquareRingDemo` 未声明。

- [ ] **Step 3: 实现 `SquareRingDemo` 与 `buildSquareRingDemo`**

`src/Sim/Demo/three_axis_demo.h` 在 `buildFlatCircleDemo` 声明之后加：

```cpp
// 三轴方形环槽演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿中心 (50,30)、边长 30 的正方形走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,每边 segmentsPerSide 段,首尾重合。
// 结果:方形环槽槽底 z=18,中心方岛与外圈保持 z=20。
struct SquareRingDemo {
    RectangularStockSpec spec;
    TriDexelModel stock;
    DemoOperation op;
};

SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide = 12);
```

`src/Sim/Demo/three_axis_demo.cpp` 在 `buildFlatCircleDemo` 之后加：

```cpp
SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide)
{
    SquareRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const Vec3 corners[4] = {{35.0, 15.0, kCutTipZ}, {65.0, 15.0, kCutTipZ},
                             {65.0, 45.0, kCutTipZ}, {35.0, 45.0, kCutTipZ}};

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(4 * n) + 1);
    // 四条边:每条边从角点出发,不含终点角(由下一条边/闭合点提供)。
    for (int k = 0; k < 4; ++k) {
        const Vec3& a = corners[k];
        const Vec3& b = corners[(k + 1) % 4];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            demo.op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, kCutTipZ}, toolAxis));
        }
    }
    demo.op.poses.push_back(makeToolPose(corners[0], toolAxis)); // 闭合
    return demo;
}
```

- [ ] **Step 4: 构建并运行测试**

Run: `cmake --build build --config Release --target test_sim_square_ring_demo`
Run: `build/tests/sim/Release/test_sim_square_ring_demo.exe`
Expected: `... checks, 0 failures`，退出码 0。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Sim/Demo/three_axis_demo.h src/Sim/Demo/three_axis_demo.cpp \
        tests/sim/test_square_ring_demo.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add three-axis square ring milling demo scene"
```

---

### Task 2: SimulationController 场景与 worker

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`

**Interfaces:**
- Consumes: `camx::sim::SquareRingDemo buildSquareRingDemo(double, int)`（Task 1）；现有 `startScenario`、`runWorkerFlatCircle`、`post*` 投递函数。
- Produces:
  ```cpp
  Q_INVOKABLE void runSquareRingDemo();
  void runWorkerSquareRing(std::uint64_t generation, double dexelStep, bool finalOnly);
  enum class Scenario { FiveAxisS, ThreeAxisTwoLines, BallHole, FlatCircle, SquareRing };
  ```

- [ ] **Step 1: 头文件声明**

`SimulationController.h` 在 `runFlatCircleDemo()` 之后加：

```cpp
    // 启动三轴方形环槽铣削测试:Φ6 平底刀沿边长 30 的正方形走一圈,切深 2 mm。
    Q_INVOKABLE void runSquareRingDemo();
```

更新类首注释的场景列表。`Scenario` 枚举追加 `SquareRing`。在 `runWorkerFlatCircle` 之后加：

```cpp
    void runWorkerSquareRing(std::uint64_t generation, double dexelStep, bool finalOnly);
```

- [ ] **Step 2: 常量与分发**

`SimulationController.cpp` 匿名命名空间加 `constexpr int kSquareRingSegmentsPerSide = 12;` 与 `constexpr int kSquareRingSegments = 4 * kSquareRingSegmentsPerSide;`。

在 `runFlatCircleDemo()` 之后加：

```cpp
void SimulationController::runSquareRingDemo()
{
    startScenario(Scenario::SquareRing);
}
```

修改 `startScenario`：`m_totalSteps` 对 `SquareRing` 取 `kSquareRingSegments`，初始状态文本 `QStringLiteral("准备三轴铣方仿真…")`，线程分发到 `runWorkerSquareRing`。

- [ ] **Step 3: 实现 `runWorkerSquareRing`**

结构照搬 `runWorkerFlatCircle`，按下表替换差异：

| 项 | 值 |
|---|---|
| 场景 | `buildSquareRingDemo(dexelStep, kSquareRingSegmentsPerSide)` |
| 进度文本 | `"三轴铣方：第 %1/%2 段…"`，总段数 `kSquareRingSegments` |
| 完成文本 | `"三轴铣方完成：Φ6 平底刀，正方形边长 30、中心 (50,30)、切深 2 mm，%1 段，最终版本 v%2"` |
| 扫掠体 | 按 4 条边分别构建后合并（见下） |
| 其余 | 与 `runWorkerFlatCircle` 相同（chunk 重建、逐段帧、回放、finalOnly、暂停/失败文本） |

扫掠体构建：对 `k = 0..3` 取该边位姿 `poses[k*n .. k*n+n]`（n=`kSquareRingSegmentsPerSide`），调用 `SweptVolumeBuilder`；成功则追加网格，失败则 `appendSweptEnvelope` 离散补齐；该边三角形步序用 `sweptTriangleSteps(sideMesh, sidePoses, k*n)`。

- [ ] **Step 4: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp
git commit -m "feat(gui): add square ring milling simulation scenario"
```

---

### Task 3: Ribbon 接线与手动验证

**Files:**
- Modify: `src/Gui/qml/Ribbon.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `SimulationController::runSquareRingDemo()`（Task 2）。
- Produces: Ribbon 动作「平底刀铣方」→ `CamxWindow.runSquareRingDemo()`。

- [ ] **Step 1: Ribbon 增加动作**

`Ribbon.qml` 三轴切削组：

```qml
            { name: "三轴切削", actions: ["3轴双刀测试", "平底刀铣圆", "平底刀铣方"] },
```

`iconForAction` 在「平底刀铣圆」之后加：

```qml
        case "平底刀铣方": return "play"
```

`triggerAction` 在「平底刀铣圆」分支之后加：

```qml
        } else if (text === "平底刀铣方") {
            if (ribbon.target && ribbon.target.runSquareRingDemo)
                ribbon.target.runSquareRingDemo()
```

- [ ] **Step 2: CamxWindow 转发**

`runFlatCircleDemo()` 之后加：

```qml
    function runSquareRingDemo() {
        simulation.runSquareRingDemo()
    }
```

- [ ] **Step 3: 构建与回归**

Run: `cmake --build build --config Release --target CAMX`
Run: `ctest --test-dir build -C Release --output-on-failure`
Expected: 构建成功；CTest 全部通过（36 个测试）。

- [ ] **Step 4: 手动冒烟验证**

Run: `build/run_camx.bat`

1. 仿真页三轴切削组出现「平底刀铣方」。
2. 点击后逐段出现方形环槽，刀具沿四边逆时针移动，进度最终 `48 / 48 段`。
3. 完成后中心方岛、外圈顶面完整，槽底平、四角圆角，槽宽约等于刀径。
4. 「只显示最终结果」「显示扫掠体」「显示刀具」「暂停/重置」行为与铣圆一致。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): wire square ring milling demo into ribbon"
```

---

## Self-Review

- **Spec coverage**：场景参数/路径/几何 → Task 1；控制器/worker/分边扫掠 → Task 2；Ribbon 按钮 → Task 3；测试 → Task 1 + Task 3 回归；非目标未引入。
- **类型一致性**：`SquareRingDemo`、`buildSquareRingDemo(double, int = 12)`、`runSquareRingDemo()`、`Scenario::SquareRing`、`runWorkerSquareRing(...)`、`kSquareRingSegments*` 各任务一致。
- **Review Focus 覆盖**：闭合起止/四边槽宽/中心岛/转角 → Task 1 断言；总段数与动作名 → Task 3 手动验证。
- **比例**：仅固定接口、参数与测试断言，worker 以差异表描述。
