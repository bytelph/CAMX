# 三轴铣等边三角形（平底刀）演示 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在「仿真」页新增固定的三角环槽铣削案例：Φ6 平底刀沿边长 30 的等边三角形走一圈，中心保留三角岛。

**Architecture:** 沿用「平底刀铣方」链路：`Sim/Demo` 场景定义 → `SimulationController` worker 逐段调用 `MotionSegmentProcessor` → Ribbon 按钮 → 视口/回放。扫掠体按 3 条边分别构建再合并，避免 60° 转角导致整条包络回退。

**Tech Stack:** C++17、Qt 6 Quick/QML、Tri-Dexel 仿真内核、CMake。

**Spec:** `docs/superpowers/specs/2026-12-10-triangle-ring-demo-design.md`

## Global Constraints

- 毛坯 `[0,100]×[0,60]×[0,20]`；等边三角形边长 30、形心 (50,30)、尖角朝上。
- 顶点：上 (50, 30+10√3)、左下 (50−15, 30−5√3)、右下 (50+15, 30−5√3)，即约 (50,47.3205)/(35,21.3397)/(65,21.3397)。
- 刀具 Φ6 平底刀、长 20；刀尖 z=18；刀轴 +Z；每边 12 段，共 36 段 / 37 个位姿，首尾重合于左下顶点。
- 走向逆时针：左下 → 右下 → 上 → 左下。
- Sim 内核保持 Qt-free / OCCT-free；include 约定 `#include "Sim/..."`、`#include "Gui/..."`。
- 构建：`cmake --build build --config Release --target CAMX`；测试：`ctest --test-dir build -C Release --output-on-failure`。
- **不自动创建 git 提交；Commit 步骤只在用户明确要求时执行。**

## Review Focus

- **闭合起止顶点**：最后一帧必须回到左下顶点，否则起点角有缺口 → Task 1 断言首尾坐标。
- **60° 转角**：转角按刀半径圆角，不得出现漏切或凸刺 → Task 1 在上顶点外侧沿角平分线探测。
- **三条边的槽宽 = 刀径 6**：法向 ±2 已切、±4 未切 → Task 1 三边分别探测。
- **中心三角岛完整**：形心及岛内点保持 z=20 → Task 1 测试 (50,30)/(50,34)/(48,32)。
- **总段数与分发**：进度必须是 36 段，Ribbon 动作名与 `Q_INVOKABLE` 一致 → Task 2 映射 + Task 3 手动验证。

---

### Task 1: 场景构造器 + 集成测试

**Files:**
- Modify: `src/Sim/Demo/three_axis_demo.h`（`SquareRingDemo` 声明之后）
- Modify: `src/Sim/Demo/three_axis_demo.cpp`（`buildSquareRingDemo` 之后）
- Create: `tests/sim/test_triangle_ring_demo.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: `RectangularStockSpec`、`TriDexelModel`、`DemoOperation`、`makeToolPose`、`makeFlatEndProfile`、`makeSolidStock`。
- Produces:
  ```cpp
  struct TriangleRingDemo {
      RectangularStockSpec spec;
      TriDexelModel stock;
      DemoOperation op;
  };
  TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide = 12);
  ```

- [ ] **Step 1: 写失败测试**

新建 `tests/sim/test_triangle_ring_demo.cpp`：

```cpp
// 三轴三角环槽(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿边长 30、形心 (50,30)、尖角朝上的等边三角形
// 走一圈,刀尖 z=18(切深 2 mm),刀轴 +Z,每边 12 段、共 36 段。
// 验证:闭合位姿、逐段 Applied、三边槽底 z=18、槽宽=刀径、中心岛完整、60° 圆角。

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

const double kSqrt3 = std::sqrt(3.0);
const double kCircR = 10.0 * kSqrt3;              // 边长 30 的外接圆半径
const double kTopX = 50.0;
const double kTopY = 30.0 + kCircR;
const double kBotY = 30.0 - 0.5 * kCircR;
const double kLeftX = 50.0 - 0.5 * kSqrt3 * kCircR;
const double kRightX = 50.0 + 0.5 * kSqrt3 * kCircR;
constexpr double kCutZ = 18.0;
constexpr double kTopZ = 20.0;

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

struct P2 {
    double x = 0.0;
    double y = 0.0;
};

double segDist(const P2& p, const P2& a, const P2& b) {
    const double abx = b.x - a.x, aby = b.y - a.y;
    const double apx = p.x - a.x, apy = p.y - a.y;
    const double len2 = abx * abx + aby * aby;
    double t = len2 > 1e-18 ? (apx * abx + apy * aby) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(a.x + abx * t - p.x, a.y + aby * t - p.y);
}

double perimeterDist(double x, double y) {
    const P2 p{x, y};
    return std::min({segDist(p, {kLeftX, kBotY}, {kRightX, kBotY}),
                     segDist(p, {kRightX, kBotY}, {kTopX, kTopY}),
                     segDist(p, {kTopX, kTopY}, {kLeftX, kBotY})});
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr int kPerSide = 12;
    constexpr int kSegments = 3 * kPerSide;

    TriangleRingDemo demo = buildTriangleRingDemo(kStep, kPerSide);

    // ---- 位姿:36 段 => 37 点,全部在三角形周界上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), 0.0, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    // 顶点:0=左下,12=右下,24=上,36=闭合回左下。
    CHECK_NEAR(demo.op.poses[0].tipPosition.x, kLeftX, 1e-6);
    CHECK_NEAR(demo.op.poses[0].tipPosition.y, kBotY, 1e-6);
    CHECK_NEAR(demo.op.poses[12].tipPosition.x, kRightX, 1e-6);
    CHECK_NEAR(demo.op.poses[12].tipPosition.y, kBotY, 1e-6);
    CHECK_NEAR(demo.op.poses[24].tipPosition.x, kTopX, 1e-6);
    CHECK_NEAR(demo.op.poses[24].tipPosition.y, kTopY, 1e-6);
    CHECK_NEAR(demo.op.poses[36].tipPosition.x, kLeftX, 1e-6);
    CHECK_NEAR(demo.op.poses[36].tipPosition.y, kBotY, 1e-6);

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

    // ---- 三边槽底:沿边多个采样点均为 z=18 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock.zGrid, x, kBotY); // 下边
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double t : {0.25, 0.5, 0.75}) {
        const Probe right = probeZ(demo.stock.zGrid, kRightX + (kTopX - kRightX) * t,
                                   kBotY + (kTopY - kBotY) * t);
        CHECK(right.hit);
        CHECK_NEAR(right.top, kCutZ, 0.06);
        const Probe left = probeZ(demo.stock.zGrid, kTopX + (kLeftX - kTopX) * t,
                                  kTopY + (kBotY - kTopY) * t);
        CHECK(left.hit);
        CHECK_NEAR(left.top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6:三边法向偏移 2 已切、偏移 4 未切 ----
    for (double dy : {2.0, -2.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kBotY + dy).top, kCutZ, 0.06);
    for (double dy : {4.0, -4.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kBotY + dy).top, kTopZ, 1e-9);

    const double rightMidX = 0.5 * (kRightX + kTopX);
    const double rightMidY = 0.5 * (kBotY + kTopY);
    {
        const P2 n{-0.5 * kSqrt3, -0.5}; // 右边内法向
        for (double d : {2.0, -2.0})
            CHECK_NEAR(probeZ(demo.stock.zGrid, rightMidX + n.x * d,
                              rightMidY + n.y * d).top, kCutZ, 0.06);
        for (double d : {4.0, -4.0})
            CHECK_NEAR(probeZ(demo.stock.zGrid, rightMidX + n.x * d,
                              rightMidY + n.y * d).top, kTopZ, 1e-9);
    }
    const double leftMidX = 0.5 * (kLeftX + kTopX);
    const double leftMidY = rightMidY;
    {
        const P2 n{0.5 * kSqrt3, -0.5}; // 左边内法向
        for (double d : {2.0, -2.0})
            CHECK_NEAR(probeZ(demo.stock.zGrid, leftMidX + n.x * d,
                              leftMidY + n.y * d).top, kCutZ, 0.06);
        for (double d : {4.0, -4.0})
            CHECK_NEAR(probeZ(demo.stock.zGrid, leftMidX + n.x * d,
                              leftMidY + n.y * d).top, kTopZ, 1e-9);
    }

    // ---- 中心三角岛完整 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 34.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 48.0, 32.0).top, kTopZ, 1e-9);

    // ---- 60° 转角:上顶点外侧 2 mm 已切、8 mm 未切 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kTopY + 2.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kTopY + 8.0).top, kTopZ, 1e-9);

    // ---- 分边扫掠:每条边的连续包络可用,不触发离散回退 ----
    for (int k = 0; k < 3; ++k) {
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

`tests/sim/CMakeLists.txt` 在 `test_sim_square_ring_demo` 之后加：

```cmake
add_executable(test_sim_triangle_ring_demo
    test_triangle_ring_demo.cpp
)
target_link_libraries(test_sim_triangle_ring_demo PRIVATE camx_sim)
```

加入 MSVC `/utf-8` 的 `foreach(t ...)` 列表，并加：

```cmake
add_test(NAME sim.triangle_ring_demo COMMAND test_sim_triangle_ring_demo)
```

Run: `cmake --build build --config Release --target test_sim_triangle_ring_demo`
Expected: 编译失败，`TriangleRingDemo` / `buildTriangleRingDemo` 未声明。

- [ ] **Step 3: 实现 `TriangleRingDemo` 与 `buildTriangleRingDemo`**

`src/Sim/Demo/three_axis_demo.h` 在 `buildSquareRingDemo` 声明之后加：

```cpp
// 三轴三角环槽演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿边长 30、形心 (50,30)、尖角朝上的等边三角形走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,每边 segmentsPerSide 段,首尾重合。
// 结果:三角环槽槽底 z=18,中心三角岛与外圈保持 z=20。
struct TriangleRingDemo {
    RectangularStockSpec spec;
    TriDexelModel stock;
    DemoOperation op;
};

TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide = 12);
```

`src/Sim/Demo/three_axis_demo.cpp` 在 `buildSquareRingDemo` 之后加：

```cpp
TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide)
{
    TriangleRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const double s = std::sqrt(3.0);
    const double R = 10.0 * s;            // 边长 30 的外接圆半径
    const double half = 0.5 * s * R;      // 15
    const double botY = 30.0 - 0.5 * R;
    // 逆时针顶点:左下 → 右下 → 上。
    const Vec3 vertices[3] = {{50.0 - half, botY, kCutTipZ},
                              {50.0 + half, botY, kCutTipZ},
                              {50.0, 30.0 + R, kCutTipZ}};

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(3 * n) + 1);
    // 三条边:每条边从顶点出发,不含终点顶点(由下一条边/闭合点提供)。
    for (int k = 0; k < 3; ++k) {
        const Vec3& a = vertices[k];
        const Vec3& b = vertices[(k + 1) % 3];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            demo.op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, kCutTipZ}, toolAxis));
        }
    }
    demo.op.poses.push_back(makeToolPose(vertices[0], toolAxis)); // 闭合
    return demo;
}
```

- [ ] **Step 4: 构建并运行测试**

Run: `cmake --build build --config Release --target test_sim_triangle_ring_demo`
Run: `build/tests/sim/Release/test_sim_triangle_ring_demo.exe`
Expected: `... checks, 0 failures`，退出码 0。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Sim/Demo/three_axis_demo.h src/Sim/Demo/three_axis_demo.cpp \
        tests/sim/test_triangle_ring_demo.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add three-axis equilateral triangle milling demo scene"
```

---

### Task 2: SimulationController 场景与 worker

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`

**Interfaces:**
- Consumes: `camx::sim::TriangleRingDemo buildTriangleRingDemo(double, int)`（Task 1）；现有 `startScenario`、`runWorkerSquareRing`、`post*` 投递函数。
- Produces:
  ```cpp
  Q_INVOKABLE void runTriangleRingDemo();
  void runWorkerTriangleRing(std::uint64_t generation, double dexelStep, bool finalOnly);
  enum class Scenario { FiveAxisS, ThreeAxisTwoLines, BallHole, FlatCircle, SquareRing, TriangleRing };
  ```

- [ ] **Step 1: 头文件声明**

`SimulationController.h` 在 `runSquareRingDemo()` 之后加：

```cpp
    // 启动三轴三角环槽铣削测试:Φ6 平底刀沿边长 30 的等边三角形走一圈,切深 2 mm。
    Q_INVOKABLE void runTriangleRingDemo();
```

更新类首注释的场景列表。`Scenario` 枚举追加 `TriangleRing`。在 `runWorkerSquareRing` 之后加：

```cpp
    void runWorkerTriangleRing(std::uint64_t generation, double dexelStep, bool finalOnly);
```

- [ ] **Step 2: 常量与分发**

`SimulationController.cpp` 匿名命名空间加 `constexpr int kTriangleRingSegmentsPerSide = 12;` 与 `constexpr int kTriangleRingSegments = 3 * kTriangleRingSegmentsPerSide;`。

在 `runSquareRingDemo()` 之后加：

```cpp
void SimulationController::runTriangleRingDemo()
{
    startScenario(Scenario::TriangleRing);
}
```

修改 `startScenario`：`m_totalSteps` 对 `TriangleRing` 取 `kTriangleRingSegments`，初始状态文本 `QStringLiteral("准备三轴铣三角仿真…")`，线程分发到 `runWorkerTriangleRing`。

- [ ] **Step 3: 实现 `runWorkerTriangleRing`**

结构照搬 `runWorkerSquareRing`，按下表替换差异：

| 项 | 值 |
|---|---|
| 场景 | `buildTriangleRingDemo(dexelStep, kTriangleRingSegmentsPerSide)` |
| 进度文本 | `"三轴铣三角：第 %1/%2 段…"`，总段数 `kTriangleRingSegments` |
| 完成文本 | `"三轴铣三角完成：Φ6 平底刀，等边三角形边长 30、形心 (50,30)、切深 2 mm，%1 段，最终版本 v%2"` |
| 扫掠体 | 按 3 条边分别构建后合并（同铣方的分边做法，循环 3 次） |
| 其余 | 与 `runWorkerSquareRing` 相同（chunk 重建、逐段帧、回放、finalOnly、暂停/失败文本） |

扫掠体构建：对 `k = 0..2` 取该边位姿 `poses[k*n .. k*n+n]`（n=`kTriangleRingSegmentsPerSide`），调用 `SweptVolumeBuilder`；成功则追加网格，失败则 `appendSweptEnvelope` 离散补齐；该边三角形步序用 `sweptTriangleSteps(sideMesh, sidePoses, k*n)`。

- [ ] **Step 4: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp
git commit -m "feat(gui): add triangle ring milling simulation scenario"
```

---

### Task 3: Ribbon 接线与手动验证

**Files:**
- Modify: `src/Gui/qml/Ribbon.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `SimulationController::runTriangleRingDemo()`（Task 2）。
- Produces: Ribbon 动作「平底刀铣三角」→ `CamxWindow.runTriangleRingDemo()`。

- [ ] **Step 1: Ribbon 增加动作**

`Ribbon.qml` 三轴切削组：

```qml
            { name: "三轴切削", actions: ["3轴双刀测试", "平底刀铣圆", "平底刀铣方", "平底刀铣三角"] },
```

`iconForAction` 在「平底刀铣方」之后加：

```qml
        case "平底刀铣三角": return "play"
```

`triggerAction` 在「平底刀铣方」分支之后加：

```qml
        } else if (text === "平底刀铣三角") {
            if (ribbon.target && ribbon.target.runTriangleRingDemo)
                ribbon.target.runTriangleRingDemo()
```

- [ ] **Step 2: CamxWindow 转发**

`runSquareRingDemo()` 之后加：

```qml
    function runTriangleRingDemo() {
        simulation.runTriangleRingDemo()
    }
```

- [ ] **Step 3: 构建与回归**

Run: `cmake --build build --config Release --target CAMX`
Run: `ctest --test-dir build -C Release --output-on-failure`
Expected: 构建成功；CTest 全部通过（37 个测试）。

- [ ] **Step 4: 手动冒烟验证**

Run: `build/run_camx.bat`

1. 仿真页三轴切削组出现「平底刀铣三角」。
2. 点击后逐段出现三角环槽，刀具沿三边逆时针移动，进度最终 `36 / 36 段`。
3. 完成后中心三角岛、外圈顶面完整，槽底平、三个角圆角，槽宽约等于刀径。
4. 「只显示最终结果」「显示扫掠体」「显示刀具」「暂停/重置」行为与铣方一致。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): wire triangle ring milling demo into ribbon"
```

---

## Self-Review

- **Spec coverage**：场景参数/顶点/路径/几何 → Task 1；控制器/worker/分边扫掠 → Task 2；Ribbon 按钮 → Task 3；测试 → Task 1 + Task 3 回归；非目标未引入。
- **类型一致性**：`TriangleRingDemo`、`buildTriangleRingDemo(double, int = 12)`、`runTriangleRingDemo()`、`Scenario::TriangleRing`、`runWorkerTriangleRing(...)`、`kTriangleRingSegments*` 各任务一致。
- **Review Focus 覆盖**：闭合起点/三边槽宽/中心岛/60° 转角 → Task 1 断言；总段数与动作名 → Task 3 手动验证。
- **比例**：仅固定接口、参数与测试断言，worker 以差异表描述。
