# 三轴铣圆（平底刀）演示 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在「仿真」页新增固定的三轴整圆铣削测试：Φ6 平底刀沿半径 15 的整圆走一圈，得到环形槽。

**Architecture:** 沿用现有演示链路：`Sim/Demo` 场景定义 → `SimulationController` worker 逐段调用 `MotionSegmentProcessor` → Ribbon 按钮 → 视口刷新/回放。不修改仿真内核。

**Tech Stack:** C++17、Qt 6 Quick/QML、CMake、Tri-Dexel 仿真内核。

**Spec:** `docs/superpowers/specs/2026-12-08-flat-circle-demo-design.md`

## Global Constraints

- 毛坯 `[0,100]×[0,60]×[0,20]`；刀具 Φ6 平底刀、长 20；圆心 (50,30)、半径 15；刀尖 z=18；刀轴 +Z；48 段 / 49 个位姿。
- Sim 内核保持 Qt-free / OCCT-free；include 约定为 `#include "Sim/..."`、`#include "Gui/..."`。
- 构建命令（VS 2022 生成器，已有 `build/` 缓存，Release）：
  - 单个测试：`cmake --build build --config Release --target test_sim_flat_circle_demo`
  - 主程序：`cmake --build build --config Release --target CAMX`
  - 测试：`ctest --test-dir build -C Release -R sim.flat_circle_demo --output-on-failure`
- 源码为 UTF-8 中文注释；新测试目标需加入 `tests/sim/CMakeLists.txt` 的 `/utf-8` 列表。
- **不自动创建 git 提交；各任务末尾的 Commit 步骤只在用户明确要求时执行。**

## Review Focus

- **整圆闭合**：最后一帧位姿必须与第一帧重合于 (65,30,18)，否则环槽会有缺口 → Task 1 测试逐位姿断言半径与首尾坐标。
- **环形槽边界**：槽宽应等于刀径 6（r∈[12,18]），中心岛与外圈不得被误切 → Task 1 测试在 r=13/15/17 与 r=0/20 探测。
- **扇贝纹**：同一半径不同角度的槽底深度应一致 → Task 1 测试取 8 个角度。
- **UI 动作拼写**：QML 分发调用的方法名必须与 `Q_INVOKABLE` 完全一致，否则点击无反应 → Task 3 构建 + 手动点击验证。
- **总段数**：`startScenario` 必须把 `totalSteps` 设为 48，否则进度条与回放帧错位 → Task 2 映射 + Task 3 手动观察 `x / 48 段`。

---

### Task 1: 场景构造器 + 集成测试

**Files:**
- Modify: `src/Sim/Demo/three_axis_demo.h`（`BallHoleDemo` 声明之后）
- Modify: `src/Sim/Demo/three_axis_demo.cpp`（`buildBallHoleDemo` 之后）
- Create: `tests/sim/test_flat_circle_demo.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Consumes: 现有 `RectangularStockSpec`、`TriDexelModel`、`DemoOperation`、`makeToolPose`、`makeFlatEndProfile`、`makeSolidStock`。
- Produces:
  ```cpp
  struct FlatCircleDemo {
      RectangularStockSpec spec;
      TriDexelModel stock;
      DemoOperation op;
  };
  FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segments = 48);
  ```

- [ ] **Step 1: 写失败测试**

新建 `tests/sim/test_flat_circle_demo.cpp`：

```cpp
// 三轴整圆铣削(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿圆心 (50,30)、半径 15 的整圆走一圈,
// 刀尖 z=18(切深 2 mm),刀轴 +Z,48 段。
// 验证:闭圆位姿、逐段 Applied、环形槽底 z=18、中心岛/外圈保持 z=20、无扇贝纹。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstddef>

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

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kCx = 50.0, kCy = 30.0;
    constexpr double kPathR = 15.0, kCutZ = 18.0, kTopZ = 20.0;
    constexpr int kSegments = 48;
    constexpr double kPi = 3.14159265358979323846;

    FlatCircleDemo demo = buildFlatCircleDemo(kStep, kSegments);

    // ---- 场景与位姿:48 段 => 49 点,全部在圆上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(std::hypot(p.tipPosition.x - kCx, p.tipPosition.y - kCy), kPathR, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, kCx + kPathR, 1e-9); // (65,30)
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, kCy, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, kCx + kPathR, 1e-9);  // 闭合圆
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, kCy, 1e-9);

    // ---- 逐段切削:全部 Applied,走连续扫掠 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    MotionSegmentProcessor proc(GeometryTolerance{}, opts);

    const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(demo.stock, demo.op.profile, tool, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 环形槽底:半径 12..18 内 z=18 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * kPi * k;
        for (double r : {13.0, 15.0, 17.0}) {
            const Probe p = probeZ(demo.stock.zGrid, kCx + r * std::cos(a),
                                   kCy + r * std::sin(a));
            CHECK(p.hit);
            CHECK_NEAR(p.top, kCutZ, 0.06);
        }
    }

    // ---- 中心岛与外圈未被切 ----
    {
        const Probe center = probeZ(demo.stock.zGrid, kCx, kCy);
        CHECK(center.hit);
        CHECK_NEAR(center.top, kTopZ, 1e-9);
        const Probe outside = probeZ(demo.stock.zGrid, kCx + 20.0, kCy);
        CHECK(outside.hit);
        CHECK_NEAR(outside.top, kTopZ, 1e-9);
    }

    // ---- 无扇贝纹:同一半径 8 个角度槽底一致 ----
    {
        double worst = 0.0;
        for (int k = 0; k < 8; ++k) {
            const double a = 0.25 * kPi * k;
            const Probe p = probeZ(demo.stock.zGrid, kCx + kPathR * std::cos(a),
                                   kCy + kPathR * std::sin(a));
            CHECK(p.hit);
            worst = std::max(worst, std::fabs(p.top - kCutZ));
        }
        std::printf("ring r=15: max deviation = %.4f\n", worst);
        CHECK(worst <= 0.06);
    }

    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 注册测试并确认失败**

在 `tests/sim/CMakeLists.txt` 中、`test_sim_ball_hole_demo` 之后加入：

```cmake
add_executable(test_sim_flat_circle_demo
    test_flat_circle_demo.cpp
)
target_link_libraries(test_sim_flat_circle_demo PRIVATE camx_sim)
```

同时把它加入 MSVC `/utf-8` 的 `foreach(t ...)` 列表，并加入：

```cmake
add_test(NAME sim.flat_circle_demo COMMAND test_sim_flat_circle_demo)
```

Run: `cmake --build build --config Release --target test_sim_flat_circle_demo`
Expected: 编译失败，`buildFlatCircleDemo` / `FlatCircleDemo` 未声明。

- [ ] **Step 3: 实现 `FlatCircleDemo` 与 `buildFlatCircleDemo`**

在 `src/Sim/Demo/three_axis_demo.h` 的 `buildBallHoleDemo` 声明之后加入：

```cpp
// 三轴整圆铣削演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿圆心 (50,30)、半径 15 的整圆走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,分 segments 段(首尾重合)。
// 结果:半径 [12,18] 的环形槽底 z=18,中心岛与外圈保持 z=20。
struct FlatCircleDemo {
    RectangularStockSpec spec;
    TriDexelModel stock;
    DemoOperation op;
};

FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segments = 48);
```

在 `src/Sim/Demo/three_axis_demo.cpp` 的 `buildBallHoleDemo` 之后加入：

```cpp
FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segments)
{
    FlatCircleDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCenterX = 50.0;
    constexpr double kCenterY = 30.0;
    constexpr double kRadius = 15.0;
    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    constexpr double kPi = 3.14159265358979323846;
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segments);

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        demo.op.poses.push_back(makeToolPose(
            {kCenterX + kRadius * std::cos(a), kCenterY + kRadius * std::sin(a),
             kCutTipZ},
            toolAxis));
    }
    return demo;
}
```

- [ ] **Step 4: 构建并运行测试**

Run: `cmake --build build --config Release --target test_sim_flat_circle_demo`
Run: `build/tests/sim/Release/test_sim_flat_circle_demo.exe`
Expected: `... checks, 0 failures`，退出码 0。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Sim/Demo/three_axis_demo.h src/Sim/Demo/three_axis_demo.cpp \
        tests/sim/test_flat_circle_demo.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): add three-axis flat-end circle milling demo scene"
```

---

### Task 2: SimulationController 场景与 worker

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`

**Interfaces:**
- Consumes: `camx::sim::FlatCircleDemo buildFlatCircleDemo(double, int)`（Task 1）；现有 `startScenario`、`runWorkerBallHole`、`postToolMesh/postFrame/postToolPose/postSweptVolume/postTimelineBegin/postTimelineStep`。
- Produces:
  ```cpp
  Q_INVOKABLE void runFlatCircleDemo();          // QML 调用
  void runWorkerFlatCircle(std::uint64_t generation, double dexelStep, bool finalOnly); // private
  enum class Scenario { FiveAxisS, ThreeAxisTwoLines, BallHole, FlatCircle };
  ```

- [ ] **Step 1: 头文件声明**

在 `SimulationController.h` 的 `runBallHoleDemo()` 声明之后加入：

```cpp
    // 启动三轴整圆铣削测试:Φ6 平底刀沿半径 15 的整圆走一圈,切深 2 mm。
    Q_INVOKABLE void runFlatCircleDemo();
```

同步更新类首注释的场景列表。将 `enum class Scenario` 改为：

```cpp
    enum class Scenario { FiveAxisS, ThreeAxisTwoLines, BallHole, FlatCircle };
```

在 `runWorkerBallHole` 声明之后加入：

```cpp
    void runWorkerFlatCircle(std::uint64_t generation, double dexelStep, bool finalOnly);
```

- [ ] **Step 2: 常量与分发**

在 `SimulationController.cpp` 匿名命名空间加入 `constexpr int kFlatCircleSegments = 48;`。

在 `runBallHoleDemo()` 之后加入：

```cpp
void SimulationController::runFlatCircleDemo()
{
    startScenario(Scenario::FlatCircle);
}
```

修改 `startScenario`：把布尔分支改为同时识别三种非 S 场景，`m_totalSteps` 对 `FlatCircle` 取 `kFlatCircleSegments`，初始状态文本为 `QStringLiteral("准备三轴铣圆仿真…")`，线程启动分发到 `runWorkerFlatCircle`。

- [ ] **Step 3: 实现 `runWorkerFlatCircle`**

在 `runWorkerBallHole` 之后新增，结构照搬 `runWorkerBallHole`，按下表替换差异：

| 项 | 值 |
|---|---|
| 场景 | `buildFlatCircleDemo(dexelStep, kFlatCircleSegments)` |
| 刀具 | `demo.op.profile`（Φ6 平底，`revolveProfileWithTolerance(..., 0.005)`） |
| 插值 | `opts.interpolation.maxLinearStep = 0.5; maxAngularStep = 0.05; useGpu = true;` |
| 扫掠 | `SweptVolumeConfig{ringsPerSegment=8, angularSubdiv=48, chordTolerance=clamp(dexelStep/50, 0.002, 0.008)}`；失败回退 `appendSweptEnvelope` |
| 进度文本 | `"三轴铣圆：第 %1/%2 段…"`，总段数 `kFlatCircleSegments` |
| 暂停文本 | `"已暂停：%1/%2 段"` |
| 完成文本 | `"三轴铣圆完成：Φ6 平底刀，圆心 (50,30)、半径 15、切深 2 mm，%1 段，最终版本 v%2"` |
| 失败文本 | `"第 %1 段失败：%2"` / `"仿真异常：%1"` |

`finalOnly` 模式结束时补发 `postToolMesh/postFrame(fit=true)/postToolPose(poses.back())/postSweptVolume`，与球头下刀一致；非 finalOnly 每段调用 `rebuildDirty(..., &changed)` + `postTimelineStep`。

- [ ] **Step 4: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功，无警告中的未声明符号。

- [ ] **Step 5: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp
git commit -m "feat(gui): add flat-end circle milling simulation scenario"
```

---

### Task 3: Ribbon/CamxWindow 接线与手动验证

**Files:**
- Modify: `src/Gui/qml/Ribbon.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `SimulationController::runFlatCircleDemo()`（Task 2）。
- Produces: Ribbon 动作「平底刀铣圆」→ `CamxWindow.runFlatCircleDemo()`。

- [ ] **Step 1: Ribbon 增加动作**

`Ribbon.qml` `仿真` 标签的「三轴切削」组：

```qml
{ name: "三轴切削", actions: ["3轴双刀测试", "平底刀铣圆"] },
```

`iconForAction` 在 `case "3轴双刀测试": return "play"` 之后加：

```qml
        case "平底刀铣圆": return "play"
```

`triggerAction` 在「3轴双刀测试」分支之后加：

```qml
        } else if (text === "平底刀铣圆") {
            if (ribbon.target && ribbon.target.runFlatCircleDemo)
                ribbon.target.runFlatCircleDemo()
```

- [ ] **Step 2: CamxWindow 转发**

在 `runBallHoleDemo()` 之后加：

```qml
    function runFlatCircleDemo() {
        simulation.runFlatCircleDemo()
    }
```

- [ ] **Step 3: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功。

- [ ] **Step 4: 手动冒烟验证**

Run: `build/run_camx.bat`

1. 切到「仿真」页，确认「三轴切削」组出现「平底刀铣圆」按钮。
2. 点击后：视口不冻结；刀具从 (65,30,18) 出发沿圆移动；逐段出现环形槽；进度最终为 `48 / 48 段`。
3. 完成后可见：中间圆柱岛、外圈顶面完整；槽底为平底。
4. 打开「只显示最终结果」再运行一次：结束后同样显示完整环槽；「重置」清空显示。
5. 打开「显示扫掠体」：应看到沿整圆的环状扫掠包络。

- [ ] **Step 5: 回归测试**

Run: `ctest --test-dir build -C Release -R "sim.flat_circle_demo|sim.ball_hole_demo|sim.three_axis_demo" --output-on-failure`
Expected: 3/3 通过。

- [ ] **Step 6: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): wire flat-end circle milling demo into ribbon"
```

---

## Self-Review

- **Spec coverage**：场景参数 → Task 1；控制器/worker → Task 2；Ribbon 按钮 → Task 3；测试 → Task 1 + Task 3 Step 5；非目标未引入。
- **类型一致性**：`FlatCircleDemo`、`buildFlatCircleDemo(double, int = 48)`、`runFlatCircleDemo()`、`Scenario::FlatCircle`、`runWorkerFlatCircle(...)` 在各任务中名称一致。
- **Review Focus 覆盖**：闭合圆/槽边界/扇贝纹 → Task 1 测试；UI 方法名/总段数 → Task 3 手动验证。
- **比例**：计划仅含接口、固定参数与测试断言，未转录 worker 全文。
