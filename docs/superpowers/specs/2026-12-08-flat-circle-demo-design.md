# 三轴铣圆（平底刀）演示（短设计）

- 日期：2026-12-08
- 目标：在「仿真」页新增一个固定的三轴整圆铣削测试场景，用平底刀在毛坯上铣出一圈等深的圆形环槽，验证圆弧插补轨迹的连续扫掠与 Tri-Dexel 布尔结果。
- 依据：现有「球头竖直下刀」演示链路（`Sim/Demo` 场景定义 → `SimulationController` worker → Ribbon 按钮 → 集成测试）。

## 1. 目标与非目标

**目标**

1. 「仿真」→「三轴切削」组新增动作「平底刀铣圆」。
2. 毛坯 100×60×20；Φ6 平底刀（长 20）沿圆心 (50,30)、半径 15 的整圆走一圈。
3. 刀尖始终 z=18（切深 2 mm），刀轴始终 +Z —— 纯三轴圆弧插补。
4. 结果：半径 [12,18] 的环形槽底为 z=18；中心半径 <12 的圆柱岛与外圈 >18 的毛坯顶面保持 z=20。
5. 复用现有 worker 的逐段动画、最终结果模式、扫掠体、时间轴回放、暂停/重置。
6. 新增 `test_sim_flat_circle_demo` 集成测试，覆盖刀路几何与环槽深度。

**非目标**

- 不做参数输入界面（半径/刀径/切深固定为演示值）。
- 不接 CLData / G 代码 / CAM 工序树（`Cam/` 仍未实现）。
- 不改仿真内核（现有连续扫掠与布尔路径已支持圆弧轨迹）。

## 2. 场景参数（选定方案 1：圆形环槽）

| 项 | 值 |
|---|---|
| 毛坯 | `[0,100] × [0,60] × [0,20]` 实心 Tri-Dexel |
| 刀具 | Φ6 平底刀，长 20，刀尖原点、刀轴 +Z |
| 轨迹 | 圆心 (50,30)，半径 15，整圆 |
| 切深 | 刀尖 z=18（顶面 20） |
| 段数 | 48 段（49 个位姿，首尾重合于 (65,30,18)） |

## 3. 架构与改动

沿用现有演示的链路，无新架构：

```
Ribbon「仿真 → 三轴切削 → 平底刀铣圆」
    → CamxWindow.runFlatCircleDemo()
    → SimulationController::runFlatCircleDemo()   [Scenario::FlatCircle]
    → worker: buildFlatCircleDemo() → 逐段 MotionSegmentProcessor
    → 每段重建 dirty Chunk → 视口刷新 / 时间轴缓存
```

涉及文件：

- `src/Sim/Demo/three_axis_demo.h/.cpp`：新增 `FlatCircleDemo` 与 `buildFlatCircleDemo(dexelStep, segments = 48)`；位姿 `(50 + 15cosθ, 30 + 15sinθ, 18)`，θ = 2π·i/segments，i=0..segments。
- `src/Gui/SimulationController.h/.cpp`：新增 `Q_INVOKABLE runFlatCircleDemo()`、`Scenario::FlatCircle`、`runWorkerFlatCircle()`（结构对齐 `runWorkerBallHole`，单刀、连续扫掠、逐段帧与回放缓存）。
- `src/Gui/qml/Ribbon.qml`：`三轴切削` 组 actions 增加「平底刀铣圆」；`iconForAction` 映射 `play`；`triggerAction` 分发到 `runFlatCircleDemo`。
- `src/Gui/qml/CamxWindow.qml`：新增转发函数。
- `tests/sim/test_flat_circle_demo.cpp`：新集成测试。
- `tests/sim/CMakeLists.txt`：注册测试可执行文件与 CTest 项。

## 4. 测试要点

- 位姿：49 个，全部 z=18、刀轴 +Z；首尾均为 (65,30,18)（闭合圆）；每个位姿到 (50,30) 的距离 = 15（1e-9）。
- 逐段切削全部 `Applied`，`version == 48`。
- 环槽：r=13/15/17 处槽底 z=18（容差 0.05）；圆心 r=0 与 r=20 处顶面 z=20。
- 不同角度（如 0°/90°/180°/270°）同半径深度一致，无扇贝纹。
- 连续扫掠：圆弧运动走连续扫掠路径（`stats.continuous` 命中），或在不满足条件时显式记录回退——若内核回退离散，测试只断言几何结果。

## 5. 验收

1. 点击「平底刀铣圆」后界面不冻结，逐段出现环形槽，刀具沿圆移动。
2. 完成状态显示 48/48 段，环形槽几何与上表一致。
3. 暂停/重置/只显示最终结果/扫掠体开关与现有演示行为一致。
4. `test_sim_flat_circle_demo` 通过；原有用例不受影响。
