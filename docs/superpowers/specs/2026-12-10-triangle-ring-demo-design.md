# 三轴铣等边三角形（平底刀）演示（短设计）

- 日期：2026-12-10
- 目标：在「仿真」页新增固定的三轴三角环槽铣削案例：Φ6 平底刀沿边长 30 的等边三角形走一圈，切深 2 mm，中心保留三角岛。
- 依据：现有「平底刀铣方」演示链路（Sim 场景 → SimulationController worker → Ribbon → 集成测试）。

## 1. 目标与非目标

**目标**

1. 「仿真 → 三轴切削」新增动作「平底刀铣三角」。
2. 毛坯 100×60×20；等边三角形边长 30、形心 (50,30)、尖角朝上；Φ6 平底刀（长 20），刀尖 z=18，刀轴 +Z。
3. 轮廓路径闭合：每边 12 段，共 36 段 / 37 个位姿，起点与终点重合于左下顶点 (35, 21.3397)。
4. 结果：三角环槽，槽底 z=18；中心三角岛与外圈顶面保持 z=20；槽宽 = 刀径 6。
5. 复用现有 worker 的逐段动画、最终结果、扫掠体、时间轴回放、暂停/重置、刀具显示开关。
6. 新增 `test_sim_triangle_ring_demo` 集成测试。

**非目标**

- 不做三角型腔（多圈向内偏置清除整块区域）。
- 不做参数输入界面（边长/朝向/刀径/切深固定）。
- 不抽取已有的单刀 worker。
- 不改仿真内核。

## 2. 场景参数

| 项 | 值 |
|---|---|
| 毛坯 | `[0,100] × [0,60] × [0,20]` 实心 Tri-Dexel |
| 刀具 | Φ6 平底刀，长 20，刀尖原点、刀轴 +Z |
| 三角形 | 边长 30、形心 (50,30)、尖角朝上 |
| 顶点 | 上 (50, 47.3205)、左下 (35, 21.3397)、右下 (65, 21.3397) |
| 走向 | 逆时针：左下 → 右下 → 上 → 左下 |
| 切深 | 刀尖 z=18（顶面 20） |
| 段数 | 每边 12 段，共 36 段 / 37 个位姿（闭合） |

几何结果：槽中心线为等边三角形（外接圆半径 10√3≈17.3205，内切圆半径 5√3≈8.6603）；槽内边界为向内偏 3 的三角形（内切圆半径 ≈5.6603，圆角半径 3），外边界为向外偏 3；中心岛与外圈顶面 z=20。

## 3. 架构与改动

沿用「平底刀铣方」链路：

```
Ribbon「仿真 → 三轴切削 → 平底刀铣三角」
    → CamxWindow.runTriangleRingDemo()
    → SimulationController::runTriangleRingDemo()   [Scenario::TriangleRing]
    → worker: buildTriangleRingDemo() → 逐段 MotionSegmentProcessor
    → 每段重建 dirty Chunk → 视口刷新 / 时间轴缓存
```

涉及文件：

- `src/Sim/Demo/three_axis_demo.h/.cpp`：新增 `TriangleRingDemo` 与 `buildTriangleRingDemo(double dexelStep, int segmentsPerSide = 12)`；位姿沿三条边均匀采样，首尾闭合。
- `src/Gui/SimulationController.h/.cpp`：`Scenario::TriangleRing`、`Q_INVOKABLE runTriangleRingDemo()`、`runWorkerTriangleRing()`；`kTriangleRingSegmentsPerSide = 12`、`kTriangleRingSegments = 36`；`startScenario` 映射 36 段与状态文本。
- `src/Gui/qml/Ribbon.qml`：三轴切削 actions 增加「平底刀铣三角」，图标映射 `play`，分发到 `runTriangleRingDemo`。
- `src/Gui/qml/CamxWindow.qml`：新增转发函数。
- `tests/sim/test_triangle_ring_demo.cpp` + `tests/sim/CMakeLists.txt`：注册 `test_sim_triangle_ring_demo` / `sim.triangle_ring_demo`。

**扫掠体**：按 3 条边分别调用 `SweptVolumeBuilder`，再合并成一个网格；每个三角形的出现步序按边偏移（第 k 边 +12·k）。60° 转角不参与单条边的包络，避免整条路径回退离散。

## 4. 测试要点

- 位姿：37 个；全部满足「到三角形三条边的最近距离 = 0」（即位于周界上）、z=18、刀轴 +Z；首尾均为 (35, 21.3397)；第 12/24 个位姿为右下/上顶点。
- 刀半径：网格最大半径 = 3.0（Φ6）。
- 逐段切削全部 `Applied`，`version == 36`，连续扫掠路径启用。
- 槽底：三条边中点与沿边采样点 z=18。
- 槽宽：三条边法向偏移 2 已切、偏移 4 未切。
- 中心岛：形心 (50,30)、(50,34)、(48,32) 顶面 z=20。
- 转角：上顶点外侧沿角平分线距顶点约 2 处已切、约 8 处未切（60° 转角按刀半径圆角）。
- 分边扫掠：每条边的连续包络可用，不触发离散回退。

## 5. 验收

1. 点击「平底刀铣三角」后界面不冻结，逐段出现三角环槽，刀具沿三边逆时针移动。
2. 完成状态显示 36/36 段，几何与上表一致。
3. 暂停/重置/只显示最终结果/扫掠体/刀具显示开关行为与现有演示一致。
4. `test_sim_triangle_ring_demo` 通过；全量 CTest 保持通过。

## 6. 风险

- 60° 尖角：逐段直线扫掠本身无问题；显示用分边构建避免整条包络回退。若某条边仍回退，退化为离散刀具拼接，几何结果不受影响。
- 三角环槽的 Dexel 角部会因刀半径自然呈圆角；测试使用容差 0.06，并让探针坐标经 0.5 mm 网格取整后仍离边界至少约 0.3 mm。
