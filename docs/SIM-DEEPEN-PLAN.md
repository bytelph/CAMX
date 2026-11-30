# 仿真内核深化计划（Sim Deepen）

> 承接 `docs/SIM-KERNEL-PLAN.md`。仿真内核主路线（八叉树 + SDF，P0–P6）已完成、9 个单测全绿、接入视口显示。
> 本计划在**「深化仿真内核」**方向下继续推进：补齐五轴正确性、对标论文案例、补可视动画、做性能优化。

---

## 0. 现状与缺口（基于代码审读）

| 项 | 现状 | 缺口 |
|---|---|---|
| 刀轴插值 | `sweep.cpp` 的 `lerpPosture` 对刀轴做归一化 LERP | 大角度刀轴变化时角速度非均匀，且采样密度只按**位置**距离计算，纯旋转（刀尖几乎不动）会欠采样，扫掠包络漏采 |
| 旋转轴模型 | `Posture{position, direction}`，无 A/B/C | 无法表达转台五轴刀路（RTCP / 旋转轴摆角） |
| 圆弧指令 | `CircularInterp` 刀轴恒定，`tessellateArc` 离散为折线 | 刀轴不随圆弧同步变化（2.5D） |
| 论文案例 | 仅立方体/球体测试 + 视口硬编码 demo | 无论文三轴（130×70×30、Φ6 平底刀）/五轴（球头刀）案例对标与性能基线 |
| 视口 | 一次性 `simulate` 显示最终网格 | 无刀具模型、无逐段切削动画、无播放控制 |
| 性能 | CPU 单线程（点-三角距离已有 BVH 加速） | 无并行、无窄带进一步剔除、无 GPU/OpenVDB |

---

## 1. 里程碑

### D1 — 五轴刀轴正确插值（SLERP）与角度感知采样

- **目标**：刀轴用球面线性插值（SLERP，等价单位四元数最短弧），采样数同时考虑**位置距离**与**刀轴转角**（以刀具半径为臂长换算弧长），使纯旋转 / 大角度刀轴变化也能正确采样扫掠包络。
- **改动**：
  - `sweep.h/.cpp`：新增公开 `Vec3 slerpDirection(const Vec3& a, const Vec3& b, double t)`；`lerpPosture` 方向改用 SLERP；`sweepSamples` 改为 `max(dist, R·angle)` 取采样步数（`R = tool.diameter/2`）。
- **交付**：`tests/sim/test_sweep_5axis.cpp`。
- **验收**：SLERP 端点/中点/反平行（antiparallel）正确；纯 90° 旋转扫掠对 45° 平分线上的点判定为内部（旧实现漏采、判为外部）。
- **状态**：✅ 已完成。新增 `slerpDirection` + 角度感知 `sweepSamples`；新增 `test_sweep_5axis`（12 checks）；全量 10/10 测试通过。

### D2 — 旋转轴 / RTCP 位姿模型

- **目标**：引入旋转轴位姿（A/B/C 或轴角），支持五轴刀路（刀尖跟随 + 刀轴方向）；圆弧指令支持刀轴同步变化。
- **改动**：
  - `src/Sim/rotary.h`（新增，header-only，Qt-free）：`Vec3 rotaryToDirection(double a, double b, double c)`，约定「初始 +Z → 先绕 X=A、再绕 Y=B、最后绕 Z=C」（右手系，弧度）。仅做**姿态**换算，不含 RTCP 刀尖跟随/转台支点偏移（留待机床运动学）。
  - `simulation.h/.cpp`：`tessellateArc` 提升为公开接口，签名新增 `startDir/endDir`，刀轴沿圆弧做 SLERP（五轴圆弧；三轴时二者相等退化为恒定刀轴）；`buildCutPath` 圆弧分支传入 `current.direction, ins.target.direction`。
  - 决策：不扩展 `Posture` 为显式 A/B/C，保持 `Posture{position, direction}` 轻量模型；A/B/C 只作为「刀轴方向」的输入换算，够用即可。
- **交付**：`tests/sim/test_rotary_arc.cpp`（新增 `sim.rotary_arc`）：A/B/C 换算（B=+90°→+X、A=+90°→-Y、C 绕自身轴不变、B+C 组合）、五轴 90° 圆弧刀轴 SLERP 中点解析值、三轴圆弧刀轴恒定回归。
- **验收**：五轴刀路位姿正确；全量 11/11 测试通过。
- **状态**：✅ 已完成。

### D3 — 论文案例对标（三轴 + 五轴）

- **目标**：复现论文三轴案例（130×70×30 毛坯、Φ6 平底刀）与五轴案例（球头刀）；比对轮廓/拓扑与性能（单步布尔 1.1~1.7ms、面生成 14~112ms）。
- **改动**：
  - `tests/sim/bench_paper_case.cpp`（新增，ctest `sim.paper_case`）：三轴（直线往复挖槽 + Φ20 圆弧）与五轴（球头刀 B 摆角斜置直线）代表性刀路，逐段切除 + 每 100 步重构计时，`sampleSdf` 探针校验轮廓。
  - `src/Sim/simulation.{h,cpp}`：`buildCutPath` 提升为公开接口，供基准 / D4 动画逐段增量切除与计时。
  - 论文原始 NC 程序（235351/19853 行）不在仓库中，用代表性刀路复现「毛坯+刀具」；G 代码→CLData 导入器延后（属 Cam/Post 层）。
- **交付**：`docs/SIM-PAPER-BENCHMARK.md` 性能基线报告。
- **验收**：三轴/五轴跑通、轮廓探针一致、记录性能基线。
- **状态**：✅ 已完成。基线：单步布尔中位 18.8~34.7ms（论文 VDB 1.43~1.67ms，~13~21×），单步表面生成 32.6~56.5ms（论文 14~34ms，~2×）。根因是 `refineSdf` 细分时回放全部已累积切削段 → O(N²)（`first10→last10` 29→177ms / 55→298ms），列为 D5 首要优化项。

### D4 — 视口切削动画

- **目标**：渲染刀具 AIS 形状；逐指令切除 + 周期重构；QML 播放/暂停/单步。
- **改动**：`Gui` 侧 `SimulationController` + 刀具 AIS 显示 + 时间轴控制。
- **交付**：刀具模型 + 逐段动画 + 播放控制。
- **验收**：屏幕看到刀具沿刀路运动、毛坯逐段被切。
- **状态**：✅ 已完成。新增 `src/Gui/SimulationController.{h,cpp}`（QObject：`OctreeStock` + `buildCutPath` 切段 + `QTimer` 逐段推进，`setup/play/pause/stepForward/stepBackward/reset/seekTo`，`currentStep/totalSteps/playing/ready/status` 属性）；`GraphicsViewport` 新增 `simulationBegin/simulationShowWorkpiece/simulationMoveTool/simulationClear`（刀具 AIS 由 `Tool.profile` 回转母线 `GC_MakeArcOfCircle` 三点圆弧 + `BRepPrimAPI_MakeRevol` 绕 Z 轴 360° 生成，黄铜色区别于灰色工件；工件网格用 `shapeFromTriMesh` 替换显示，保留相机不 FitAll）；QML 新增 `SimulationBar.qml` 悬浮播放条 + `CamxWindow` 注入 `SimulationController` + `Ribbon`「仿真/几何仿真」的「开始/暂停/重置」接入控制器；`main.cpp` 注册 `CAMX.Simulation 1.0`。内置演示场景：60×40×20 毛坯 + Φ4 平底刀 + 两道平行槽（38 切削段）。

### D5 — 性能优化（原 P7）

- **目标**：先 profile 建基线 → OpenMP 并行点-三角距离/布尔 → 收紧窄带剔除 → 可选 GPU 计算着色器 / OpenVDB 后端。
- **改动**：
  - `src/Sim/octree_stock.{h,cpp}`：`OctreeStock` 新增 `cutBounds_`（与 `cuts_` 平行的扫掠体包围盒），`refineSdf` 用「点到包围盒距离 ≥ -d 即跳过」做**精确空间剪枝**，消除细分时对全部累积切削段的 O(N²) 回放。
  - `initialize` 重构为「满细分建结构 → 收集 262K 叶子 → `#pragma omp parallel for` 并行 `initCorners`（BVH 点-三角距离 + Dexel 符号）→ 串行自底向上合并」。
- **交付**：`docs/SIM-PAPER-BENCHMARK.md` §3.5/§5 优化对比。
- **验收**：init 5.2s→1.15s（4.5×）；布尔均值三轴 123→30.5ms、max 4742→642ms（7.4×），五轴均值 69.5→45.8ms、max 1567→263ms；8 探针 SDF 逐位不变（剪枝精确）；全量 12/12 测试通过。布尔中位 ~18~36ms 与论文 1.43~1.67ms 的剩余差距是**表示层**差异（叶子 8 角 SDF vs VDB 稠密窄带），非 O(N²)，见报告 §5.3。
- **状态**：✅ 已完成（bbox 剪枝 + OpenMP 并行初始化）。按步 OpenMP 布尔已尝试并**回退**（每步叶子仅 ~120 个，fork/join 开销 + 额外合并遍历使整体 2.7× 变慢），布尔保持串行。

---

## 2. 顺序与依赖

```
D1 ──▶ D2 ──▶ D3 ──▶ D4 ──▶ D5
正确性核心    论文验证    可观测性    性能
```

- D1+D2 是五轴正确性核心；D3 用论文案例验证；D4 提升可用性；D5 是性能。
- D5 可与 D3/D4 部分并行。

---

## 3. 测试与验收策略

- **单元测试**：SLERP 数学性质（端点/中点/反平行）、扫掠 SDF 纯旋转包络、包围盒包含性、旋转轴换算。
- **对标基准**：论文三轴/五轴案例，轮廓拓扑 + 性能（单步布尔、面生成耗时）。
- **回归**：保持现有 9 个单测全绿，新增测试不破坏 P0–P6 行为。
