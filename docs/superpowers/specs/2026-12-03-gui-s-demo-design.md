# GUI 五轴 S 件加工仿真（短设计）

- 日期：2026-12-03
- 目标：在现有 QML 界面中新增「仿真」模块，用当前 Tri-Dexel 内核跑一遍真五轴 S 件加工，并在 OCCT 视口中逐段播放材料去除结果。
- 依据：`docs/TriDexel_五轴切削仿真_边界重建与Chunk局部显示技术方案.md` §15–§17；历史 `SimulationController::setupS()` 的 S 件刀路定义。

## 1. 目标与非目标

**目标**
1. Ribbon 在 `AICAM` 后新增 `仿真` 标签，含 `S件加工仿真`、`精度`、`暂停`、`重置`。
2. 点击后在 worker 线程跑完 60 段真五轴刀路，视口逐段刷新已加工毛坯网格。
3. 提供进度/状态反馈（当前段/总段、精度、统计），完成后 toast 汇总。
4. 全程复用内核真实路径：`MotionSegmentProcessor` → 三方向事务布尔 → `ChunkManager` 脏块重建 → 网格显示。
5. `精度` 组提供 Dexel 步长下拉框（0.1 / 0.2 / 0.5 / 1 / 2 mm），下一次运行生效；状态浮层显示当前步长。0.1/0.2 mm 精度高但非常慢。
6. 仿真全程显示刀具：模板网格只上传一次，按每段位姿移动；完成/暂停后停在最后位姿，重置时清除。
7. `结果` 开关：开 = 只显示最终结果（运行中不刷新中间帧，结束时一次重建并显示）；关 = 逐段动画。变更在下次运行生效。
8. `扫掠` 开关：显示刀具沿 S 刀路的半透明扫掠包络（Topmost + 透明度，可透过毛坯看到隐藏部分）；已有缓存时立即显示/隐藏，否则下次运行构建。

**非目标（本轮不做）**
- 通用 STL/STEP 毛坯初始化（演示毛坯用解析实心长方体）。
- 刀具/刀柄 AIS 形状动画（只刷新工件网格）。
- 多刀、多工序、撤销、项目文件持久化。
- 在 GUI 线程执行布尔或网格重建。

## 2. 场景参数

| 项 | 值 |
|---|---|
| 毛坯 | `[0,200] × [0,80] × [0,40]` 实心 Tri-Dexel |
| Dexel 步长 | 1.0 mm（三方向独立网格） |
| Chunk | `chunkSize = 10 mm`，`haloCells = 1` |
| 刀具 | Φ6 球头刀，长 20，`revolveProfile(profile, 32, 8)` |
| S 中心线 | `x∈[20,180]`，`y = 40 + 18 sin(2π(x-20)/160)` |
| 槽底 | `z = 35` |
| 刀轴 | `a = -0.35 cos(k(x-20))`，`b = 0.35 sin(k(x-20))`，`dir = (sin b cos a, -sin a, cos a cos b)` |
| 段数 | 60（相邻采样点之间为一段） |
| 插值 | `maxLinearStep=1.0`，`maxAngularStep=0.05` |
| 采样路径 | 分类器因刀轴变化判定非单区间 → CPU 精确多区间 fallback（规则 #7 正确性优先） |

## 3. 架构

```
QML Ribbon「仿真」标签
        │ triggerAction
        ▼
CamxWindow.runSDemo()  ──►  SimulationController (GUI 线程, 每窗口一个)
                                   │ std::thread
                                   ▼
                         worker: 建毛坯 → 逐段 process
                                   │ 每段后 consumeDirtyChunks/rebuild/publish
                                   │ 合并可见 chunk 网格
                                   ▼
                         QMetaObject::invokeMethod(GUI) ──► viewport->simulationShowWorkpiece(mesh)
                                   ▼
                         GraphicsViewport (渲染线程) ──► Poly_Triangulation → AIS 显示
```

**关键决定**
- **每窗口一个 `SimulationController`**（QML 在 `CamxWindow` 内实例化），避免多窗口共享状态。
- **worker 线程**：`std::thread` + `std::atomic<bool>` 取消标志；GUI 只接收已完成的 `TriMesh` 快照。析构时置取消并 join。
- **逐段刷新**：`MotionSegmentProcessor::process(..., &chunks)` 内部 `markDirty`；worker 随后对返回的 dirty 块 `createSnapshot → rebuild → publish → markUploaded`，把 `ChunkMesh` 存入 `coord → mesh` 表；每段合并整表为一个 `TriMesh` 投递。帧率由计算耗时自然限制，必要时每 2 段投递一次。
- **初始帧**：worker 启动时对毛坯 AABB 标记 dirty 并重建全部块，投递第 0 帧（未加工毛坯）并 `FitAll`。
- **并行准备毛坯**：三方向 Dexel 网格在细分辨率（射线数 ≥ 20 万）时按 v 行分块并行填充；初始/最终全量 Chunk 的重建用 `AsyncChunkBuilder` 并行（有界队列），`publish/markUploaded` 仍由单一 worker 线程串行执行。
- **显示**：恢复 `src/Graphics/mesh_to_shape.*`（`TriMesh` → `Poly_Triangulation` 的 `TopoDS_Face`）；`GraphicsViewport` 新增独立的 `m_simWorkpiece` AIS 对象（与导入模型/导出/显示模式解耦），通过 `Input` 的 `pendingSimMesh/pendingSimClear/pendingSimFit` 交给渲染线程。
- **暂停/重置**：暂停置取消标志，worker 在当前段结束后退出，保留当前网格；重置清空仿真显示、`m_visible` 表与状态，回到空视口。
- **状态**：controller 暴露 `status/progress/running`，CamxWindow 在视口左下角显示小浮层；完成时 `NotificationManager` toast 汇总（段数/变更射线/耗时）。

## 4. 涉及文件

- 新增 `src/Gui/SimulationController.h/.cpp`
- 恢复 `src/Graphics/mesh_to_shape.h/.cpp`（HEAD 版本）
- 修改 `src/Gui/GraphicsViewport.h/.cpp`（仿真显示 API + Input + renderer）
- 修改 `src/Gui/CMakeLists.txt`（加入 controller，链接 `camx_sim`）
- 修改 `src/Main/main.cpp`（注册 `CAMX.Simulation.SimulationController`）
- 修改 `src/Gui/qml/Ribbon.qml`（新增标签/动作/图标分发）
- 修改 `src/Gui/qml/Viewport.qml`（暴露 `gfxViewport`）
- 修改 `src/Gui/qml/CamxWindow.qml`（实例化 controller、转发 run/pause/reset、状态浮层）

## 5. 风险与缓解

| 风险 | 缓解 |
|---|---|
| CPU 多区间 fallback 使 60 段耗时过长 | 1.0 mm Dexel、32×8 刀具网格、插值步长 1.0/0.05、10 mm Chunk；实测若 > 30 s 则降为 40 段或 1.5 mm 步长 |
| 逐段合并整表 O(块数×三角形) | 只合并非空块；60 段 × 数十块在毫秒量级，可接受 |
| OCCT 每次替换 MeshVS 对象开销 | 保持同一 AIS 对象、每帧重建 `Poly_Triangulation`；若卡顿则改为每 2–3 段投递 |
| 多窗口/析构竞态 | controller 每窗口独立；析构先 cancel 再 join；worker 只投递到 `this` 的队列 |
| 毛坯网格与 chunk 边界裂缝 | 复用 `ChunkManager` Halo 快照与全局采样参数；已有 `test_chunk_manager` 边界顶点一致性测试 |

## 6. 验收

1. 点击「S件加工仿真」后界面不冻结，视口显示毛坯并逐段出现 S 形槽。
2. 完成后状态显示 `Applied` 段数 = 60、变更射线数 > 0；S 槽几何在 `[20,180]×[10,70]` 范围内可见。
3. 暂停后停止推进并保留当前网格；重置后仿真对象清除。
4. 导入一个 STEP/STL 模型后运行仿真，两者可同时显示（仿真对象独立管理）。
