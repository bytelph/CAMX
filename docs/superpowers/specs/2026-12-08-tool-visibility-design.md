# 仿真刀具显示/隐藏开关（短设计）

- 日期：2026-12-08
- 目标：在「仿真」页增加「显示刀具」开关，运行中可立即隐藏/显示正在运动的刀具模型，便于观察毛坯与刀路。
- 依据：现有仿真显示链路（`SimulationController` → `GraphicsViewport` 渲染线程 → Ribbon 开关组）。

## 1. 目标与非目标

**目标**

1. 「仿真」页新增「刀具」组与「显示刀具」开关，默认打开。
2. 切换立即生效：隐藏只影响显示，不影响仿真计算、逐段帧、时间轴回放或最终结果。
3. 隐藏期间刀具位姿照常更新；重新显示时刀具直接出现在当前位姿，无需重跑。
4. 运行中、只显示最终结果模式、拖动回放、暂停/重置下行为一致。
5. 收起态 Ribbon 菜单提供同名开关并回显状态。

**非目标**

- 不控制刀具库弹窗的 3D 装配预览（目前仍是占位）。
- 不做刀柄/夹持的显示控制（仿真只有刀具网格）。
- 不改变扫掠体开关、毛坯着色开关的既有行为。

## 2. 方案

**选定 A｜视口层可见性**

- `GraphicsViewport` 保留刀具 AIS 对象；隐藏时从场景 Erase，显示时重新 Add。
- 位姿更新（`setSimulationToolPose`）始终执行，仅控制是否在场景中。
- 控制器只持有并转发开关状态，不干预 worker 投递的帧。

**放弃的方案**

- B｜控制器层阻断刀具帧：要在实时帧、回放、最终结果三条路径分别判断，且隐藏后再显示时最终结果模式没有位姿可补发。
- C｜把隐藏并入仿真数据：混淆显示与计算语义。

## 3. 设计细节

### `SimulationController`

- 新增 `Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)`，默认 `true`。
- `setShowTool(bool)`：值变化时写入 `m_showTool`，调用 `viewport->simulationSetToolVisible(on)`，发信号。
- `setViewport()` 时把当前 `m_showTool` 同步给新视口。

### `GraphicsViewport`

- 新增公有方法 `void simulationSetToolVisible(bool on)`：写入 `Input::pendingSimToolVisible`（`int`，`-1` 表示无请求）。
- 渲染线程新增 `bool m_simToolVisible = true`，在处理输入时调用 `applySimulationToolVisibility(bool)`：
  - 显示：`m_simTool` 非空且当前未显示 → `m_scene->addObject(m_simTool)`，`m_view->Invalidate()`。
  - 隐藏：`m_simTool` 非空 → `m_scene->eraseObject(m_simTool)`，`m_view->Invalidate()`。
- `setSimulationTool(mesh)`：创建对象后仅当 `m_simToolVisible` 为真才 `addObject`。
- `setSimulationToolPose(pose)`：保持现有行为（无对象直接返回）；隐藏时仍更新变换。
- `clearSimulation()`：销毁刀具对象，但保留 `m_simToolVisible` 偏好。
- 开关状态不随 `startScenario()` / `reset()` 改变。

### QML

- 新增 `src/Gui/qml/ToolVisibilityToggle.qml`，照 `SweptVolumeToggle` 的样式：标题「刀具」，开关 + 文本「显示刀具 / 隐藏刀具」。
- `RibbonGroup.qml`：新增 `widget: "simTool"` 分支。
- `Ribbon.qml`：仿真页在「扫掠」之后、「控制」之前新增 `{ name: "刀具", widget: "simTool" }`；收起态菜单与 `isDisplayToggleOn/toggleDisplay` 增加 `toolVisible` 项，默认勾选。
- `CamxWindow.qml`：`function setSimulationToolVisible(on)` 与只读镜像 `simulationToolVisible`。
- `qml.qrc`：登记新 QML 文件。

## 4. 测试与验收

- 构建通过（`cmake --build build --config Release --target CAMX`）。
- 手动冒烟：
  1. 运行任一仿真，刀具显示；切换「显示刀具」关闭 → 刀具立即消失，毛坯继续更新。
  2. 运行中重新打开 → 刀具出现在当前位姿。
  3. 关闭后开始新一轮（含「只显示最终结果」）→ 全程无刀具；结束后打开 → 出现在终点位姿。
  4. 隐藏状态下拖动回放 → 无刀具；打开后切帧 → 刀具跟随所选帧位姿。
  5. 「重置」清空画面；开关状态保持。
- 现有 `ctest` 全量保持 35/35。

## 5. 风险

- OCCT `AisContext_eraseObject` 会 `Erase + Remove + ClearPrs`；重新 `addObject`（`Display`）需重建显示。若重新 Add 失败，改为仅 `Erase`（不用 `Remove`）并在显示时 `Display`，仍不重建对象。手动冒烟覆盖该路径。
