# 机床仿真：工件模型（理论模型）导入显示设计

- 日期：2026-12-23
- 范围：小改动
- 入口：「仿真 → 实测案例 → 机床仿真…」对话框（`MachineSimulationDialog.qml`）

## 目标

在机床仿真界面中增加「工件模型（理论模型）」导入：导入一个 STL 理论/成品模型，
仅用于在 3D 视口中显示对照，**不参与切削**。模型位于工件坐标系内，与毛坯使用
同一装夹/转台世界矩阵，因此与毛坯严格同坐标系并随转台一起运动。

## 非目标

- 不做理论模型与仿真结果的偏差/布尔比较。
- 不支持 STEP/IGES 等非 STL 格式（与毛坯 STL 保持一致，后续可扩展）。
- 不加入左侧树，不写入项目文件；不参与 ZMap/Tri-Dexel 切削与时间轴。
- 不在普通仿真视图、同框右侧「普通仿真」视口中显示（仅机床主视口）。

## 方案

考虑过三种做法：

1. **独立 AIS 对象（选用）**：`GraphicsViewport` 新增独立显示对象，读 STL → 半透明
   绿色网格；位姿复用 `state.workpieceWorld`，与静态毛坯同源变换。改动集中在
   `GraphicsViewport` / `MachineSimulationController` / `MachineSimulationDialog` /
   `CamxWindow`，不动切削内核。
2. 复用「导入模型」管线：会替换/冲突主视口当前导入的项目模型，且与机床显示/隐藏
   状态纠缠，需要保存恢复。
3. 塞进共享仿真分页显示：可在同框右侧同时显示，但侵入 `SimulationController`
   分页/切削页管理，复杂且影响现有显示。

选方案 1。

## 设计

### `GraphicsViewport`（独立 AIS 对象）

- 新增渲染线程对象 `m_machineWorkpiece`，与机床部件/刀具/静态毛坯并列，非可选、
  由 `machineClear` 清除。
- 新增 GUI 线程 API 与 `Input` 待处理字段（沿用现有 pending 字段模式）：
  - `machineSetWorkpieceMesh(const TriMesh&)`：清旧建新；空网格表示清除；
  - `machineSetWorkpiecePose(const Mat4&)`：应用工件装夹世界矩阵；
  - `machineSetWorkpieceVisible(bool)`：显示/隐藏。
- 外观：半透明绿色（与青蓝毛坯、紫色切削面、橙色刀具区分），非可选。
- `render()` 中按现有顺序消费 pending 字段；`synchronize()` 拷贝并清空。

### `MachineSimulationController`

- 新增 `Q_PROPERTY(bool showWorkpiece READ showWorkpiece WRITE setShowWorkpiece
  NOTIFY showWorkpieceChanged)`，默认 `true`。
- 新增 `Q_INVOKABLE void setWorkpieceModel(const QUrl& url)`：
  - 空 URL 等价于清除；否则用 `camx::sim::readStlFile` 同步读取 STL（失败时
    `reportError("工件模型 STL 读取失败：…")` 并保持原状态）；
  - 保存网格到 `m_workpieceMesh`、路径字符串到 `m_workpiecePath`（用于重新加载
    机床后恢复显示），向视口下发布网格与可见性，并立即按当前姿态应用位姿。
- 位姿同步：在 `applyAxes()` 中与静态毛坯相同，`machineVisible` 时下发
  `state.workpieceWorld`，否则单位阵；在 `setMachineVisible()` 切换时同样更新
  可见性与位姿。
- 可见性：`showWorkpiece && machineVisible && 网格非空`。
- `onMachineImported()` 与 `setViewport()` 在重建/切换视口后重新下发已加载的
  工件模型；`reset()` 不丢弃 `m_workpieceMesh`（重置后重新加载机床会恢复显示），
  仅由 `setWorkpieceModel("")` 清除。
- 姿态来源：无 `m_lastAxes` 时使用 `camx::sim::initialAxisValues(def)` 求
  `workpieceWorld`，保证加载模型后尚未仿真时也能正确显示。

### `MachineSimulationDialog.qml`

- 新增 `property url workpieceUrl: ""`（窗口生命周期内保留）。
- 在「输入源」下方始终显示一行「工件模型（理论模型，仅显示）」：只读路径框 +
  「浏览…」+「清除」；`FileDialog` 过滤 `*.stl`。选定/清除时写入 `workpieceUrl`
  并调用 `ownerWindow.setMachineWorkpiece(workpieceUrl)`。
- 「显示开关」行新增复选框「显示工件模型」（默认勾选），切换调用
  `ownerWindow.setMachineShowWorkpiece(checked)`；`open()` 时同步当前值。
- 该行对所有输入源（NC / 五轴示例 / 三轴示例）均可用，不影响 `ready()` 与
  启动参数。

### `CamxWindow.qml`

- 新增 `setMachineWorkpiece(url)` → `machineSim.setWorkpieceModel(localFileUrl(url))`
  与 `setMachineShowWorkpiece(on)` → `machineSim.showWorkpiece = on`。
- `openMachineSimulationForProgram` 不受影响。

## 验证

- CMake/Ninja 构建通过。
- 手动验证：在机床仿真对话框导入 STL 理论模型 → 视口显示半透明绿色模型；
  旋转/启动仿真时与毛坯同位并随转台运动；勾选/取消「显示工件模型」可切换显隐；
  「清除」后消失。
