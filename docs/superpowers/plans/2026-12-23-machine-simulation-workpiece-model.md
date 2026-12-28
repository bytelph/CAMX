# 机床仿真工件模型（理论模型）导入显示 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在「实测案例 → 机床仿真…」对话框中支持导入理论工件模型（STL），在机床主视口中与毛坯同坐标系显示，仅作对照、不参与切削。

**Architecture:** `GraphicsViewport` 新增独立 AIS 对象（沿用现有机床毛坯/刀具的 pending 输入字段模式）；`MachineSimulationController` 负责读取 STL、保存模型并在 `applyAxes` 中按 `state.workpieceWorld` 同步位姿；`MachineSimulationDialog` / `CamxWindow` 提供导入行与显示开关。

**Tech Stack:** C++17 / Qt 6 Quick (QML) / OCCT AIS；无新增测试框架（GUI 显示改动，验证以构建 + 手动检查为主）。

**Spec:** `docs/superpowers/specs/2026-12-23-machine-simulation-workpiece-model-design.md`

## Global Constraints

- 仅支持 STL（与毛坯一致），不引入 STEP/IGES。
- 不参与切削、不进时间轴、不改动 `SimulationController` / 切削内核。
- 遵循 `src/` 根包含约定（`#include "Gui/GraphicsViewport.h"` 等）。
- 构建：Windows + MSVC + Ninja；先用 `vcvars64.bat` 初始化环境。

## Review Focus

- 清除理论模型（空 URL）后，视口对象必须真正消失，且不清除已加载毛坯/机床。
- 重置仿真（`reset()`/`machineClear`）后重新加载机床，理论模型应恢复显示。
- 切换视图模式（机床 ↔ 普通 / 同框）时，理论模型只在机床可见时显示，位姿与毛坯一致。

---

### Task 1: GraphicsViewport 独立理论工件显示对象

**Files:**
- Modify: `src/Gui/GraphicsViewport.h`（`Input` 结构约 307-318 行；public API 约 213-225 行）
- Modify: `src/Gui/GraphicsViewport.cpp`（`synchronize()` 约 865-878 行；`render()` 约 1015-1060 行；renderer 类约 1880-1966 行；GUI API 约 3208-3240 行；成员约 2800-2805 行）
- Test: 无自动化测试；编译验证 + Task 4 手动验证

**Interfaces:**
- Produces:
  - `void GraphicsViewport::machineSetWorkpieceMesh(const camx::sim::TriMesh& mesh);`（空网格 = 清除）
  - `void GraphicsViewport::machineSetWorkpiecePose(const camx::sim::Mat4& workpieceWorld);`
  - `void GraphicsViewport::machineSetWorkpieceVisible(bool on);`

- [ ] **Step 1: 在 `GraphicsViewport.h` 的 `Input` 结构和 public 区添加接口与字段**

```cpp
// Input 结构末尾（pendingMachineClear/Fit 之后）
std::shared_ptr<camx::sim::TriMesh> pendingMachineWorkpieceMesh;
std::shared_ptr<camx::sim::Mat4> pendingMachineWorkpiecePose;
int pendingMachineWorkpieceVisible = -1;

// public（machineSetStockVisible 之后）
// 理论工件模型（工件坐标系内网格，仅显示，与毛坯共用装夹世界矩阵）。
void machineSetWorkpieceMesh(const camx::sim::TriMesh& mesh);
void machineSetWorkpiecePose(const camx::sim::Mat4& workpieceWorld);
void machineSetWorkpieceVisible(bool on);
```

- [ ] **Step 2: 在 `GraphicsViewport.cpp` GUI 线程 API 实现（`machineSetStockVisible` 后）**

```cpp
void GraphicsViewport::machineSetWorkpieceMesh(const camx::sim::TriMesh& mesh)
{
    m_input->pendingMachineWorkpieceMesh =
        std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::machineSetWorkpiecePose(const camx::sim::Mat4& workpieceWorld)
{
    m_input->pendingMachineWorkpiecePose =
        std::make_shared<camx::sim::Mat4>(workpieceWorld);
    update();
}

void GraphicsViewport::machineSetWorkpieceVisible(bool on)
{
    m_input->pendingMachineWorkpieceVisible = on ? 1 : 0;
    update();
}
```

并在 `GraphicsViewport::machineClear()` 中清空上述三个 pending 字段（`pendingMachineWorkpieceMesh.reset(); pendingMachineWorkpiecePose.reset(); pendingMachineWorkpieceVisible = -1;`）。

- [ ] **Step 3: renderer 成员与实现（仿 `m_machineStock`）**

在 renderer 类成员区添加：

```cpp
Mayo::GraphicsObjectPtr m_machineWorkpiece;      // 理论工件模型（仅显示）
bool m_machineWorkpieceVisible = true;
```

在 renderer 类添加方法（`setMachineStock` / `setMachineStockPose` / `applyMachineStockVisibility` 之后）：

```cpp
void setMachineWorkpiece(const camx::sim::TriMesh& mesh)
{
    if (!m_machineWorkpiece.IsNull()) {
        m_scene->eraseObject(m_machineWorkpiece);
        m_machineWorkpiece = Mayo::GraphicsObjectPtr();
    }
    if (mesh.triangles.empty()) {
        m_view->Invalidate();
        return;
    }
    const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
    if (shape.IsNull()) {
        m_view->Invalidate();
        return;
    }
    m_machineWorkpiece = Mayo::createDisplayObject(shape);
    if (!m_machineWorkpiece.IsNull()) {
        configureMachineObject(m_machineWorkpiece,
                               Quantity_Color(0.20f, 0.78f, 0.35f, Quantity_TOC_RGB), 0.35);
        if (m_machineWorkpieceVisible)
            addNonSelectableObject(m_machineWorkpiece);
    }
    m_view->Invalidate();
}

void setMachineWorkpiecePose(const camx::sim::Mat4& workpieceWorld)
{
    if (m_machineWorkpiece.IsNull()) return;
    m_scene->setObjectTransformation(m_machineWorkpiece, gpTrsfFromMat4(workpieceWorld));
    m_view->Invalidate();
}

void applyMachineWorkpieceVisibility(bool on)
{
    if (m_machineWorkpieceVisible == on) return;
    m_machineWorkpieceVisible = on;
    if (!m_machineWorkpiece.IsNull()) {
        if (on)
            addNonSelectableObject(m_machineWorkpiece);
        else
            m_scene->eraseObject(m_machineWorkpiece);
    }
    m_view->Invalidate();
}
```

- [ ] **Step 4: 接入 synchronize / render / clearMachine**

- `synchronize()` 中拷贝并清空三个 pending 字段（与 `pendingMachineStock*` 同处）。
- `render()` 中在 `pendingMachineStockVisible` 处理后按序消费：

```cpp
if (m_input.pendingMachineWorkpieceMesh) {
    this->setMachineWorkpiece(*m_input.pendingMachineWorkpieceMesh);
    m_input.pendingMachineWorkpieceMesh.reset();
}
if (m_input.pendingMachineWorkpiecePose) {
    this->setMachineWorkpiecePose(*m_input.pendingMachineWorkpiecePose);
    m_input.pendingMachineWorkpiecePose.reset();
}
if (m_input.pendingMachineWorkpieceVisible >= 0) {
    this->applyMachineWorkpieceVisibility(m_input.pendingMachineWorkpieceVisible != 0);
    m_input.pendingMachineWorkpieceVisible = -1;
}
```

- `clearMachine()` 中追加擦除 `m_machineWorkpiece` 并置空。

- [ ] **Step 5: 编译验证**

Run: 在 VS 开发环境（vcvars64）后执行项目现有 Ninja 构建命令（`cmake --build build`）。
Expected: `camx_gui` / `CAMX` 编译通过。

---

### Task 2: MachineSimulationController 工件模型 API 与位姿同步

**Files:**
- Modify: `src/Gui/MachineSimulationController.h`
- Modify: `src/Gui/MachineSimulationController.cpp`（`applyAxes` 约 1300-1330 行；`setMachineVisible` 约 593-613 行；`setViewport` 约 414-423 行；`onMachineImported` 约 848-860 行；`reset` 约 1476-1520 行）

**Interfaces:**
- Consumes: Task 1 的 `machineSetWorkpieceMesh/Pose/Visible`
- Produces:
  - `Q_PROPERTY(bool showWorkpiece READ showWorkpiece WRITE setShowWorkpiece NOTIFY showWorkpieceChanged)`（默认 `true`）
  - `Q_INVOKABLE void setWorkpieceModel(const QUrl& url);`（空 URL 清除；STL 读取失败 `reportError("工件模型 STL 读取失败：…")` 并保持原状态）

- [ ] **Step 1: 头文件新增属性/方法/成员**

```cpp
Q_PROPERTY(bool showWorkpiece READ showWorkpiece WRITE setShowWorkpiece
               NOTIFY showWorkpieceChanged)
bool showWorkpiece() const { return m_showWorkpiece; }
void setShowWorkpiece(bool show);
Q_INVOKABLE void setWorkpieceModel(const QUrl& url);
signals: void showWorkpieceChanged();
private:
    void updateWorkpieceDisplay(); // 按当前 m_import/m_lastAxes/m_machineVisible 下发位姿与可见性
    std::shared_ptr<const camx::sim::TriMesh> m_workpieceMesh;
    QString m_workpiecePath;
    bool m_showWorkpiece = true;
```

- [ ] **Step 2: 实现 `setWorkpieceModel`、`setShowWorkpiece`、`updateWorkpieceDisplay`**

- `setWorkpieceModel(url)`：`localPathFromUrl(url)` 为空 → 清空 `m_workpieceMesh`/`m_workpiecePath`，视口 `machineSetWorkpieceMesh(camx::sim::TriMesh{})` 并 `machineSetWorkpieceVisible(false)`。否则 `camx::sim::readStlFile(std::filesystem::path(path.toStdWString()))`，失败或 `triangles.empty()` 时 `reportError(QStringLiteral("工件模型 STL 读取失败：%1").arg(...))` 并直接返回（保留旧模型）；成功则保存网格与路径、`m_viewport->machineSetWorkpieceMesh(*m_workpieceMesh)`、调用 `updateWorkpieceDisplay()`。
- `setShowWorkpiece(show)`：更新字段、调用 `updateWorkpieceDisplay()`、`emit showWorkpieceChanged()`。
- `updateWorkpieceDisplay()`：若无视口直接返回；`pose` 在 `m_import` 有效且 `m_machineVisible` 时用 `m_hasLastAxes ? m_lastAxes : initialAxisValues(def)` 经 `evaluateKinematics(def, axes, {m_activeToolLength, m_workpieceOffset})` 取 `state.workpieceWorld`，否则单位阵；下发 pose；可见性 = `m_showWorkpiece && m_machineVisible && 网格非空`。

- [ ] **Step 3: 接入位姿/可见性/生命周期**

- `applyAxes()`：在 `machineSetStockPose(state.workpieceWorld)` 后追加 `m_viewport->machineSetWorkpiecePose(m_machineVisible ? state.workpieceWorld : camx::sim::Mat4::identity());`
- `setMachineVisible()`：设置字段后调用 `updateWorkpieceDisplay()`（覆盖隐藏时复位位姿/可见性）。
- `setViewport()`：新视口非空且已有 `m_workpieceMesh` 时先 `machineSetWorkpieceMesh(*m_workpieceMesh)` 再 `updateWorkpieceDisplay()`。
- `onMachineImported()`：`m_viewport->machineClear()` 之后、`applyAxes(initialAxisValues(def))` 附近，若已有 `m_workpieceMesh` 重新 `machineSetWorkpieceMesh(*m_workpieceMesh)` 并 `updateWorkpieceDisplay()`。
- `reset()`：**不**清空 `m_workpieceMesh` / `m_workpiecePath` / `m_showWorkpiece`（重新加载机床后由 `onMachineImported` 恢复显示）。

- [ ] **Step 4: 编译验证**

Run: `cmake --build build`（vcvars64 环境）
Expected: 编译通过。

---

### Task 3: QML 对话框与 CamxWindow 转发

**Files:**
- Modify: `src/Gui/qml/MachineSimulationDialog.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: Task 2 的 `setWorkpieceModel(QUrl)`、`showWorkpiece`
- Produces: `CamxWindow.setMachineWorkpiece(url)`、`CamxWindow.setMachineShowWorkpiece(on)`

- [ ] **Step 1: `CamxWindow.qml` 新增两个转发函数（`setMachineShowStock` 附近）**

```js
function setMachineWorkpiece(url) { machineSim.setWorkpieceModel(localFileUrl(url)) }
function setMachineShowWorkpiece(on) { machineSim.showWorkpiece = on }
```

- [ ] **Step 2: `MachineSimulationDialog.qml` 新增属性、导入行、显示复选框与 FileDialog**

- 属性：`property url workpieceUrl: ""`。
- 在毛坯行（`blankField` 所在 RowLayout）之后、输入源说明文字之前，添加始终可见的一行：

```qml
Text {
    text: "工件模型（理论模型，仅显示，与毛坯同坐标系）"
    color: dlg.textColor
    font.pixelSize: 12
    font.family: Theme.fontFamily
}
RowLayout {
    Layout.fillWidth: true
    spacing: 8
    TextField {
        id: workpieceField
        Layout.fillWidth: true
        height: 30
        text: dlg.displayPath(dlg.workpieceUrl)
        readOnly: true
        selectByMouse: true
        placeholderText: "工件 / 理论模型 STL（仅显示对照，不参与切削）"
        color: dlg.textColor
        placeholderTextColor: "#9aa0a8"
        font.pixelSize: 12
        font.family: Theme.fontFamily
        verticalAlignment: TextInput.AlignVCenter
        leftPadding: 8
        rightPadding: 8
        background: Rectangle {
            radius: 3
            color: "#ffffff"
            border.color: dlg.lineColor
            border.width: 1
        }
    }
    DialogButton {
        text: "浏览…"
        onClicked: workpieceFileDialog.open()
    }
    DialogButton {
        text: "清除"
        onClicked: {
            dlg.workpieceUrl = ""
            if (dlg.ownerWindow) dlg.ownerWindow.setMachineWorkpiece("")
        }
    }
}
```

- 显示开关 RowLayout 中 `showStockCheck` 后添加复选框：

```qml
CheckBox {
    id: showWorkpieceCheck
    text: "显示工件模型"
    checked: true
    font.pixelSize: 12
    font.family: Theme.fontFamily
    onToggled: if (dlg.ownerWindow) dlg.ownerWindow.setMachineShowWorkpiece(checked)
}
```

- `open()` 中同步显示开关并重新下发已选工件模型（若 `workpieceUrl` 非空）：

```js
if (ownerWindow) {
    ownerWindow.setMachineShowWorkpiece(showWorkpieceCheck.checked)
    if (workpieceUrl.toString() !== "")
        ownerWindow.setMachineWorkpiece(workpieceUrl)
}
```

- 新增 `FileDialog`：

```qml
FileDialog {
    id: workpieceFileDialog
    parentWindow: dlg
    title: "选择工件模型 STL"
    fileMode: FileDialog.OpenFile
    nameFilters: ["STL 模型 (*.stl *.STL)"]
    onAccepted: {
        dlg.workpieceUrl = selectedFile
        if (dlg.ownerWindow) dlg.ownerWindow.setMachineWorkpiece(selectedFile)
    }
}
```

- 不修改 `ready()` 与 `startSimulation()` 参数传递。

- [ ] **Step 3: 编译验证**

Run: `cmake --build build`
Expected: QML 资源重新打包、构建通过。

---

### Task 4: 整体验证

**Files:** 无改动

- [ ] **Step 1: 构建确认**

Run: `cmake --build build`（vcvars64 环境）
Expected: 无错误。

- [ ] **Step 2: 手动验证（运行 `build/run_camx.bat`）**

1. 「仿真 → 实测案例 → 机床仿真…」打开对话框，确认出现「工件模型（理论模型，仅显示）」行和「显示工件模型」复选框。
2. 浏览选择 STL 理论模型（如已有 STL：`docs/M18_CP.stl` 或 `docs/M18_MP.stl`），确认机床视口中出现半透明绿色模型，位于工件坐标系（与毛坯位置重合/对齐）。
3. 开始一次 NC/内置示例仿真：模型随装夹/转台运动，与毛坯同步；取消/勾选「显示工件模型」可切换显隐；确认切削结果不受影响。
4. 点击「清除」：理论模型消失，毛坯/机床保持。
5. 重置仿真后重新加载机床：理论模型恢复显示。
