# 机床仿真树 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在左侧树形工作区新增始终显示的“机床仿真”根节点及其子树，支持程序节点动态增删改、机床模型右键选择、夹具/毛坯 STL 导入、刀具库点击打开。

**Architecture:** 纯 QML（方案 A）。扩展 `TreeSection`/`TreeRow` 的选中态与鼠标信号；在 `ProjectPanel.qml` 中维护程序树数组并用 `Repeater` 渲染；`CamxWindow.qml` 通过 `ownerWindow` 属性把窗口能力（刀具库、机床选择、机床列表）传给面板。

**Tech Stack:** Qt 6 Quick/QML、QtQuick.Controls、QtQuick.Dialogs。

**Spec:** `docs/superpowers/specs/2026-12-23-machine-simulation-tree-design.md`

## Global Constraints

- 仅修改 `src/Gui/qml/` 下的 QML 文件，不改 C++。
- 保持 `src/` 根路径 include 约定与现有视觉风格（浅灰面板、Theme 字体）。
- 不提交（commit）除非用户明确要求。

## Review Focus

- 右键菜单应出现在鼠标位置且鼠标坐标相对被点击的行。
- 新增/删除/重命名程序节点后 Repeater 必须刷新（整体替换 `programs` 数组）。
- 空的程序组与空的“程序”节点仍需显示展开箭头。
- 删除含子程序的程序组时，子程序一并移除。
- 机床模型对话框在没有可用机床文件或用户取消时不应报错。

---

### Task 1: 扩展 TreeSection 与 TreeRow 交互能力

**Files:**
- Modify: `src/Gui/qml/TreeSection.qml`
- Modify: `src/Gui/qml/TreeRow.qml`

**Interfaces:**
- `TreeSection`: 新增 `selected: bool`、`showAddButton: bool`、`forceExpandable: bool`；信号 `clicked()`、`contextMenuRequested(Item source, real x, real y)`、`addRequested(Item source, real x, real y)`。
- `TreeRow`: 新增 `detail: string`、`selected: bool`；信号 `clicked()`、`contextMenuRequested(Item source, real x, real y)`。

- [ ] **Step 1:** 在 `TreeSection.qml` 增加上述属性/信号，背景按 selected/hover 着色，左键切换展开并发 `clicked`，右键发 `contextMenuRequested`，悬停显示 `+` 按钮并发 `addRequested`；箭头显示条件加 `forceExpandable`。
- [ ] **Step 2:** 在 `TreeRow.qml` 增加 `detail`/`selected` 与信号，左键发 `clicked`，右键发 `contextMenuRequested`；detail 右侧省略显示。
- [ ] **Step 3:** 构建/检查 QML 无语法错误。

### Task 2: ProjectPanel 新增“机床仿真”子树与动态程序树

**Files:**
- Modify: `src/Gui/qml/ProjectPanel.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- `ProjectPanel` 新增 `property var ownerWindow: null`。
- 节点 id：`machineModel`、`ncSystem`、`fixture`、`stock`、`wcs`、`program`、`toolLib` 等；程序节点 id 动态生成。

- [ ] **Step 1:** 在“项目”树后加入“机床仿真”根节点及静态子节点。
- [ ] **Step 2:** 实现程序树状态 `programs`、`selectedId` 与增删改函数，使用 `Repeater` + `forceExpandable` 渲染程序组/程序节点，接右键菜单与 `+` 按钮。
- [ ] **Step 3:** 刀具库行点击调用 `ownerWindow.openToolLibrary()`；`CamxWindow.qml` 给 ProjectPanel 设 `ownerWindow: root`。

### Task 3: 机床模型选择对话框与夹具/毛坯 STL 导入

**Files:**
- Modify: `src/Gui/qml/ProjectPanel.qml`

- [ ] **Step 1:** 机床模型行右键菜单“选择机床模型…”打开模态对话框：列出 `ownerWindow.machineFiles()`、刷新、浏览 `.qmch`、确定后 `selectMachine`（库内）或 `loadMachineFile`（自定义路径）；行 detail 显示选中机床文件名。
- [ ] **Step 2:** 夹具/毛坯右键菜单“导入 STL…”/“清除”，`FileDialog` 过滤 `.stl`，选定后记录路径并在行 detail 显示文件名。
- [ ] **Step 3:** 重命名弹窗（程序组/程序节点），回车确定、Esc 取消。
- [ ] **Step 4:** 构建并运行检查 QML 加载无报错。
