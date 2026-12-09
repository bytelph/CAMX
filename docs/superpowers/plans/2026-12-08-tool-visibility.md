# 仿真刀具显示/隐藏开关 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在「仿真」页增加「显示刀具」开关，可在运行中立即隐藏/显示正在运动的刀具模型。

**Architecture:** 可见性放在视口渲染层：`GraphicsViewport` 保留刀具 AIS 对象，隐藏时 Erase、显示时重新 Add；位姿照常更新。`SimulationController` 只持有并转发 `showTool` 属性，不干预 worker 帧。QML 照搬现有扫掠体开关。

**Tech Stack:** C++17、Qt 6 Quick/QML、OCCT AIS、CMake。

**Spec:** `docs/superpowers/specs/2026-12-08-tool-visibility-design.md`

## Global Constraints

- 默认显示（`showTool = true`）；开关立即生效，且不随运行/重置/换场景改变。
- 只影响显示，不影响仿真计算、逐段帧、回放或最终结果。
- 隐藏期间位姿继续更新；重新显示时刀具出现在当前位姿。
- Sim 内核保持 Qt-free；include 约定 `#include "Gui/..."`。
- 构建：`cmake --build build --config Release --target CAMX`（VS 2022，已有 `build/` 缓存）。
- 回归：`ctest --test-dir build -C Release --output-on-failure`，期望 35/35。
- **不自动创建 git 提交；Commit 步骤只在用户明确要求时执行。**

## Review Focus

- **隐藏后首次运行**：不应出现刀具；运行中打开应立即出现在当前位姿 → Task 3 手动步骤 2–3。
- **换场景/重置后仍隐藏**：`startScenario`/`reset` 不改变开关偏好，新刀具对象保持不可见 → Task 3 手动步骤 5。
- **只显示最终结果模式**：隐藏时结束无刀具；打开后出现在终点位姿 → Task 3 手动步骤 4。
- **拖动回放**：隐藏时无刀具；打开后切帧刀具跟随所选帧位姿 → Task 3 手动步骤 6。
- **OCCT Remove/Display 往返**：反复隐藏/显示不得出现幽灵、重复对象或消失的刀具 → Task 3 手动步骤 7。

---

### Task 1: 视口层刀具可见性

**Files:**
- Modify: `src/Gui/GraphicsViewport.h`
- Modify: `src/Gui/GraphicsViewport.cpp`

**Interfaces:**
- Produces:
  ```cpp
  class GraphicsViewport {
  public:
      void simulationSetToolVisible(bool on);   // GUI 线程调用
  };
  ```
- Renderer 内部：`Input::pendingSimToolVisible`（`int`，`-1` 无请求）、`m_simToolVisible`（默认 `true`）、`applySimulationToolVisibility(bool)`。

- [ ] **Step 1: 在 `Input` 中增加请求字段**

`GraphicsViewport.h` 的 `struct Input` 内、`pendingSimToolPose` 之后加：

```cpp
        int pendingSimToolVisible = -1;   // 待切换的仿真刀具显示状态（0/1，-1=无请求）
```

- [ ] **Step 2: 声明公有方法**

`GraphicsViewport.h` 公有区、`simulationShowTool` 声明之后加：

```cpp
    // 显示/隐藏仿真刀具（只影响显示，不改变仿真状态）。
    void simulationSetToolVisible(bool on);
```

- [ ] **Step 3: 渲染线程处理可见性**

`GraphicsViewport.cpp` 渲染线程的输入处理中，紧跟 `pendingSimSmooth` 块之后加：

```cpp
        if (m_input.pendingSimToolVisible >= 0) {
            this->applySimulationToolVisibility(m_input.pendingSimToolVisible != 0);
            m_input.pendingSimToolVisible = -1;
        }
```

渲染器类成员（`m_simTool` 附近）加：

```cpp
    bool m_simToolVisible = true;   // 仿真刀具是否显示（偏好，不随场景清除）
```

在 `setSimulationTool` 之后加：

```cpp
    // 显示/隐藏刀具对象：仅从场景 Add/Erase，不销毁对象，保留其位姿。
    void applySimulationToolVisibility(bool on)
    {
        if (m_simToolVisible == on) return;
        m_simToolVisible = on;
        if (!m_simTool.IsNull()) {
            if (on)
                m_scene->addObject(m_simTool);
            else
                m_scene->eraseObject(m_simTool);
        }
        m_view->Invalidate();
    }
```

修改 `setSimulationTool`：创建对象并设置颜色/显示模式后，把无条件的 `m_scene->addObject(m_simTool);` 改为：

```cpp
            if (m_simToolVisible)
                m_scene->addObject(m_simTool);
```

- [ ] **Step 4: GUI 线程入口**

`GraphicsViewport.cpp` 的 `simulationShowTool` 之后加：

```cpp
void GraphicsViewport::simulationSetToolVisible(bool on)
{
    m_input->pendingSimToolVisible = on ? 1 : 0;
    update();
}
```

- [ ] **Step 5: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功。

- [ ] **Step 6: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/GraphicsViewport.h src/Gui/GraphicsViewport.cpp
git commit -m "feat(gui): add simulation tool visibility to viewport"
```

---

### Task 2: SimulationController 属性转发

**Files:**
- Modify: `src/Gui/SimulationController.h`
- Modify: `src/Gui/SimulationController.cpp`

**Interfaces:**
- Consumes: `GraphicsViewport::simulationSetToolVisible(bool)`（Task 1）。
- Produces:
  ```cpp
  Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)
  bool showTool() const;
  void setShowTool(bool on);
  ```

- [ ] **Step 1: 头文件属性**

`SimulationController.h` 的 `showSweptVolume` 属性块之后加：

```cpp
    // true: 视口显示仿真刀具；false: 隐藏。立即生效，不改变仿真计算。
    Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)
```

访问器区加：

```cpp
    bool showTool() const { return m_showTool; }
    void setShowTool(bool on);
```

信号区加：

```cpp
    void showToolChanged();
```

成员区（`m_showSweptVolume` 附近）加：

```cpp
    bool m_showTool = true;
```

- [ ] **Step 2: 实现 setter 与视口同步**

`SimulationController.cpp` 的 `setShowSweptVolume` 之后加：

```cpp
void SimulationController::setShowTool(bool on)
{
    if (m_showTool == on) return;
    m_showTool = on;
    if (m_viewport) m_viewport->simulationSetToolVisible(on);
    emit showToolChanged();
}
```

`setViewport` 在赋值后同步当前偏好：

```cpp
    if (m_viewport) m_viewport->simulationSetToolVisible(m_showTool);
```

- [ ] **Step 3: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功。

- [ ] **Step 4: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/SimulationController.h src/Gui/SimulationController.cpp
git commit -m "feat(gui): expose simulation showTool property"
```

---

### Task 3: QML 开关与手动验证

**Files:**
- Create: `src/Gui/qml/ToolVisibilityToggle.qml`
- Modify: `src/Gui/qml.qrc`
- Modify: `src/Gui/qml/RibbonGroup.qml`
- Modify: `src/Gui/qml/Ribbon.qml`
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `SimulationController::showTool` / `setShowTool`（Task 2）、`CamxWindow.setSimulationToolVisible(bool)`。
- Produces: Ribbon「仿真 → 刀具 → 显示刀具」开关；收起态菜单同名开关。

- [ ] **Step 1: 新增开关组件**

`src/Gui/qml/ToolVisibilityToggle.qml`，结构照 `SweptVolumeToggle.qml`：

```qml
import QtQuick
import CAMX.Theme 1.0

// 仿真刀具显示开关：开 = 视口显示运动刀具，关 = 隐藏（不影响仿真）。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationToolVisible / simulationToolVisible）
    property bool toolVisible: true

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 6

        Text {
            text: "刀具"
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        Row {
            spacing: 8

            Item {
                width: 44
                height: 22
                anchors.verticalCenter: parent.verticalCenter

                Rectangle {
                    anchors.fill: parent
                    radius: 11
                    color: root.toolVisible ? "#0e87c9" : Theme.borderLight
                    Behavior on color { ColorAnimation { duration: 120 } }
                }

                Rectangle {
                    width: 18
                    height: 18
                    radius: 9
                    y: 2
                    x: root.toolVisible ? parent.width - 20 : 2
                    color: "#ffffff"
                    Behavior on x {
                        NumberAnimation { duration: 120; easing.type: Easing.OutCubic }
                    }
                }

                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.target && root.target.setSimulationToolVisible)
                            root.target.setSimulationToolVisible(!root.toolVisible)
                    }
                }
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                text: root.toolVisible ? "显示刀具" : "隐藏刀具"
                color: Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }
    }
}
```

- [ ] **Step 2: 注册资源**

`src/Gui/qml.qrc` 在 `qml/SweptVolumeToggle.qml` 之后加：

```xml
        <file>qml/ToolVisibilityToggle.qml</file>
```

- [ ] **Step 3: RibbonGroup 增加 widget 分支**

`src/Gui/qml/RibbonGroup.qml`：

`contentArea.width` 的嵌套三元中增加 `simTool` 分支（放在 `simSweptVolume` 之后）：

```qml
             : (group.widget === "simSweptVolume" ? sweptVolumeToggle.width
             : (group.widget === "simTool" ? toolVisibilityToggle.width
             : (group.widget === "simSmoothShading" ? smoothShadingToggle.width
             : buttonsRow.width)))))))
```

注意同步增加右括号数量。

在 `sweptVolumeToggle` 之后加：

```qml
        // 仿真刀具显示开关
        ToolVisibilityToggle {
            id: toolVisibilityToggle
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simTool"
            target: group.host ? group.host.target : null
            toolVisible: (group.host && group.host.target)
                         ? group.host.target.simulationToolVisible : true
        }
```

- [ ] **Step 4: Ribbon 增加分组与收起态菜单**

`src/Gui/qml/Ribbon.qml`：

仿真标签 groups 在「扫掠」与「控制」之间加：

```qml
            { name: "刀具", widget: "simTool" },
```

`buildMenuModel` 在 `simSweptVolume` 分支后加：

```js
            } else if (group.widget === "simTool") {
                list.push({ type: "toggle", key: "toolVisible", text: "显示刀具" })
```

`isDisplayToggleOn` 在 `sweptVolume` 分支后加：

```js
        if (key === "toolVisible")
            return ribbon.target ? !!ribbon.target.simulationToolVisible : true
```

`toggleDisplay` 在 `sweptVolume` 分支后加：

```js
        else if (key === "toolVisible" && ribbon.target
                 && ribbon.target.setSimulationToolVisible)
            ribbon.target.setSimulationToolVisible(!ribbon.target.simulationToolVisible)
```

- [ ] **Step 5: CamxWindow 转发**

`src/Gui/qml/CamxWindow.qml`：

`setSimulationSweptVolume` 之后加：

```qml
    // 「仿真 → 刀具」：显示/隐藏运动刀具（只影响显示）。
    function setSimulationToolVisible(on) {
        simulation.showTool = on
    }
```

只读镜像区加：

```qml
    readonly property bool simulationToolVisible: simulation.showTool
```

- [ ] **Step 6: 构建与回归**

Run: `cmake --build build --config Release --target CAMX`
Expected: 构建成功（RCC 重新打包 qml.qrc）。

Run: `ctest --test-dir build -C Release --output-on-failure`
Expected: 35/35 通过。

- [ ] **Step 7: 手动冒烟验证**

Run: `build/run_camx.bat`

1. 仿真页出现「刀具」组与「显示刀具」开关，默认打开。
2. 运行「平底刀铣圆」：刀具可见；关闭开关 → 刀具立即消失，毛坯继续更新；重新打开 → 刀具出现在当前位姿。
3. 在运行开始前关闭开关，再运行 → 全程无刀具。
4. 打开「只显示最终结果」，关闭刀具开关后运行 → 结束无刀具；打开开关 → 刀具出现在终点位姿。
5. 保持关闭，点「重置」→ 画面清空、开关仍为关；再运行 → 仍无刀具。
6. 关闭刀具，运行后拖动时间轴 → 无刀具；打开开关后切帧 → 刀具跟随所选帧位姿。
7. 连续快速切换开关 5 次 → 无残影、无重复刀具、无消失异常。

- [ ] **Step 8: Commit（仅在用户要求时执行）**

```bash
git add src/Gui/qml/ToolVisibilityToggle.qml src/Gui/qml.qrc \
        src/Gui/qml/RibbonGroup.qml src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): add simulation tool visibility toggle to ribbon"
```

---

## Self-Review

- **Spec coverage**：视口层可见性 → Task 1；控制器属性/同步 → Task 2；Ribbon 开关、收起态菜单、CamxWindow、qrc → Task 3；默认/保持/重置行为 → Global Constraints + Task 3 手动步骤。
- **类型一致性**：`simulationSetToolVisible(bool)`、`showTool` / `setShowTool`、`simulationToolVisible` / `setSimulationToolVisible(bool)` 在各任务中名称一致。
- **Review Focus 覆盖**：5 条全部对应 Task 3 手动冒烟步骤，无自动化测试（渲染线程/OCCT 无 headless 测试夹具，设计已接受）。
- **比例**：仅固定接口、组件骨架与验证步骤，未转录大段实现。
