import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// 左侧项目树：透明底板悬浮在 3D 视口之上，分「模型」「操作」两个标签页。
//   · 模型：列出已导入的模型（每个文件一个节点，可点眼睛切换显示/隐藏、点击选中）。
//   · 操作：工序/设置/结果的占位树（尚未接入 CAM 内核）。
// 右上角「« / »」按钮折叠/展开面板；右缘可拖拽改变展开宽度。
Rectangle {
    id: panel
    color: "transparent"
    radius: 6
    border.color: panel.hovered ? Qt.rgba(0, 0, 0, 0.14) : "transparent"
    border.width: 1

    // 中央视口（Viewport）：提供模型列表与显示/隐藏、选中能力
    property var viewport: null
    // CAM 控制器（CamController）：提供工序列表与选中能力
    property var cam: null
    // 几何体节点列表（创建几何体对话框创建，属当前项目）
    property var geometryNodes: []

    // 当前标签页：0 = 模型，1 = 操作
    property int activeTab: 0

    // 折叠状态与展开宽度：右上角按钮切换折叠；右缘把手拖动改变展开宽度。
    property bool collapsed: false
    property int expandedWidth: 260
    readonly property int collapsedWidth: 30
    // 是否悬停：无鼠标 → 全透明；悬停 → 半透明白底（由 HoverHandler 维护）。
    property bool hovered: false
    // 强制不透明：右侧有弹出面板（如 APT 刀路面板）打开时置 true，让树面板保持实底，
    // 避免后面的弹出窗口内容透过树面板显示。由 CamxWindow 根据 aptPanel.visible 绑定。
    property bool forceOpaque: false

    width: collapsed ? collapsedWidth : expandedWidth
    Behavior on width { NumberAnimation { duration: 160; easing.type: Easing.OutCubic } }

    // 半透明白底：随悬停淡入淡出（离开 0 / 悬停 0.9 / 强制不透明 1.0），文字层不受其透明度影响。
    Rectangle {
        anchors.fill: parent
        radius: panel.radius
        color: "#ffffff"
        opacity: panel.forceOpaque ? 1.0 : (panel.hovered ? 0.9 : 0.0)
        Behavior on opacity { NumberAnimation { duration: 150 } }
    }

    // 内容层：折叠时隐藏，仅保留右上角展开按钮
    Column {
        anchors.fill: parent
        anchors.margins: 4
        visible: !panel.collapsed

        // 面板标题
        Text {
            width: parent.width - 24   // 留出右上角折叠按钮空间
            height: 28
            text: "项目"
            color: "#1a1a1a"
            font.pixelSize: 12
            font.bold: true
            font.family: Theme.fontFamily
            verticalAlignment: Text.AlignVCenter
            leftPadding: 10
        }

        // 标签头：模型 / 操作
        Row {
            id: tabHeader
            width: parent.width
            height: 26

            // —— 模型标签 ——（固定宽度、左对齐紧凑排列；拉伸时留白而不拉开）
            Item {
                width: 64
                height: parent.height
                Text {
                    anchors.centerIn: parent
                    text: "模型"
                    color: panel.activeTab === 0 ? "#1a1a1a" : "#8a8a8a"
                    font.pixelSize: 12
                    font.bold: panel.activeTab === 0
                    font.family: Theme.fontFamily
                }
                Rectangle {
                    anchors.bottom: parent.bottom
                    anchors.horizontalCenter: parent.horizontalCenter
                    width: panel.activeTab === 0 ? 40 : 0
                    height: 2
                    color: "#2f6fd0"
                    Behavior on width { NumberAnimation { duration: 120 } }
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: panel.activeTab = 0
                }
            }

            // —— 操作标签 ——
            Item {
                width: 64
                height: parent.height
                Text {
                    anchors.centerIn: parent
                    text: "操作"
                    color: panel.activeTab === 1 ? "#1a1a1a" : "#8a8a8a"
                    font.pixelSize: 12
                    font.bold: panel.activeTab === 1
                    font.family: Theme.fontFamily
                }
                Rectangle {
                    anchors.bottom: parent.bottom
                    anchors.horizontalCenter: parent.horizontalCenter
                    width: panel.activeTab === 1 ? 40 : 0
                    height: 2
                    color: "#2f6fd0"
                    Behavior on width { NumberAnimation { duration: 120 } }
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: panel.activeTab = 1
                }
            }
        }

        // 内容区（标题 28 + 标签头 26 + 上下边距 8 + 间隙 4 = 66）
        Item {
            width: parent.width
            height: Math.max(0, panel.height - 66)
            clip: true

            // —— 模型标签页：已导入模型列表 ——
            ListView {
                id: modelList
                anchors.fill: parent
                clip: true
                visible: panel.activeTab === 0
                model: panel.viewport ? panel.viewport.models : []
                delegate: modelDelegate
                spacing: 1
                ScrollBar.vertical: ScrollBar { }

                // 空态提示
                Text {
                    anchors.fill: parent
                    visible: modelList.count === 0
                    text: "尚未导入模型\n（文件 → 导入模型，可多选）"
                    color: "#8a8a8a"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                    lineHeight: 1.4
                }
            }

            // —— 操作标签页：工序 / 设置 / 结果占位树 ——
            Column {
                anchors.fill: parent
                visible: panel.activeTab === 1

                TreeSection {
                    title: "几何体 (Geometry)"
                    expanded: true

                    Repeater {
                        model: panel.geometryNodes
                        TreeRow {
                            label: modelData.userName + "  ·  " + modelData.subtype
                            level: 1
                        }
                    }

                    Text {
                        width: parent.width
                        height: 22
                        leftPadding: 30
                        verticalAlignment: Text.AlignVCenter
                        visible: panel.geometryNodes.length === 0
                        text: "暂无几何体（CAM → 插入 → 创建几何）"
                        color: "#9a9a9a"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                        elide: Text.ElideRight
                    }
                }
                TreeSection {
                    title: "设置 (Setup)"
                    expanded: true
                    TreeRow { label: "毛坯 (Stock)"; level: 1 }
                    TreeRow { label: "刀具库"; level: 1 }
                }
                TreeSection {
                    title: "工序 (Operations)"
                    expanded: true

                    ListView {
                        id: operationList
                        width: parent.width
                        height: Math.min(contentHeight, 240)
                        clip: true
                        interactive: false
                        model: panel.cam ? panel.cam.operations : []
                        delegate: Rectangle {
                            id: operationRow
                            width: ListView.view.width
                            height: 26
                            radius: 3
                            readonly property bool current:
                                panel.cam && panel.cam.currentOperationId === modelData.id
                            color: current ? "#d6e4f7"
                                 : (opMouse.containsMouse ? "#d8d8d8" : "transparent")

                            MouseArea {
                                id: opMouse
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                acceptedButtons: Qt.LeftButton | Qt.RightButton
                                onClicked: function(mouse) {
                                    if (!panel.cam)
                                        return
                                    if (mouse.button === Qt.RightButton) {
                                        // 只有 APT 刀路节点提供「仿真」右键菜单
                                        if (modelData.apt === true)
                                            opMenu.popup()
                                    } else {
                                        panel.cam.selectOperation(modelData.id)
                                    }
                                }
                            }

                            // 右键菜单：APT 刀路节点 → 仿真 / 停止仿真
                            Menu {
                                id: opMenu
                                MenuItem {
                                    text: panel.cam && panel.cam.aptSimulation.running
                                          ? "停止仿真" : "仿真"
                                    onTriggered: {
                                        if (!panel.cam)
                                            return
                                        if (panel.cam.aptSimulation.running)
                                            panel.cam.stopAptSimulation()
                                        else
                                            panel.cam.startAptSimulation()
                                    }
                                }
                            }

                            // 工序状态圆点：有效=绿，失败=红，未生成=灰
                            Rectangle {
                                id: stateDot
                                anchors.left: parent.left
                                anchors.leftMargin: 12
                                anchors.verticalCenter: parent.verticalCenter
                                width: 8
                                height: 8
                                radius: 4
                                color: modelData.state === "valid" ? "#3a9a4a"
                                     : (modelData.state === "failed" ? "#c8423a"
                                     : (modelData.state === "out_of_date" ? "#d9a12b" : "#9aa0a8"))
                            }

                            Text {
                                anchors.left: stateDot.right
                                anchors.leftMargin: 6
                                anchors.right: parent.right
                                anchors.rightMargin: 6
                                anchors.verticalCenter: parent.verticalCenter
                                text: modelData.name + " · " + modelData.stateText
                                color: "#333333"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                elide: Text.ElideRight
                            }
                        }
                    }

                    Text {
                        width: parent.width
                        height: 22
                        leftPadding: 30
                        verticalAlignment: Text.AlignVCenter
                        visible: !panel.cam || panel.cam.operations.length === 0
                        text: "暂无工序（CAM → 插入 → 创建工序）"
                        color: "#9a9a9a"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                        elide: Text.ElideRight
                    }
                }
                TreeSection {
                    title: "结果"
                    expanded: true
                    TreeRow { label: "仿真结果"; level: 1 }
                    TreeRow { label: "测量报告"; level: 1 }
                }
            }
        }
    }

    // 右缘拉伸把手：拖拽改变展开宽度（折叠时隐藏）
    MouseArea {
        id: resizeHandle
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.bottom: parent.bottom
        width: 5
        visible: !panel.collapsed
        cursorShape: Qt.SizeHorCursor
        property real pressX: 0
        property int startWidth: 0
        onPressed: {
            pressX = mapToItem(null, mouseX, 0).x
            startWidth = panel.expandedWidth
        }
        onPositionChanged: {
            if (pressed) {
                var gx = mapToItem(null, mouseX, 0).x
                panel.expandedWidth = Math.max(200, Math.min(560, startWidth + (gx - pressX)))
            }
        }
    }

    // 折叠/展开按钮（右上角；折叠时落在窄条顶部）。声明在把手之后，确保点击时优先命中。
    Rectangle {
        id: collapseButton
        anchors.top: parent.top
        anchors.right: parent.right
        anchors.topMargin: 4
        anchors.rightMargin: panel.collapsed ? 3 : 4
        width: panel.collapsed ? 24 : 20
        height: 20
        radius: 3
        color: collapseMouse.containsMouse ? "#eef1f5" : "transparent"
        border.color: Qt.rgba(0, 0, 0, 0.16)
        border.width: 1
        Text {
            anchors.centerIn: parent
            text: panel.collapsed ? "»" : "«"
            color: "#4b5563"
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        MouseArea {
            id: collapseMouse
            anchors.fill: parent
            hoverEnabled: true
            cursorShape: Qt.PointingHandCursor
            onClicked: panel.collapsed = !panel.collapsed
        }
    }

    // 悬停检测：驱动半透明白底的淡入淡出（覆盖整个面板，含透明空白区）。
    HoverHandler {
        id: panelHover
        onHoveredChanged: panel.hovered = hovered
    }

    // 模型列表行：选中高亮；点击选中，点眼睛切换显示/隐藏
    Component {
        id: modelDelegate
        Rectangle {
            id: modelRow
            width: ListView.view.width
            height: 26
            radius: 3
            color: modelData.selected ? "#d6e4f7"
                 : (rowMouse.containsMouse ? "#d8d8d8" : "transparent")

            // 行点击（选中）——先声明，让眼睛开关叠在其上拦截点击
            MouseArea {
                id: rowMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: { if (panel.viewport) panel.viewport.selectModel(modelData.id) }
            }

            // 眼睛（可见性）开关：勾选 = 显示
            Rectangle {
                id: eye
                anchors.left: parent.left
                anchors.leftMargin: 6
                anchors.verticalCenter: parent.verticalCenter
                width: 16
                height: 16
                radius: 3
                color: modelData.visible ? "#2f6fd0" : "transparent"
                border.color: "#9a9a9a"
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: modelData.visible ? "✓" : ""
                    color: "#ffffff"
                    font.pixelSize: 10
                    font.bold: true
                    font.family: Theme.fontFamily
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: { if (panel.viewport) panel.viewport.setModelVisible(modelData.id, !modelData.visible) }
                }
            }

            // 模型名
            Text {
                anchors.left: eye.right
                anchors.leftMargin: 8
                anchors.right: parent.right
                anchors.rightMargin: 6
                anchors.verticalCenter: parent.verticalCenter
                text: modelData.name
                color: "#333333"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                elide: Text.ElideRight
            }
        }
    }
}
