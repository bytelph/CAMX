import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// ribbon 工具组：按钮在上、分类标题在下（标题紧贴组的下边框），左侧可选分割线。
// rows = 1 时按钮排成一行；rows = 2 时按两行排布（缩短超长工具组的横向占用）。
// 图标映射与动作分发已上移到 Ribbon（host.iconForAction / host.triggerAction），
// 使展开态按钮与收起态下拉菜单共用同一套命令逻辑。
//
// widget 取值：
//   ""        = 常规按钮组（buttonsGrid）
//   "displayMode" = 显示模式图标按钮组（形状 + 网格，选项来自 host.shapeModes/host.meshModes）
//   "pickMode"  = 拾取模式图标按钮组（PickModeSelector）
//   "display"   = 显示开关组（网格 / 坐标系，DisplayToggles）
//   "simResolution" = 仿真 Dexel 步长选择（ResolutionSelector）
//   "simResultMode" = 仿真结果模式开关（ResultModeToggle）
//   "simSweptVolume" = 扫掠体显示开关（SweptVolumeToggle）
//   "simSmoothShading" = 毛坯着色模式开关（SmoothShadingToggle）
Item {
    id: group
    property string title: ""
    property var actions: []
    property int rows: 1           // 常规按钮组的行数（1 或 2）
    property bool large: false     // 大图标按钮（图标在上、文字在下），用于「插入」等工具栏
    // 组右下角的分类切换（如 AICAM 工序分类列表）：cornerOptions 为候选名称，
    // cornerSelected 为当前序号；点击后调用 host.selectStrategyCategory(index)。
    property var cornerOptions: []
    property int cornerSelected: 0
    property bool showDivider: false
    property string widget: ""      // 见上方注释
    property int columns: 1         // actionGrid 每行列数
    property var viewport: null     // 显示模式/拾取控件的目标视口（Viewport）
    property var host: null         // 所属 Ribbon（提供图标映射与动作分发）

    readonly property int buttonColumns: group.rows > 1
                                         ? Math.ceil(group.actions.length / group.rows)
                                         : Math.max(1, group.actions.length)

    implicitWidth: contentArea.width + (group.showDivider ? 13 : 0)

    // 组间分割线
    Rectangle {
        id: divider
        width: group.showDivider ? 1 : 0
        color: Theme.borderLight
        anchors.left: parent.left
        anchors.top: parent.top
        anchors.bottom: parent.bottom
        anchors.topMargin: 8
        anchors.bottomMargin: 8
    }

    // 内容区：位于分割线右侧，撑满组的高度；按钮靠上、分类标题靠下边框
    Item {
        id: contentArea
        width: {
            switch (group.widget) {
            case "displayMode": return displayModeSelector.width
            case "pickMode": return pickModeSelector.width
            case "display": return displayToggles.width
            case "simModel": return axisModelSelector.width
            case "simPlaybackSpeed": return playbackSpeedSlider.width
            case "simResolution": return resolutionSelector.width
            case "simResultMode": return resultModeToggle.width
            case "simSweptVolume": return sweptVolumeToggle.width
            case "simTool": return toolVisibilityToggle.width
            case "simSmoothShading": return smoothShadingToggle.width
            case "simMode": return machineModeSelector.width
            case "simMachine": return machineSelector.width + 10 + machineDoorButton.width
            case "actionGrid": return actionsGrid.width
            case "simModelPrecision": return modelPrecisionPanel.width
            case "simDisplay": return displayPanel.width
            case "simControl": return controlPanel.width
            default: return buttonsGrid.width
            }
        }
        anchors.left: divider.right
        anchors.leftMargin: group.showDivider ? 12 : 0
        anchors.top: parent.top
        anchors.bottom: parent.bottom

        // 两行动作网格（如三轴切削 3 列 × 2 行）
        Grid {
            id: actionsGrid
            anchors.top: parent.top
            anchors.topMargin: 4
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "actionGrid"
            columns: Math.max(1, group.columns)
            spacing: 2
            Repeater {
                model: group.actions
                RibbonButton {
                    text: modelData
                    icon: group.host ? group.host.iconForAction(modelData) : ""
                    onClicked: if (group.host) group.host.triggerAction(modelData)
                }
            }
        }

        // 模型 + 精度上下两行
        SimModelPrecisionPanel {
            id: modelPrecisionPanel
            anchors.top: parent.top
            anchors.topMargin: 12
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simModelPrecision"
            target: group.host ? group.host.target : null
            modelKind: (group.host && group.host.target)
                       ? group.host.target.simulationThreeAxisModel : 0
            resolution: (group.host && group.host.target)
                        ? group.host.target.simulationResolution : 1.0
            running: (group.host && group.host.target)
                     ? group.host.target.simulationRunning : false
        }

        // 结果 / 毛坯 / 扫掠 / 刀具 2x2 两行
        SimDisplayPanel {
            id: displayPanel
            anchors.top: parent.top
            anchors.topMargin: 6
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simDisplay"
            target: group.host ? group.host.target : null
        }

        // 控制按钮 + 播放速度上下两行
        SimControlPanel {
            id: controlPanel
            anchors.top: parent.top
            anchors.topMargin: 4
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simControl"
            host: group.host
            target: group.host ? group.host.target : null
            actions: group.actions
        }

        // 仿真模式切换（普通仿真 / 机床仿真）
        MachineModeSelector {
            id: machineModeSelector
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simMode"
            target: group.host ? group.host.target : null
            viewMode: (group.host && group.host.target)
                      ? group.host.target.viewMode : 0
        }

        // 机床选择 + 开门按钮（机床仿真模式）
        MachineSelector {
            id: machineSelector
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.left: parent.left
            visible: group.widget === "simMachine"
            target: group.host ? group.host.target : null
            machines: (group.host && group.host.target)
                      ? group.host.target.availableMachines : []
            selectedPath: (group.host && group.host.target)
                          ? group.host.target.selectedMachinePath : ""
        }
        MachineDoorButton {
            id: machineDoorButton
            anchors.left: machineSelector.right
            anchors.leftMargin: 10
            anchors.top: parent.top
            anchors.topMargin: 14
            visible: group.widget === "simMachine"
            target: group.host ? group.host.target : null
        }

        // 显示模式图标按钮组（形状 + 网格）
        DisplayModeSelector {
            id: displayModeSelector
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "displayMode"
            viewport: group.viewport
            displayMode: group.viewport ? group.viewport.displayMode : 0
            shapeModes: group.host ? group.host.shapeModes : []
            meshModes: group.host ? group.host.meshModes : []
        }

        // 拾取模式图标按钮组（无/体/面/边/点）
        PickModeSelector {
            id: pickModeSelector
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "pickMode"
            viewport: group.viewport
            pickMode: group.viewport ? group.viewport.pickMode : 2
        }

        // 动画/面片更新播放速度滑块（不影响底层仿真）
        PlaybackSpeedSlider {
            id: playbackSpeedSlider
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simPlaybackSpeed"
            target: group.host ? group.host.target : null
            speed: (group.host && group.host.target)
                   ? group.host.target.simulationPlaybackSpeed : 1.0
        }

        // 三轴仿真数据模型（2.5D Z-MAP / Tri-Dexel）
        AxisModelSelector {
            id: axisModelSelector
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simModel"
            target: group.host ? group.host.target : null
            modelKind: (group.host && group.host.target)
                       ? group.host.target.simulationThreeAxisModel : 0
            running: (group.host && group.host.target)
                     ? group.host.target.simulationRunning : false
        }

        // 仿真精度（Dexel 步长）
        ResolutionSelector {
            id: resolutionSelector
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simResolution"
            target: group.host ? group.host.target : null
            resolution: (group.host && group.host.target)
                        ? group.host.target.simulationResolution : 1.0
            running: (group.host && group.host.target)
                     ? group.host.target.simulationRunning : false
        }

        // 仿真结果模式（逐段动画 / 只显示最终结果）
        ResultModeToggle {
            id: resultModeToggle
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simResultMode"
            target: group.host ? group.host.target : null
            finalOnly: (group.host && group.host.target)
                       ? group.host.target.simulationFinalOnly : false
            running: (group.host && group.host.target)
                     ? group.host.target.simulationRunning : false
        }

        // 扫掠体显示开关
        SweptVolumeToggle {
            id: sweptVolumeToggle
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simSweptVolume"
            target: group.host ? group.host.target : null
            showSwept: (group.host && group.host.target)
                       ? group.host.target.simulationSweptVolume : false
            running: (group.host && group.host.target)
                     ? group.host.target.simulationRunning : false
        }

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

        // 毛坯着色模式（哑光 / 光滑）
        SmoothShadingToggle {
            id: smoothShadingToggle
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "simSmoothShading"
            target: group.host ? group.host.target : null
            smooth: (group.host && group.host.target)
                    ? group.host.target.simulationSmoothShading : false
        }

        // 显示开关组（网格 / 坐标系）
        DisplayToggles {
            id: displayToggles
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "display"
            viewport: group.viewport
            gridVisible: group.viewport ? group.viewport.gridVisible : false
            originVisible: group.viewport ? group.viewport.originVisible : true
        }

        // 按钮组（上）—— 常规工具组；rows = 2 时按两行排布
        Grid {
            id: buttonsGrid
            anchors.top: parent.top
            anchors.topMargin: group.rows > 1 ? 6 : 16
            anchors.horizontalCenter: parent.horizontalCenter
            columns: group.buttonColumns
            spacing: 2
            visible: group.widget === ""
            Repeater {
                model: group.actions
                RibbonButton {
                    large: group.large
                    text: modelData
                    icon: group.host ? group.host.iconForAction(modelData) : ""
                    onClicked: if (group.host) group.host.triggerAction(modelData)
                }
            }
        }

        // 分类标题（下，紧贴组的下边框）
        Text {
            text: Lang.t(group.title)
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 6
            anchors.horizontalCenter: parent.horizontalCenter
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        // 右下角分类切换标签（仅 cornerOptions 非空时显示）：只有一个 ▾，
        // 无边框/底色/悬停块，看起来就是标题右侧的小箭头；点击后菜单对齐该标签下方弹出。
        Item {
            id: cornerButton
            visible: group.cornerOptions.length > 0
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            anchors.rightMargin: 2
            anchors.bottomMargin: 5
            width: 14
            height: 14
            z: 2

            Text {
                anchors.centerIn: parent
                text: "▾"
                color: (cornerMouse.containsMouse || cornerPopup.visible) ? Theme.textBright
                                                                         : Theme.textMuted
                font.pixelSize: 10
                font.family: Theme.fontFamily
            }

            MouseArea {
                id: cornerMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: {
                    // Popup 的 x/y 相对其父项（即本 RibbonGroup 根 Item），
                    // 所以映射到 group 而不是场景坐标，否则会偏出组的横向位置。
                    var p = cornerButton.mapToItem(group, cornerButton.width,
                                                   cornerButton.height + 2)
                    var w = cornerPopup.width > 0 ? cornerPopup.width : 136
                    cornerPopup.x = Math.max(4, p.x - w)   // 菜单右缘对齐标签右缘
                    cornerPopup.y = p.y
                    cornerPopup.open()
                }
            }

            ToolTip.visible: cornerMouse.containsMouse
            ToolTip.text: Lang.t("切换工序分类")
            ToolTip.delay: 400
        }
    }

    // 分类切换菜单（白色弹出菜单，勾选当前分类）
    Popup {
        id: cornerPopup
        padding: 2
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside

        background: Rectangle {
            radius: 6
            color: "#ffffff"
            border.color: "#d0d0d0"
            border.width: 1
        }

        contentItem: Column {
            width: 132
            spacing: 1
            Repeater {
                model: group.cornerOptions
                Item {
                    id: cornerOptionRow
                    width: 132
                    height: 22
                    readonly property bool current: index === group.cornerSelected

                    Rectangle {
                        anchors.fill: parent
                        radius: 3
                        color: cornerOptionMouse.containsMouse ? "#fdf3e3" : "transparent"
                    }

                    Row {
                        anchors.left: parent.left
                        anchors.leftMargin: 4
                        anchors.verticalCenter: parent.verticalCenter
                        spacing: 4
                        Text {
                            width: 14
                            text: cornerOptionRow.current ? "✓" : ""
                            color: "#d97706"
                            font.pixelSize: 11
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                        Text {
                            text: Lang.t(modelData)
                            color: (cornerOptionRow.current
                                    || cornerOptionMouse.containsMouse) ? "#d97706" : "#2a2a2a"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                    }

                    MouseArea {
                        id: cornerOptionMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: {
                            cornerPopup.close()
                            if (group.host && group.host.selectStrategyCategory)
                                group.host.selectStrategyCategory(index)
                        }
                    }
                }
            }
        }
    }
}
