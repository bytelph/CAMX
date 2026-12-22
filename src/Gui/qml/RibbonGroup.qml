import QtQuick
import CAMX.Theme 1.0

// ribbon 工具组：一排按钮在上、分类标题在下（标题紧贴组的下边框），左侧可选分割线。
// 图标映射与动作分发已上移到 Ribbon（host.iconForAction / host.triggerAction），
// 使展开态按钮与收起态下拉菜单共用同一套命令逻辑。
//
// widget 取值：
//   ""        = 常规按钮组（buttonsRow）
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
    property bool showDivider: false
    property string widget: ""      // 见上方注释
    property int columns: 1         // actionGrid 每行列数
    property var viewport: null     // 显示模式/拾取控件的目标视口（Viewport）
    property var host: null         // 所属 Ribbon（提供图标映射与动作分发）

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
            default: return buttonsRow.width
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

        // 按钮行（上）—— 常规工具组
        Row {
            id: buttonsRow
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            spacing: 2
            visible: group.widget === ""
            Repeater {
                model: group.actions
                RibbonButton {
                    text: modelData
                    icon: group.host ? group.host.iconForAction(modelData) : ""
                    onClicked: if (group.host) group.host.triggerAction(modelData)
                }
            }
        }

        // 分类标题（下，紧贴组的下边框）
        Text {
            text: group.title
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 6
            anchors.horizontalCenter: parent.horizontalCenter
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }
    }
}
