import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// 仿真模式选择：普通仿真（材料去除）/ 机床仿真（整机运动）。
// 默认普通仿真；切换由 CamxWindow.setSimulationMachineMode 处理。
Item {
    id: root
    property var target: null       // CamxWindow（提供 machineMode / setSimulationMachineMode）
    property bool machineMode: false

    width: col.implicitWidth
    height: col.implicitHeight

    onMachineModeChanged: combo.currentIndex = root.machineMode ? 1 : 0
    Component.onCompleted: combo.currentIndex = root.machineMode ? 1 : 0

    Column {
        id: col
        spacing: 4

        Text {
            text: "仿真模式"
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        ComboBox {
            id: combo
            width: 120
            height: 28
            font.pixelSize: 11
            font.family: Theme.fontFamily
            model: ["普通仿真", "机床仿真"]
            onActivated: function(index) {
                if (root.target && root.target.setSimulationMachineMode)
                    root.target.setSimulationMachineMode(index === 1)
                // 目标若因状态无法切换（如已在目标模式），回读归属状态。
                combo.currentIndex = (root.target && root.target.machineMode) ? 1 : 0
            }

            ToolTip.visible: hover.hovered
            ToolTip.text: "普通仿真：毛坯材料去除；机床仿真：整机运动学动画"
            ToolTip.delay: 400
            HoverHandler { id: hover }
        }
    }
}
